// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * A12 (T8020) and A12Z (T8027) always-on processor: load its firmware and
 * boot RTKit.
 *
 * iBoot can preload the AOP, but only when sent aop.img4 with a ticket that
 * lists it, so Linux does the load itself from the raw Mach-O (the payload of
 * Firmware/AOP/aopfw-*aop.im4p):
 *
 *  - __TEXT and __DATA go to the AOP SRAM, with 32-bit stores: wider ones
 *    reset the SoC.
 *  - __ETEXT (and __EDATA on newer firmware) run from DRAM through dart-aop.
 *    The firmware's static map has physical address 0 for both and takes
 *    the real ones from the patchbay keys EC0p and ED0p, i.e. the IOVAs
 *    given here. Without ED0p __EDATA would land on top of __ETEXT.
 *  - __MISC lists the AP registers the firmware touches, as {u64 addr,
 *    u64 size}. Those accesses come through dart-aop on stream 0 with the
 *    address cut to 32 bits, so each is mapped 1:1 at that IOVA.
 *  - The patchbay in __DATA, packed {fourcc reversed, u32 size, value} and
 *    located by the image header words at +0x22c (offset) and +0x230
 *    (size), wants PRNG seed bytes and a nonzero ECID, or the firmware
 *    panics in dev_prng. iOS fills more keys from the ADT; the ones that
 *    matter are set below.
 *
 * While the firmware runs it drives the AOP I2C and SPI masters itself, so
 * the Linux drivers on those buses must be off. A running AOP cannot be
 * stopped and loaded again: the driver leaves a warm AOP alone, cannot be
 * unbound and, built as a module, cannot be unloaded.
 */
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/random.h>
#include <linux/sizes.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "aop.h"

#define AOP_CPU_CONTROL	0x44
#define AOP_CPU_RUN	BIT(4)

/* image header: where the patchbay is */
#define AOP_HDR_PATCHBAY_OFF	0x22c
#define AOP_HDR_PATCHBAY_SIZE	0x230

#define AOP_ETEXT_IOVA	0x0
#define AOP_EDATA_IOVA	0x20000
#define AOP_IOVA_MAP	SZ_16K	/* dart-aop page size */
#define AOP_IOVA_LIMIT	SZ_1G	/* all of the above; reserved in the DT */

#define AOP_AP_PWR_ON	0x20
#define AOP_AP_PWR_IDLE	0x201

static unsigned int sleep_mode = 2;
module_param(sleep_mode, uint, 0644);
MODULE_PARM_DESC(sleep_mode,
		 "on system sleep: 0 nothing, 1 stop endpoints, 2 also tell the AOP the AP is idle (drops its DRAM request)");

struct aop_variant {
	const char *fw_name;
	bool edata;		/* firmware needs EC0p/ED0p */
	u32 aopt, alig, pxen;	/* 0: leave the firmware's default */
};

static const struct aop_variant aop_t8020 = {
	.fw_name = "apple/aop-iphone11.bin",
};

/* values iOS takes from the J417 ADT: aop-target, aop-memory-alignment, enable-doppler */
static const struct aop_variant aop_t8027 = {
	.fw_name = "apple/aop-ipad8b.bin",
	.edata = true,
	.aopt = 1,
	.alig = 0x80,
	.pxen = 1,
};

struct aop_patch {
	const char *key;
	u32 size;
	const void *val;
	bool required;
};

static const u8 *aop_seg(const struct firmware *fw, const char *name, u64 *vm, u64 *len)
{
	u32 ncmds, off = 32, i;

	if (fw->size < 32 || get_unaligned_le32(fw->data) != 0xfeedfacf)
		return NULL;
	ncmds = get_unaligned_le32(fw->data + 16);
	for (i = 0; i < ncmds && off + 72 <= fw->size; i++) {
		const u8 *lc = fw->data + off;
		u64 fileoff = get_unaligned_le64(lc + 40);

		if (get_unaligned_le32(lc) == 0x19 && !strncmp(lc + 8, name, 16)) {
			*vm = get_unaligned_le64(lc + 24);
			*len = get_unaligned_le64(lc + 48);	/* filesize */
			if (*len > fw->size || fileoff > fw->size - *len)
				return NULL;
			return fw->data + fileoff;
		}
		off += get_unaligned_le32(lc + 4);
	}
	return NULL;
}

static int aop_patch(u8 *data, size_t len, const char *key, const void *val, u32 n)
{
	u8 hdr[8] = { key[3], key[2], key[1], key[0] };
	size_t i;

	put_unaligned_le32(n, hdr + 4);
	for (i = 0; i + sizeof(hdr) + n <= len; i++) {
		if (!memcmp(data + i, hdr, sizeof(hdr))) {
			memcpy(data + i + sizeof(hdr), val, n);
			return 0;
		}
	}
	return -ENOENT;
}

static void aop_copy32(void __iomem *dst, const u8 *src, size_t n)
{
	size_t i;

	for (i = 0; i + 4 <= n; i += 4)
		writel(get_unaligned_le32(src + i), dst + i);
}

/* Patches the __DATA image; @text is the __TEXT image holding the header. */
static int aop_patch_data(struct device *dev, const struct aop_variant *var,
			  const u8 *text, u64 text_len, u8 *data, u64 data_len,
			  u64 data_off)
{
	u8 prng[32], nonc[8], ecid[8], ec0p[8], ed0p[8];
	__le32 aopt = cpu_to_le32(var->aopt), alig = cpu_to_le32(var->alig);
	__le32 pxen = cpu_to_le32(var->pxen);
	struct aop_patch patches[] = {
		{ "PRNG", sizeof(prng), prng, true },
		{ "ECID", sizeof(ecid), ecid, true },
		{ "NONC", sizeof(nonc), nonc, false },
		{ "EC0p", sizeof(ec0p), ec0p, var->edata },
		{ "ED0p", sizeof(ed0p), ed0p, var->edata },
		{ "AOPt", 4, &aopt, false },
		{ "alig", 4, &alig, false },
		{ "pxen", 4, &pxen, false },
	};
	u8 *pb = data;
	size_t pb_len = data_len;
	u64 v;
	int i, ret;

	/* the header says where the patchbay is; search all of __DATA if not */
	if (text_len >= AOP_HDR_PATCHBAY_SIZE + 4) {
		u32 off = get_unaligned_le32(text + AOP_HDR_PATCHBAY_OFF);
		u32 size = get_unaligned_le32(text + AOP_HDR_PATCHBAY_SIZE);

		if (off >= data_off && size && off - data_off + size <= data_len) {
			pb = data + (off - data_off);
			pb_len = size;
		}
	}

	/*
	 * nCal stays at the firmware default 1 (no calibration): iOS writes 0
	 * and then sends the factory calibration from syscfg, which is not
	 * available here. With 0 and no calibration the accelerometer, gyro,
	 * compass and barometer accept their report interval but never report.
	 */
	get_random_bytes(prng, sizeof(prng));
	get_random_bytes(nonc, sizeof(nonc));
	get_random_bytes(&v, sizeof(v));
	put_unaligned_le64(v | 1, ecid);	/* only seeds the DRBG, but 0 is a panic */
	put_unaligned_le64(AOP_ETEXT_IOVA, ec0p);
	put_unaligned_le64(AOP_EDATA_IOVA, ed0p);

	for (i = 0; i < ARRAY_SIZE(patches); i++) {
		const struct aop_patch *p = &patches[i];

		if (p->size == 4 && !get_unaligned((u32 *)p->val))
			continue;	/* keep the firmware's default */
		ret = aop_patch(pb, pb_len, p->key, p->val, p->size);
		if (ret && p->required)
			return dev_err_probe(dev, ret,
					     "patchbay has no %s, wrong firmware?\n", p->key);
		if (ret)
			dev_dbg(dev, "patchbay has no %s\n", p->key);
	}
	return 0;
}

/* Copies @len bytes into fresh pages and maps them at @iova for the AOP. */
static int aop_map_dram(struct device *dev, struct iommu_domain *dom, u64 iova,
			const u8 *src, u64 len, const char *what)
{
	size_t size = ALIGN(len, AOP_IOVA_MAP);
	struct page *pages;
	dma_addr_t tmp;
	int ret;

	if (iommu_iova_to_phys(dom, iova) || iommu_iova_to_phys(dom, iova + size - 1))
		return dev_err_probe(dev, -EBUSY, "%s: IOVA %#llx in use\n", what, iova);

	pages = alloc_pages(GFP_KERNEL | __GFP_ZERO, get_order(size));
	if (!pages)
		return -ENOMEM;
	memcpy(page_address(pages), src, len);

	/* clean the copy to the point of coherency, in case DMA is not coherent */
	tmp = dma_map_page(dev, pages, 0, size, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, tmp)) {
		__free_pages(pages, get_order(size));
		return -ENOMEM;
	}
	dma_unmap_page(dev, tmp, size, DMA_TO_DEVICE);

	/* ponytail: the pages stay with the AOP for good, like the AOP itself */
	ret = iommu_map(dom, iova, page_to_phys(pages), size,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret) {
		__free_pages(pages, get_order(size));
		return dev_err_probe(dev, ret, "%s: map at %#llx\n", what, iova);
	}
	dev_dbg(dev, "%s: %#llx bytes at IOVA %#llx\n", what, len, iova);
	return 0;
}

static int aop_load(struct device *dev, const struct aop_variant *var,
		    void __iomem *sram, size_t sram_size, const struct firmware *fw)
{
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	u64 text_vm, text_len, data_vm, data_len, len, vm;
	const u8 *text, *p;
	u8 *data;
	int ret;

	if (!dom)
		return dev_err_probe(dev, -ENODEV, "no dart-aop domain (iommus?)\n");

	text = aop_seg(fw, "__TEXT", &text_vm, &text_len);
	if (!text || text_len > sram_size)
		return dev_err_probe(dev, -EINVAL, "firmware: no usable __TEXT\n");

	p = aop_seg(fw, "__DATA", &data_vm, &data_len);
	if (!p || data_vm < text_vm || data_vm - text_vm + data_len > sram_size)
		return dev_err_probe(dev, -EINVAL, "firmware: no usable __DATA\n");
	data = kmemdup(p, data_len, GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	ret = aop_patch_data(dev, var, text, text_len, data, data_len,
			     data_vm - text_vm);
	if (ret) {
		kfree(data);
		return ret;
	}

	/*
	 * Map the DRAM segments first: the firmware must find them as soon as
	 * it runs. ponytail: they and the __MISC windows sit behind the DMA
	 * API's back below 1 GiB; the DT reserves that range with
	 * iommu-addresses so DMA allocations stay away from it.
	 */
	p = aop_seg(fw, "__ETEXT", &vm, &len);
	if (p && var->edata && len > AOP_EDATA_IOVA - AOP_ETEXT_IOVA) {
		ret = dev_err_probe(dev, -EINVAL, "firmware: __ETEXT too large\n");
		goto out;
	}
	if (p && len) {
		ret = aop_map_dram(dev, dom, AOP_ETEXT_IOVA, p, len, "__ETEXT");
		if (ret)
			goto out;
	} else if (var->edata) {
		ret = dev_err_probe(dev, -EINVAL, "firmware: no __ETEXT\n");
		goto out;
	}

	p = aop_seg(fw, "__EDATA", &vm, &len);
	if (p && len && var->edata) {
		ret = aop_map_dram(dev, dom, AOP_EDATA_IOVA, p, len, "__EDATA");
		if (ret)
			goto out;
	}

	p = aop_seg(fw, "__MISC", &vm, &len);
	for (; p && len >= 16 && get_unaligned_le64(p); p += 16, len -= 16) {
		u64 start = get_unaligned_le64(p), size = get_unaligned_le64(p + 8);
		u64 addr;

		/* page by page: ranges may share pages with earlier ones */
		for (addr = ALIGN_DOWN(start, AOP_IOVA_MAP); addr < start + size;
		     addr += AOP_IOVA_MAP) {
			u32 iova = lower_32_bits(addr);
			phys_addr_t old = iommu_iova_to_phys(dom, iova);

			if (old == addr)
				continue;
			if (old || iova >= AOP_IOVA_LIMIT ||
			    (iova < AOP_EDATA_IOVA + AOP_IOVA_MAP)) {
				ret = dev_err_probe(dev, -EBUSY,
						    "register %#llx: IOVA %#x in use or not reserved\n",
						    addr, iova);
				goto out;
			}
			ret = iommu_map(dom, iova, addr, AOP_IOVA_MAP,
					IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO, GFP_KERNEL);
			if (ret) {
				dev_err_probe(dev, ret, "map %#llx\n", addr);
				goto out;
			}
		}
	}

	aop_copy32(sram, text, text_len);
	aop_copy32(sram + data_vm - text_vm, data, data_len);
	ret = 0;
out:
	kfree(data);
	if (ret) {
		unsigned long iova;

		/*
		 * Undo the maps so that a later probe can map again (nothing
		 * else lives below AOP_IOVA_LIMIT); the pages of the DRAM
		 * segments are lost until reboot.
		 */
		for (iova = 0; iova < AOP_IOVA_LIMIT; iova += AOP_IOVA_MAP)
			if (iommu_iova_to_phys(dom, iova))
				iommu_unmap(dom, iova, AOP_IOVA_MAP);
	}
	return ret;
}

static void aop_crashed(void *cookie, const void *crashlog, size_t crashlog_size)
{
	struct apple_aop *aop = cookie;

	dev_err(aop->dev,
		"firmware crashed; it cannot be restarted, reboot to get the AOP back\n");
	aop_epic_crashed(aop);
}

static void aop_recv_message(void *cookie, u8 endpoint, u64 message)
{
	aop_epic_recv(cookie, endpoint, message);
}

static const struct apple_rtkit_ops aop_rtkit_ops = {
	.crashed = aop_crashed,
	.recv_message = aop_recv_message,
};

static int aop_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct aop_variant *var = device_get_match_data(dev);
	const char *fw_name = var->fw_name;
	const struct firmware *fw;
	void __iomem *asc, *sram;
	struct apple_aop *aop;
	struct resource *res;
	int ret;

	aop = devm_kzalloc(dev, sizeof(*aop), GFP_KERNEL);
	if (!aop)
		return -ENOMEM;
	aop->dev = dev;
	platform_set_drvdata(pdev, aop);

	asc = devm_platform_ioremap_resource_byname(pdev, "asc");
	if (IS_ERR(asc))
		return PTR_ERR(asc);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no sram resource\n");
	/* non-posted (nonposted-mmio): the SRAM resets the SoC on posted writes */
	sram = devm_ioremap_resource(dev, res);
	if (IS_ERR(sram))
		return PTR_ERR(sram);

	/* a warm AOP is left alone; stopping and reloading it hangs */
	if (readl(asc + AOP_CPU_CONTROL) & AOP_CPU_RUN)
		return dev_err_probe(dev, -EBUSY,
				     "already running; a running AOP cannot be reloaded, reboot to load it\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = aop_epic_init(aop);
	if (ret)
		return ret;

	/* first what may defer (the mailbox): the load below is done once */
	aop->rtk = devm_apple_rtkit_init(dev, aop, NULL, 0, &aop_rtkit_ops);
	if (IS_ERR(aop->rtk))
		return dev_err_probe(dev, PTR_ERR(aop->rtk), "AOP not started: rtkit init\n");

	of_property_read_string(dev->of_node, "firmware-name", &fw_name);
	ret = request_firmware(&fw, fw_name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "AOP not started: no firmware %s\n", fw_name);
	ret = aop_load(dev, var, sram, resource_size(res), fw);
	release_firmware(fw);
	if (ret)
		return dev_err_probe(dev, ret, "AOP not started: loading %s failed\n", fw_name);

	writel(readl(asc + AOP_CPU_CONTROL) | AOP_CPU_RUN, asc + AOP_CPU_CONTROL);
	/* not apple_rtkit_wake(): an IOP power message during boot is a panic */
	ret = apple_rtkit_boot(aop->rtk);
	if (ret) {
		/*
		 * Keep the device (and RTKit with its buffers) bound: the AOP
		 * may still run and use them. It stays unusable until reboot.
		 */
		dev_err(dev, "AOP firmware did not boot (%d); it cannot be retried, reboot\n",
			ret);
		aop->crashed = true;
		return 0;
	}
	dev_info(dev, "firmware %s booted\n", fw_name);

	return aop_epic_start(aop);
}

static int aop_suspend(struct device *dev)
{
	struct apple_aop *aop = dev_get_drvdata(dev);
	int ret;

	if (!sleep_mode || aop->crashed)
		return 0;
	ret = aop_epic_suspend(aop);
	if (ret || sleep_mode < 2)
		return 0;	/* never block system sleep for the AOP */
	ret = apple_rtkit_set_ap_power(aop->rtk, AOP_AP_PWR_IDLE);
	if (ret)
		dev_warn(dev, "AP idle not acknowledged: %d\n", ret);
	return 0;
}

static int aop_resume(struct device *dev)
{
	struct apple_aop *aop = dev_get_drvdata(dev);
	int ret;

	if (!sleep_mode || aop->crashed)
		return 0;
	ret = apple_rtkit_set_ap_power(aop->rtk, AOP_AP_PWR_ON);
	if (ret)
		dev_warn(dev, "AP on not acknowledged: %d\n", ret);
	return aop_epic_resume(aop);
}

static DEFINE_SIMPLE_DEV_PM_OPS(aop_pm_ops, aop_suspend, aop_resume);

static const struct of_device_id aop_of_match[] = {
	{ .compatible = "apple,t8027-aop", .data = &aop_t8027 },
	{ .compatible = "apple,t8020-aop", .data = &aop_t8020 },
	{}
};
MODULE_DEVICE_TABLE(of, aop_of_match);

static struct platform_driver aop_driver = {
	.driver = {
		.name = "apple-aop",
		.of_match_table = aop_of_match,
		.suppress_bind_attrs = true,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.pm = pm_sleep_ptr(&aop_pm_ops),
	},
	.probe = aop_probe,
};

/* no module_exit: a running AOP cannot be stopped, so the module stays */
static int __init aop_init(void)
{
	return platform_driver_register(&aop_driver);
}
module_init(aop_init);

MODULE_DESCRIPTION("Apple T8020/T8027 AOP loader");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_FIRMWARE("apple/aop-iphone11.bin");
MODULE_FIRMWARE("apple/aop-ipad8b.bin");
