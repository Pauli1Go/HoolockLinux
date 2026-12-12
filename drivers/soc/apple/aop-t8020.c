// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * A12 (T8020) always-on processor: load its firmware and boot RTKit.
 *
 * iBoot can preload the AOP, but only when sent aop.img4 with a ticket that
 * lists it, so Linux does the load itself from the raw Mach-O (the payload of
 * Firmware/AOP/aopfw-iphone11aop.im4p):
 *
 *  - __TEXT and __DATA go to the AOP SRAM, with 32-bit stores: wider ones
 *    reset the SoC.
 *  - __ETEXT runs from DRAM through dart-aop. The firmware's own page tables
 *    put it at physical address 0, so it is mapped at IOVA 0.
 *  - __MISC lists the AP registers the firmware touches, as {u64 addr,
 *    u64 size}. Those accesses come through dart-aop on stream 0 with the
 *    address cut to 32 bits, so each is mapped 1:1 at that IOVA.
 *  - The patchbay in __DATA, packed {fourcc reversed, u32 size, value}, wants
 *    PRNG seed bytes and a nonzero ECID, or the firmware panics in dev_prng.
 *
 * Nothing talks to the firmware's endpoints yet. While it runs it drives the
 * AOP I2C and SPI masters itself, so the Linux sensor drivers on those buses
 * must be off.
 */
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#define AOP_CPU_CONTROL	0x44
#define AOP_CPU_RUN	BIT(4)
#define AOP_FW		"apple/aop-iphone11.bin"

/* no app endpoint is spoken to yet; RTKit logs crashes itself */
static const struct apple_rtkit_ops aop_rtkit_ops = {};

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
			if (fileoff + *len > fw->size)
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

static int aop_load(struct device *dev, void __iomem *sram, size_t sram_size,
		    const struct firmware *fw)
{
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	u64 text_vm, data_vm, vm, len, ecid;
	const u8 *text, *p;
	u8 prng[32], *data;
	struct page *pages;
	int ret;

	if (!dom)
		return -ENODEV;

	text = aop_seg(fw, "__TEXT", &text_vm, &len);
	if (!text || len > sram_size)
		return -EINVAL;
	aop_copy32(sram, text, len);

	p = aop_seg(fw, "__DATA", &data_vm, &len);
	if (!p || data_vm < text_vm || data_vm - text_vm + len > sram_size)
		return -EINVAL;
	data = kmemdup(p, len, GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	get_random_bytes(prng, sizeof(prng));
	get_random_bytes(&ecid, sizeof(ecid));
	ecid |= 1;	/* only seeds the DRBG, but 0 is a panic */
	ret = aop_patch(data, len, "PRNG", prng, sizeof(prng)) ?:
	      aop_patch(data, len, "ECID", &ecid, sizeof(ecid));
	if (!ret)
		aop_copy32(sram + data_vm - text_vm, data, len);
	kfree(data);
	if (ret)
		return dev_err_probe(dev, ret, "no patchbay\n");

	p = aop_seg(fw, "__ETEXT", &vm, &len);
	if (p && len) {
		/*
		 * ponytail: mapped behind the DMA API's back at IOVA 0 and at the
		 * __MISC addresses below. Its allocator works down from the top of
		 * the 32-bit space, so it never gets there; reserve them with
		 * iommu-addresses if that changes.
		 */
		pages = alloc_pages(GFP_KERNEL | __GFP_ZERO, get_order(len));
		if (!pages)
			return -ENOMEM;
		memcpy(page_address(pages), p, len);
		ret = iommu_map(dom, 0, page_to_phys(pages), PAGE_ALIGN(len),
				IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret)
			return dev_err_probe(dev, ret, "map __ETEXT\n");
	}

	p = aop_seg(fw, "__MISC", &vm, &len);
	for (; p && len >= 16 && get_unaligned_le64(p); p += 16, len -= 16) {
		u64 addr = ALIGN_DOWN(get_unaligned_le64(p), PAGE_SIZE);
		u64 end = ALIGN(get_unaligned_le64(p) + get_unaligned_le64(p + 8), PAGE_SIZE);
		u32 iova = lower_32_bits(addr);

		if (iommu_iova_to_phys(dom, iova))
			continue;	/* shares a page with the previous range */
		ret = iommu_map(dom, iova, addr, end - addr,
				IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO, GFP_KERNEL);
		if (ret)
			return dev_err_probe(dev, ret, "map %#llx\n", addr);
	}
	return 0;
}

static int aop_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct firmware *fw;
	void __iomem *asc, *sram;
	struct apple_rtkit *rtk;
	struct resource *res;
	int ret;

	asc = devm_platform_ioremap_resource_byname(pdev, "asc");
	if (IS_ERR(asc))
		return PTR_ERR(asc);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!res)
		return -EINVAL;
	/* non-posted: the SRAM resets the SoC on posted writes */
	sram = devm_ioremap_resource(dev, res);
	if (IS_ERR(sram))
		return PTR_ERR(sram);

	/* ponytail: a warm AOP is left alone; stopping and reloading it hangs */
	if (readl(asc + AOP_CPU_CONTROL) & AOP_CPU_RUN)
		return dev_err_probe(dev, -EBUSY, "already running\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = request_firmware(&fw, AOP_FW, dev);
	if (ret)
		return ret;
	ret = aop_load(dev, sram, resource_size(res), fw);
	release_firmware(fw);
	if (ret)
		return ret;

	rtk = devm_apple_rtkit_init(dev, NULL, NULL, 0, &aop_rtkit_ops);
	if (IS_ERR(rtk))
		return dev_err_probe(dev, PTR_ERR(rtk), "rtkit init\n");

	writel(readl(asc + AOP_CPU_CONTROL) | AOP_CPU_RUN, asc + AOP_CPU_CONTROL);
	ret = apple_rtkit_boot(rtk);
	if (ret)
		return dev_err_probe(dev, ret, "rtkit boot\n");
	return 0;
}

static const struct of_device_id aop_of_match[] = {
	{ .compatible = "apple,t8020-aop" },
	{}
};
MODULE_DEVICE_TABLE(of, aop_of_match);

static struct platform_driver aop_driver = {
	.driver = {
		.name = "aop-t8020",
		.of_match_table = aop_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = aop_probe,
};
module_platform_driver(aop_driver);

MODULE_DESCRIPTION("Apple T8020 AOP loader");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_FIRMWARE(AOP_FW);
