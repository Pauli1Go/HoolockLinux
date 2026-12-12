// SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause
/*
 * Apple AUSB PHY
 *
 * Copyright (C) 2025 Nick Chan
 */


#include <linux/kernel.h>
#include <linux/bitfield.h>
#include <linux/soc/apple/tunable.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/errno.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>
#include <linux/device.h>
#include <linux/mutex.h>

/* These look similar to ATC's USB2PHY_CTL and USB2PHY_SIG */
#define AUSB_CTL			0x00
#define AUSB_CTL_RESET			BIT(0)
#define AUSB_CTL_PWRDOWN		BIT(2)
#define AUSB_CTL_SIDDQ   		BIT(3)

#define AUSB_SIG			0x04
#define AUSB_SIG_VBUSDET_FORCE_EN	BIT(1)
#define AUSB_SIG_CABLE_CONNECTED	BIT(8)
#define AUSB_SIG_HOST			(7 << 12)

/* Tunable registers */
#define AUSB_CFG0			0x08
#define AUSB_CFG1			0x0c

struct ausb_usbphy {
	struct device *dev;
	struct phy *phy;
	void __iomem *base;
	void __iomem *complex;
	struct phy_provider *phy_provider;
	bool complex_ctl_clear;
	/* T8027: the same PHY as seen by the dwc3 (host), see ausb_phy_drd_init() */
	struct phy *phy_drd;
	void __iomem *usb3_ctl;
	void __iomem *usb3_pipe;
	void __iomem *usb3_cfg;		/* reg 4, optional */
	void __iomem *usb3_sram;	/* reg 5, optional */
	resource_size_t usb3_sram_size;
	const struct firmware *usb3_sram_fw;
	/*
	 * Both phys drive the same registers: serialises their init/exit and
	 * the host_active decision.
	 */
	struct mutex lock;
	bool host_active;
	/* role from the Type-C controller (tipd), applied by rebinding the dwc3 */
	struct usb_role_switch *role_sw;
	struct device *drd_dev;
	struct work_struct role_work;
	enum usb_role role;
	u32 cfg0_device;
	u32 cfg1_device;
	u32 cfg0_host;
	u32 cfg1_host;
};

static inline void mask32(void __iomem *reg, u32 mask, u32 set)
{
	u32 value = readl(reg);
	value &= ~mask;
	value |= set;
	writel(value, reg);
}

static inline void set32(void __iomem *reg, u32 set)
{
	mask32(reg, 0, set);
}

static inline void clear32(void __iomem *reg, u32 clear)
{
	mask32(reg, clear, 0);
}

#if 0
static __maybe_unused int ausb_phy_usb2_set_mode(struct phy *phy, enum phy_mode mode,
				int submode)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);

	switch (mode) {
	case PHY_MODE_USB_HOST:
	case PHY_MODE_USB_HOST_LS:
	case PHY_MODE_USB_HOST_FS:
	case PHY_MODE_USB_HOST_HS:
	case PHY_MODE_USB_HOST_SS:
		writel(aphy->cfg0_host, aphy->base + AUSB_CFG0);
		writel(aphy->cfg1_host, aphy->base + AUSB_CFG1);
		set32(aphy->base + AUSB_SIG, AUSB_SIG_HOST);
		return 0;

	case PHY_MODE_USB_DEVICE:
	case PHY_MODE_USB_DEVICE_LS:
	case PHY_MODE_USB_DEVICE_FS:
	case PHY_MODE_USB_DEVICE_HS:
	case PHY_MODE_USB_DEVICE_SS:
		writel(aphy->cfg0_device, aphy->base + AUSB_CFG0);
		writel(aphy->cfg1_device, aphy->base + AUSB_CFG1);
		clear32(aphy->base + AUSB_SIG, AUSB_SIG_HOST);
		return 0;

	default:
		dev_err(aphy->dev, "Unknown mode for usb2 phy: %d\n", mode);
		return -EINVAL;
	}
}
#endif

/* T8027 only, see ausb_phy_drd_init() */
static bool ausb_host;
module_param_named(host, ausb_host, bool, 0644);
MODULE_PARM_DESC(host, "T8027: give the port to the dwc3 (USB host) when it is initialised");

/* The USB complex, the second reg. */
#define AUSB_COMPLEX_CTL		0x00
#define AUSB_COMPLEX_CTL_EN		BIT(0)
#define AUSB_COMPLEX_REMAP		0x48
#define AUSB_COMPLEX_REMAP_FIELDS	0x030000ff
#define AUSB_COMPLEX_REMAP_DMA_EN	(BIT(24) | BIT(25))

static int ausb_phy_usb2_power_on(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);
	guard(mutex)(&aphy->lock);

	/* T8027: the port belongs to the dwc3, do not take it back */
	if (aphy->host_active || (READ_ONCE(ausb_host) && aphy->usb3_ctl))
		return 0;

	/*
	 * Enable the USB complex before touching anything else. Nothing else in
	 * Linux does this: the complex is bound to simple-pm-bus, which powers
	 * the domain but never writes the enable bit. m1n1 does it explicitly
	 * and its gadget works on this SoC, and m1n1 disables USB again on
	 * handoff, so by the time Linux runs the block is off.
	 *
	 * The mapping has to be non-posted. A posted write to CTL raises an
	 * asynchronous SError that only E cores report, which showed up as a
	 * random SMP hang.
	 */
	/*
	 * T8027 (A12Z) has dwc2 and a dwc3 DRD behind one PHY. iBSS clears
	 * CTL bits 2:0 before it runs DFU on the dwc2; with bit 0 set the dwc2
	 * sees bus resets but its replies never reach the wire.
	 */
	if (aphy->complex_ctl_clear)
		clear32(aphy->complex + AUSB_COMPLEX_CTL, 0x7);
	else
		set32(aphy->complex + AUSB_COMPLEX_CTL, AUSB_COMPLEX_CTL_EN);

	/*
	 * The two top bits of this widget register are the DMA enables,
	 * both directions, and the low byte is a value it splices into
	 * bits 35:32 of every address the controller emits. Clearing
	 * the enables on a live gadget leaves it enumerated and kills
	 * every transfer, so they go on.
	 *
	 * The splice value stays zero. The widget is in front of the
	 * DART, so anything spliced in here is what the DART has to
	 * have a mapping for, and dwc2 is a 32 bit master: the DMA
	 * layer will never hand it an address above 4GB to match. The
	 * DART is what reaches DRAM, which starts at 0x800000000.
	 *
	 * Masked rather than written whole, the way the ADT's own
	 * usb_widget_with_mask entry for this offset does it.
	 */
	mask32(aphy->complex + AUSB_COMPLEX_REMAP, AUSB_COMPLEX_REMAP_FIELDS,
	       AUSB_COMPLEX_REMAP_DMA_EN);

	/* set a sane tunable */
	writel(aphy->cfg0_device, aphy->base + AUSB_CFG0);
	writel(aphy->cfg1_device, aphy->base + AUSB_CFG1);

	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(20);
	clear32(aphy->base, AUSB_CTL_PWRDOWN | AUSB_CTL_SIDDQ);
	udelay(20);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(1500);

	/*
	 * AUSB_SIG_HOST is not cleared here. On T8020 every SIG bit above 1 is
	 * eight places further up than this driver's defines say, so 7 << 12
	 * clears three bits that are not the role field, and the role field
	 * sits at 7 << 20. m1n1 never touches it at all and its gadget works
	 * on this phone, so leave it as iBoot left it.
	 */

	/*
	 * Force VBUS detection on, which is what this driver has always done
	 * and what works on T8015. An earlier version of this patch cleared it
	 * instead, on the theory that the real detector was being pinned to a
	 * value sampled while the PHY was still settling. That reading came
	 * from a run where no write to dwc2 landed at all, so it proved
	 * nothing. m1n1 ends up with this bit set too: its PHY reads 0x1c103
	 * with the proxy running, against 0x1c101 here without it.
	 */
	set32(aphy->base + AUSB_SIG, AUSB_SIG_VBUSDET_FORCE_EN);

	return 0;
}

static int ausb_phy_usb2_power_off(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);
	guard(mutex)(&aphy->lock);

	if (aphy->host_active)
		return 0;

	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(20);
	set32(aphy->base, AUSB_CTL_PWRDOWN | AUSB_CTL_SIDDQ);
	udelay(20);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(1500);
	clear32(aphy->base + AUSB_SIG, AUSB_SIG_VBUSDET_FORCE_EN);

	return 0;
}


/*
 * T8027 (A12Z), USB host. The port's USB2 lines go to the dwc2 (device only)
 * or to the dwc3 (xHCI); bit 1 of the complex CTL, "RUN" in the M1's
 * USB2PHY_USBCTL, hands them to the dwc3. The dwc3 also needs the USB3 PHY
 * powered and in "USB" mode: without it its port registers ignore every write
 * (GSTS shows a CSR timeout), although the connect status still follows the
 * line. Sequence and values from AppleT8027TypeCPhy/AppleT8027USB3Phy of
 * iPadOS 18.6.2.
 *
 * The role comes from the Type-C controller through the role switch below.
 * Without one (no usb-role-switch in the DT), phy_apple_ausb.host=1 on the
 * command line, or written at runtime followed by unbinding and binding the
 * dwc3, which runs its PHY init again.
 */

#define USB3PHY_CTL			0x00
#define USB3PHY_CTL_PWRDOWN		BIT(0)
#define USB3PHY_CTL_RESET		BIT(1)
#define USB3PHY_CTL_UNK4		BIT(4)
#define USB3PHY_CTL_CLK_EN		BIT(5)
#define USB3PHY_CTL_SRAM_LOAD_DONE	BIT(7)
#define USB3PHY_CTL_SRAM_INIT_DONE	BIT(31)
/* lane 0 mode in the pipe block, low five bits: 0x1c off, 2 host or device */
#define USB3PHY_PIPE_LANE0_MODE		0x08
#define USB3PHY_PIPE_MODE_MASK		0x1f
#define USB3PHY_PIPE_MODE_OFF		0x1c
#define USB3PHY_PIPE_MODE_USB		0x02

static const struct { u32 offset, mask, value; } usb3phy_tunables[] = {
	{ 0x104, 0x1, 0x1 }, { 0x11c, 0x1, 0x1 }, { 0x148, 0x7bfff, 0x40808 },
	{ 0x19c, 0x7, 0x3 }, { 0x1b0, 0x1, 0x1 }, { 0x1b8, 0x1, 0x1 },
	{ 0x1e4, 0xf, 0x6 }, { 0x20c, 0x1, 0x1 }, { 0x214, 0x1, 0x1 },
	{ 0x240, 0xf, 0x6 },
};

static int ausb_usb3phy_on(struct ausb_usbphy *aphy)
{
	unsigned int i;
	u32 val;
	int ret;

	if (readl(aphy->usb3_ctl + USB3PHY_CTL) & USB3PHY_CTL_SRAM_LOAD_DONE)
		return 0;

	/* the pipe block hangs the bus until these three are done */
	clear32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_PWRDOWN);
	clear32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_UNK4);
	set32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_CLK_EN);

	for (i = 0; i < ARRAY_SIZE(usb3phy_tunables); i++)
		mask32(aphy->usb3_pipe + usb3phy_tunables[i].offset,
		       usb3phy_tunables[i].mask, usb3phy_tunables[i].value);

	set32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_RESET);
	udelay(20);
	clear32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_RESET);

	ret = readl_poll_timeout(aphy->usb3_ctl + USB3PHY_CTL, val,
				 val & USB3PHY_CTL_SRAM_INIT_DONE, 100, 1000000);
	if (ret) {
		dev_err(aphy->dev, "USB3 PHY: SRAM init timeout (ctl 0x%08x)\n", val);
		return ret;
	}

	/* the SRAM patch, needed for SuperSpeed */
	if (aphy->usb3_cfg && aphy->usb3_sram && aphy->usb3_sram_fw) {
		const u8 *p = aphy->usb3_sram_fw->data;
		const u8 *end = p + aphy->usb3_sram_fw->size;

		mask32(aphy->usb3_cfg + 0x078, 0xfff, 1);
		mask32(aphy->usb3_cfg + 0x478, 0xfff, 1);
		/* records: u16 offset, u16 count, count u16 values (checked in probe) */
		while (p < end) {
			unsigned int offset = get_unaligned_le16(p);
			unsigned int n, count = get_unaligned_le16(p + 2);

			for (n = 0, p += 4; n < count; n++, p += 2)
				mask32(aphy->usb3_sram + offset + 4 * n, 0xffff,
				       get_unaligned_le16(p));
		}
	}
	set32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_SRAM_LOAD_DONE);
	return 0;
}

/*
 * The SRAM patch of the USB3 PHY, needed for SuperSpeed. It is Apple's, so it
 * comes as a file made from the user's own iPadOS image. Without it USB 2
 * still works.
 */
#define AUSB_SRAM_FW "apple/t8027-usb3-sram.bin"

static void ausb_free_sram(void *data)
{
	release_firmware(data);
}

static void ausb_load_sram(struct ausb_usbphy *aphy)
{
	const struct firmware *fw;
	size_t pos = 0;

	if (firmware_request_nowarn(&fw, AUSB_SRAM_FW, aphy->dev)) {
		dev_warn(aphy->dev, "no %s: USB 3 will not work\n", AUSB_SRAM_FW);
		return;
	}
	while (pos + 4 <= fw->size) {
		unsigned int offset = get_unaligned_le16(fw->data + pos);
		unsigned int count = get_unaligned_le16(fw->data + pos + 2);

		if ((offset & 3) || offset + 4 * count > aphy->usb3_sram_size ||
		    pos + 4 + 2 * count > fw->size)
			break;
		pos += 4 + 2 * count;
	}
	if (!fw->size || pos != fw->size) {
		dev_err(aphy->dev, "%s is malformed\n", AUSB_SRAM_FW);
		release_firmware(fw);
		return;
	}
	if (devm_add_action_or_reset(aphy->dev, ausb_free_sram, (void *)fw))
		return;
	aphy->usb3_sram_fw = fw;
}

static int ausb_phy_drd_init(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);
	int ret;
	guard(mutex)(&aphy->lock);

	if (!READ_ONCE(ausb_host) || !aphy->usb3_ctl)
		return 0;

	ret = ausb_usb3phy_on(aphy);
	if (ret)
		return ret;
	mask32(aphy->usb3_pipe + USB3PHY_PIPE_LANE0_MODE, USB3PHY_PIPE_MODE_MASK,
	       USB3PHY_PIPE_MODE_USB);

	writel(aphy->cfg0_host, aphy->base + AUSB_CFG0);
	writel(aphy->cfg1_host, aphy->base + AUSB_CFG1);

	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(20);
	clear32(aphy->base, AUSB_CTL_PWRDOWN | AUSB_CTL_SIDDQ);
	udelay(20);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(1500);

	/* host role and the VBUS overrides (M1: VBUSVLDEXT force), as tested */
	set32(aphy->base + AUSB_SIG, AUSB_SIG_HOST | BIT(2) | BIT(3) |
	      AUSB_SIG_VBUSDET_FORCE_EN);
	mask32(aphy->complex + AUSB_COMPLEX_CTL, 0x7, BIT(1));

	aphy->host_active = true;
	dev_info(aphy->dev, "port on the dwc3 (USB host)\n");
	return 0;
}

static int ausb_phy_drd_exit(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);
	guard(mutex)(&aphy->lock);

	if (!aphy->host_active)
		return 0;

	/* back to the dwc2: what ausb_phy_usb2_power_on() leaves */
	clear32(aphy->complex + AUSB_COMPLEX_CTL, 0x7);
	clear32(aphy->base + AUSB_SIG, AUSB_SIG_HOST | BIT(2) | BIT(3));
	writel(aphy->cfg0_device, aphy->base + AUSB_CFG0);
	writel(aphy->cfg1_device, aphy->base + AUSB_CFG1);
	mask32(aphy->usb3_pipe + USB3PHY_PIPE_LANE0_MODE, USB3PHY_PIPE_MODE_MASK,
	       USB3PHY_PIPE_MODE_OFF);

	aphy->host_active = false;
	dev_info(aphy->dev, "port back on the dwc2 (USB device)\n");
	return 0;
}

static const struct phy_ops ausb_phy_drd_ops = {
	.owner = THIS_MODULE,
	.init = ausb_phy_drd_init,
	.exit = ausb_phy_drd_exit,
};

static struct phy *ausb_phy_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct ausb_usbphy *aphy = dev_get_drvdata(dev);

	/* second cell 1: the dwc3's view of the PHY (T8027) */
	if (args->args_count && args->args[0] == 1 && aphy->phy_drd)
		return aphy->phy_drd;
	return aphy->phy;
}

/*
 * The Type-C controller reports the data role through this switch.
 * The dwc3 has to be initialised after the PHY is switched, so a role change
 * is applied by unbinding and binding it; its PHY init/exit above do the rest.
 * No partner (USB_ROLE_NONE) is treated as device, which keeps the gadget.
 * aphy->lock is not held across the unbind and bind: they call the PHY ops.
 */
static void ausb_role_work(struct work_struct *work)
{
	struct ausb_usbphy *aphy = container_of(work, struct ausb_usbphy, role_work);
	bool host = READ_ONCE(aphy->role) == USB_ROLE_HOST;

	mutex_lock(&aphy->lock);
	if (host == READ_ONCE(ausb_host) && host == aphy->host_active) {
		mutex_unlock(&aphy->lock);
		return;
	}
	mutex_unlock(&aphy->lock);

	dev_info(aphy->dev, "Type-C data role: %s\n", host ? "host" : "device");
	device_release_driver(aphy->drd_dev);
	mutex_lock(&aphy->lock);
	WRITE_ONCE(ausb_host, host);
	mutex_unlock(&aphy->lock);
	if (device_attach(aphy->drd_dev) < 0)
		dev_err(aphy->dev, "dwc3 did not bind again\n");
}

static int ausb_role_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct ausb_usbphy *aphy = usb_role_switch_get_drvdata(sw);

	WRITE_ONCE(aphy->role, role);
	schedule_work(&aphy->role_work);
	return 0;
}

static enum usb_role ausb_role_get(struct usb_role_switch *sw)
{
	struct ausb_usbphy *aphy = usb_role_switch_get_drvdata(sw);

	return READ_ONCE(aphy->role);
}

/* devm actions, run in reverse order: the switch goes before the provider */
static void ausb_role_teardown(void *data)
{
	struct ausb_usbphy *aphy = data;

	usb_role_switch_unregister(aphy->role_sw);
	cancel_work_sync(&aphy->role_work);
}

static void ausb_put_drd(void *data)
{
	put_device(data);
}

static const struct phy_ops ausb_phy_usb2_ops = {
	.owner = THIS_MODULE,
	//.set_mode = ausb_phy_usb2_set_mode,
	.init = ausb_phy_usb2_power_on,
	.exit = ausb_phy_usb2_power_off,
};

static int ausb_usbphy_probe(struct platform_device *pdev) {
	struct ausb_usbphy *aphy;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	bool want_role_sw;
	int ret;

	aphy = devm_kzalloc(&pdev->dev, sizeof(*aphy), GFP_KERNEL);
	if (!aphy)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &aphy->lock);
	if (ret)
		return ret;

	if (of_property_read_u32(np, "apple,cfg0-device", &aphy->cfg0_device))
		return -ENODEV;
	if (of_property_read_u32(np, "apple,cfg1-device", &aphy->cfg1_device))
		return -ENODEV;
	if (of_property_read_u32(np, "apple,cfg0-host", &aphy->cfg0_host))
		return -ENODEV;
	if (of_property_read_u32(np, "apple,cfg1-host", &aphy->cfg1_host))
		return -ENODEV;

	aphy->dev = dev;
	aphy->complex_ctl_clear = of_device_is_compatible(np, "apple,t8027-ausb-phy");

	aphy->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(aphy->base))
		return PTR_ERR(aphy->base);

	aphy->complex = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(aphy->complex))
		return PTR_ERR(aphy->complex);

	aphy->phy = devm_phy_create(aphy->dev, NULL, &ausb_phy_usb2_ops);
	if (IS_ERR(aphy->phy))
		return PTR_ERR(aphy->phy);

	phy_set_drvdata(aphy->phy, aphy);

	/* T8027: USB3 PHY control and pipe block, and the dwc3's PHY handle */
	if (aphy->complex_ctl_clear && platform_get_resource(pdev, IORESOURCE_MEM, 3)) {
		aphy->usb3_ctl = devm_platform_ioremap_resource(pdev, 2);
		if (IS_ERR(aphy->usb3_ctl))
			return PTR_ERR(aphy->usb3_ctl);
		aphy->usb3_pipe = devm_platform_ioremap_resource(pdev, 3);
		if (IS_ERR(aphy->usb3_pipe))
			return PTR_ERR(aphy->usb3_pipe);
		if (platform_get_resource(pdev, IORESOURCE_MEM, 5)) {
			aphy->usb3_cfg = devm_platform_ioremap_resource(pdev, 4);
			if (IS_ERR(aphy->usb3_cfg))
				return PTR_ERR(aphy->usb3_cfg);
			aphy->usb3_sram = devm_platform_ioremap_resource(pdev, 5);
			if (IS_ERR(aphy->usb3_sram))
				return PTR_ERR(aphy->usb3_sram);
			aphy->usb3_sram_size = resource_size(platform_get_resource(pdev, IORESOURCE_MEM, 5));
			ausb_load_sram(aphy);
		}
		aphy->phy_drd = devm_phy_create(aphy->dev, NULL, &ausb_phy_drd_ops);
		if (IS_ERR(aphy->phy_drd))
			return PTR_ERR(aphy->phy_drd);
		phy_set_drvdata(aphy->phy_drd, aphy);
	}
	platform_set_drvdata(pdev, aphy);

	want_role_sw = aphy->phy_drd && of_property_present(np, "usb-role-switch");
	if (want_role_sw && !IS_REACHABLE(CONFIG_USB_ROLE_SWITCH)) {
		dev_warn(dev, "usb-role-switch without CONFIG_USB_ROLE_SWITCH, the role follows the host parameter\n");
		want_role_sw = false;
	}

	/* everything that can defer comes before the provider */
	if (want_role_sw) {
		struct device_node *drd = of_parse_phandle(np, "apple,drd", 0);
		struct platform_device *drd_pdev;

		if (!drd)
			return dev_err_probe(dev, -EINVAL, "usb-role-switch needs apple,drd\n");
		drd_pdev = of_find_device_by_node(drd);
		of_node_put(drd);
		if (!drd_pdev)
			return -EPROBE_DEFER;
		aphy->drd_dev = &drd_pdev->dev;
		ret = devm_add_action_or_reset(dev, ausb_put_drd, aphy->drd_dev);
		if (ret)
			return ret;
	}

	/* the provider before the switch: a role change rebinds the dwc3, which needs it */
	aphy->phy_provider = devm_of_phy_provider_register(&pdev->dev,
		ausb_phy_xlate);
	if (IS_ERR(aphy->phy_provider))
		return PTR_ERR(aphy->phy_provider);

	if (IS_REACHABLE(CONFIG_USB_ROLE_SWITCH) && aphy->drd_dev) {
		struct usb_role_switch_desc desc = { };

		aphy->role = USB_ROLE_DEVICE;
		INIT_WORK(&aphy->role_work, ausb_role_work);
		desc.fwnode = dev_fwnode(dev);
		desc.set = ausb_role_set;
		desc.get = ausb_role_get;
		desc.driver_data = aphy;
		desc.allow_userspace_control = true;
		aphy->role_sw = usb_role_switch_register(dev, &desc);
		if (IS_ERR(aphy->role_sw))
			return PTR_ERR(aphy->role_sw);
		ret = devm_add_action_or_reset(dev, ausb_role_teardown, aphy);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct of_device_id ausb_usbphy_of_match[] = {
	{ .compatible = "apple,ausb-phy" },
	{},
};

static struct platform_driver ausb_usbphy_driver = {
	.probe = ausb_usbphy_probe,
	.driver = {
		.of_match_table = ausb_usbphy_of_match,
		.name = "phy-apple-ausb",
		/* a phy provider and role switch with users cannot go away */
		.suppress_bind_attrs = true,
	}

};

module_platform_driver(ausb_usbphy_driver);
