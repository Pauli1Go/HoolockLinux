// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple H11P display pipe, as found on T8020
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 *
 * iBoot brings the panel and the pipe up and hands over a running scanout, so
 * this driver takes that over rather than programming it: the mode is
 * whatever iBoot chose, and all this does is point the plane at a buffer of
 * its own, set the stride and pixel format, and commit.
 *
 * The one thing worth knowing about the hardware is that the register window
 * is mirrored every 0x200000 and only the second copy accepts writes. Reads
 * work through either. See docs/display.md in the project.
 */

#include <linux/aperture.h>
#include <linux/delay.h>
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <drm/drm_modeset_helper.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>

#include <drm/clients/drm_client_setup.h>
#include <linux/bitfield.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_drv.h>
#include <drm/drm_print.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

/* The plane fetch unit, which Apple calls GenPipe. Instances are 0x8000 apart. */
#define GP_BASE			0x50000
#define GP_CTRL			(GP_BASE + 0x004)
#define GP_FORMAT		(GP_BASE + 0x01c)
#define GP_SURFACE		(GP_BASE + 0x030)
#define GP_STRIDE		(GP_BASE + 0x060)
#define GP_DST_SIZE		(GP_BASE + 0x080)
#define GP_COMMIT		(GP_BASE + 0x094)

/* What the kext writes to commit a plane: which planes changed, plus bit 8. */
#define GP_COMMIT_PLANE0	0x101
#define GP_CTRL_ENABLE		BIT(31)

/*
 * The hardware masks both addresses to 64 bytes, and the stride has to be a
 * multiple of the same, which is why iBoot uses 4992 for a 1242 pixel line
 * rather than 4968.
 */
#define GP_SURFACE_ALIGN	64

/*
 * Format words. Bits 24-25 are the pixel size, 26-27 the channel order and
 * 13-20 a channel swizzle, from the kext. XRGB2101010 is the word iBoot
 * leaves, XRGB8888 the one the kext would write, both checked on the panel.
 */
#define GP_FORMAT_XRGB8888	0x057c8000
#define GP_FORMAT_XRGB2101010	0x03dc8000

/*
 * White point correction, a 3x3 matrix with 16 bit s3.12 entries. iBoot
 * fills it with primary-calibration-matrix from the ADT, the only color
 * block it turns on, and leaves 1 in the latch.
 */
/*
 * Interrupt status (write 1 to clear, through the write window) and enable,
 * as iOS's filter uses them. Bit 20 comes once per frame; iOS takes its
 * vblank timestamp there. iBoot leaves only bit 3, underrun, enabled.
 */
#define IRQ_STATUS		0x45818
#define IRQ_ENABLE		0x4581c
#define IRQ_VBLANK		BIT(20)

/*
 * The timing generator already runs the panel's 120 Hz timing: a frame is two
 * active subframes of 924 lines plus this many idle ones, which stretch the
 * vertical blank. iBoot writes 2 here (60 Hz) on the iPad Pro; 0 is 120 Hz,
 * 3 is 48 Hz. Bits 31:16 are status. Takes effect at the next frame, no
 * commit needed (measured on J417).
 */
#define VFTG_IDLE_SUBFRAMES	0x48050

/*
 * Per plane color stages, from AppleMobileDispH11G (UPBlock_GenPipe_v2). The
 * word at 0xe0 holds one bypass bit per stage and bit 0 for all of them; iBoot
 * leaves 1. The degamma stage has three tables, one per channel, of 514
 * entries: 513 evenly over 0..1 and one at 1.125, values with 24 fraction
 * bits.
 */
#define GP_COLOR_BYPASS		(GP_BASE + 0x0e0)
#define GP_BYPASS_ALL		BIT(0)
#define GP_BYPASS_CSC		BIT(4)
#define GP_BYPASS_DEGAMMA	BIT(8)
#define GP_BYPASS_MATRIX	BIT(12)
#define GP_BYPASS_REGAMMA	BIT(16)
#define GP_DEGAMMA		(GP_BASE + 0x2000)
#define GP_DEGAMMA_STEP		0x808
#define GP_DEGAMMA_ENTRIES	514

#define WPC_MATRIX		0x7801c
#define WPC_LATCH		0x7804c

/*
 * Without the rest of iOS's color pipeline colors look faded. A 1.4x
 * saturation (Rec. 709 luma) after the calibration looked right on the
 * panel, picked by eye. s3.12.
 */
static const s32 apple_h11p_saturation[9] = {
	5386, -1172, -118,
	-348, 4563, -118,
	-348, -1172, 5616,
};

struct apple_h11p {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct drm_display_mode mode;
	struct dev_pm_domain_list *pds;
	void __iomem *read;
	void __iomem *write;
	struct drm_panel *panel;
	/* high bits of the physical address the pipe is fetching from */
	u32 surface_hi;
	/* what the pipe was last told, so an unchanged flip writes nothing */
	u32 live_surface;
	u32 live_stride;
	u32 live_format;
	/* frames per second the pipe really runs at, measured at probe */
	u32 refresh;
	/* a flip's event, held back for flip_delay frame interrupts */
	struct drm_pending_vblank_event *held_event;
	unsigned int held_count;
	/* a flip waiting for the frame interrupt, under event_lock */
	bool has_degamma;
	/* optional: switched with the pipe, so a blanked screen is dark */
	struct backlight_device *backlight;
	bool flip_pending;
	/* when the plane was last committed, see apple_h11p_commit_gap() */
	ktime_t last_commit;
	u32 next_surface;
	u32 next_stride;
	u32 next_format;
	/*
	 * Panel power, optional: the DisplayPort transmitter in front of the
	 * panel and the switch of the panel's supply. See apple_h11p_panel_off().
	 */
	void __iomem *tx;
	/* the six power states of the display chain, see apple_h11p_gate() */
	void __iomem *ps;
	bool gated;
	int irq;
	struct delayed_work gate_work;
	struct gpio_desc *panel_supply;
	bool panel_is_off;
	ktime_t panel_off_time;
	u8 dp_link[2];		/* DPCD 0x100, 0x101 as the boot loader set them */
	u8 dp_spread;		/* 0x107 */
	u8 dp_edp;		/* 0x10a */
	u8 dp_alpm;		/* 0x116 */
	u8 dp_agile[3];		/* 0x451..0x453 (panel vendor) */
	u32 tx_pattern;		/* transmitter pattern register in normal operation */
	/* end of the current panel power-on or probe snapshot; 0: none, see apple_h11p_expired() */
	ktime_t aux_deadline;
};

/*
 * How many frame interrupts after a flip its event goes out. 1 is the next
 * one. If the commit only takes effect a frame later than that, the
 * compositor gets the old buffer back while it is still on screen and draws
 * into it, which shows as tearing; 2 covers that.
 */
static unsigned int flip_delay = 1;
module_param(flip_delay, uint, 0644);

/* read once and bounded: 0 behaves as 1, and a held event must not wait for ever */
static unsigned int apple_h11p_flip_delay(void)
{
	return clamp(READ_ONCE(flip_delay), 1U, 8U);
}

/*
 * The pipe takes a new surface address the moment it is committed, not at
 * the next frame, so a flip written in the middle of a frame tears. With this
 * set the registers are only written from the frame interrupt.
 */
static bool flip_in_irq = true;
module_param(flip_in_irq, bool, 0644);

/*
 * Switching the screen off and on again quickly could leave it solid red
 * until reboot: the pipe underran at the end of a frame and stopped for good
 * (underrun status, IRQ bit 3; red is the timing generator's fill colour).
 * Apple's driver has no way out of that state short of powering the pipe
 * down, so it must not happen. Enabling used to commit the plane three times
 * in a row with 1542 table writes in between; now a commit from process
 * context keeps a frame's distance from the one before it, and enabling is
 * one commit.
 */
static unsigned int commit_gap_ms = 25;
module_param(commit_gap_ms, uint, 0644);

static void apple_h11p_commit_gap(struct apple_h11p *h11p)
{
	s64 since = ktime_ms_delta(ktime_get(), READ_ONCE(h11p->last_commit));
	unsigned int gap = min(READ_ONCE(commit_gap_ms), 200U);

	if (since >= 0 && since < gap)
		msleep(gap - since);
}

/* also called from the frame interrupt */
static void apple_h11p_commit(struct apple_h11p *h11p)
{
	writel(GP_COMMIT_PLANE0, h11p->write + GP_COMMIT);
	WRITE_ONCE(h11p->last_commit, ktime_get());
}

static void apple_h11p_write_flip(struct apple_h11p *h11p, u32 surface,
				  u32 stride, u32 format)
{
	writel(surface, h11p->write + GP_SURFACE);
	writel(stride, h11p->write + GP_STRIDE);
	writel(format, h11p->write + GP_FORMAT);
	apple_h11p_commit(h11p);

	h11p->live_surface = surface;
	h11p->live_stride = stride;
	h11p->live_format = format;
}

static struct apple_h11p *to_h11p(struct drm_device *drm)
{
	return container_of(drm, struct apple_h11p, drm);
}

static int apple_h11p_get_modes(struct drm_connector *connector)
{
	struct apple_h11p *h11p = to_h11p(connector->dev);

	return drm_connector_helper_get_modes_fixed(connector, &h11p->mode);
}

static const struct drm_connector_helper_funcs apple_h11p_connector_helper_funcs = {
	.get_modes = apple_h11p_get_modes,
};

static const struct drm_connector_funcs apple_h11p_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static void apple_h11p_flip(struct apple_h11p *h11p, struct drm_plane_state *state)
{
	dma_addr_t addr;
	u32 stride, format;

	if (!state || !state->fb)
		return;

	addr = drm_fb_dma_get_gem_addr(state->fb, state, 0);

	/*
	 * Only 32 bits of address go in, and iBoot leaves its framebuffer at
	 * physical 0x8f7cd4000 with 0xf7cd4000 in the register, so something
	 * ahead of the fetch supplies bits 35:32, the same trick the USB
	 * complex plays with its remap widget. So this is a physical address
	 * with the top nibble dropped, not an IOMMU address: dart-disp0's own
	 * TTBRs are invalid, which they could not be if the scanout used it.
	 */
	stride = state->fb->pitches[0];
	format = state->fb->format->format == DRM_FORMAT_XRGB2101010 ?
		 GP_FORMAT_XRGB2101010 : GP_FORMAT_XRGB8888;

	/*
	 * Only touch the hardware when something actually moved. fbcon renders
	 * into a shadow and every console write comes back here through the
	 * damage path, at the console's update rate, always with the same
	 * address. Reprogramming a live scanout that often corrupts the
	 * picture and eventually takes the phone down.
	 */
	if (lower_32_bits(addr) == h11p->live_surface &&
	    stride == h11p->live_stride && format == h11p->live_format)
		return;

	/*
	 * No end address. iBoot leaves 0x50040 reading zero and its own
	 * scanout works, so this does not write one either.
	 */
	apple_h11p_write_flip(h11p, lower_32_bits(addr), stride, format);

	drm_dbg_kms(&h11p->drm, "flip to 0x%08x stride %u, reads back 0x%08x\n",
		    lower_32_bits(addr), stride, readl(h11p->read + GP_SURFACE));
}

/*
 * A flip's event goes out on the next vblank. Sending it straight away, as
 * this driver first did, let the compositor render the next frame at once
 * and paced its frames by whenever the flips happened to land, which made
 * animations stutter.
 */
static void apple_h11p_send_event(struct drm_simple_display_pipe *pipe)
{
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *drm = crtc->dev;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	if (!crtc->state || !crtc->state->event)
		return;

	spin_lock_irqsave(&drm->event_lock, flags);
	event = crtc->state->event;
	crtc->state->event = NULL;
	if (drm_crtc_vblank_get(crtc) != 0) {
		drm_crtc_send_vblank_event(crtc, event);
	} else if (apple_h11p_flip_delay() > 1 && !to_h11p(drm)->held_event) {
		to_h11p(drm)->held_event = event;
		to_h11p(drm)->held_count = apple_h11p_flip_delay();
	} else {
		drm_crtc_arm_vblank_event(crtc, event);
	}
	spin_unlock_irqrestore(&drm->event_lock, flags);
}

static void apple_h11p_vblank_mask(struct drm_simple_display_pipe *pipe,
				   bool on)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);
	u32 en = readl(h11p->read + IRQ_ENABLE);

	writel(on ? en | IRQ_VBLANK : en & ~IRQ_VBLANK,
	       h11p->write + IRQ_ENABLE);
}

static int apple_h11p_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	apple_h11p_vblank_mask(pipe, true);
	return 0;
}

static void apple_h11p_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	apple_h11p_vblank_mask(pipe, false);
}

static irqreturn_t apple_h11p_irq(int irq, void *data)
{
	struct apple_h11p *h11p = data;
	/* bit 0 is not an event: iOS never clears it */
	u32 status = readl(h11p->read + IRQ_STATUS) & ~1;

	if (!status)
		return IRQ_NONE;
	writel(status, h11p->write + IRQ_STATUS);
	if (status & IRQ_VBLANK) {
		struct drm_crtc *crtc = &h11p->pipe.crtc;
		unsigned long flags;

		drm_crtc_handle_vblank(crtc);
		spin_lock_irqsave(&h11p->drm.event_lock, flags);
		if (h11p->flip_pending) {
			apple_h11p_write_flip(h11p, h11p->next_surface,
					      h11p->next_stride,
					      h11p->next_format);
			h11p->flip_pending = false;
		}
		if (h11p->held_event && --h11p->held_count == 0) {
			drm_crtc_send_vblank_event(crtc, h11p->held_event);
			h11p->held_event = NULL;
			drm_crtc_vblank_put(crtc);
		}
		spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
	}
	return IRQ_HANDLED;
}

/*
 * A blank screen still has the pipe fetching the whole framebuffer 60 times a
 * second. Stopping the plane saves about 140 mW with the screen off.
 */
/* sRGB to linear */
static const u32 apple_h11p_srgb_degamma[GP_DEGAMMA_ENTRIES] = {
	0x0000000, 0x00009e8, 0x00013d0, 0x0001db9, 0x00027a1, 0x0003189,
	0x0003b71, 0x000455a, 0x0004f42, 0x000592a, 0x0006312, 0x0006cfa,
	0x00076e3, 0x00080cb, 0x0008ab3, 0x000949b, 0x0009e84, 0x000a86c,
	0x000b254, 0x000bc3c, 0x000c624, 0x000d01c, 0x000da6a, 0x000e503,
	0x000efe7, 0x000fb17, 0x0010693, 0x001125d, 0x0011e74, 0x0012ad9,
	0x001378c, 0x001448f, 0x00151e2, 0x0015f85, 0x0016d78, 0x0017bbe,
	0x0018a55, 0x001993e, 0x001a87a, 0x001b80a, 0x001c7ee, 0x001d826,
	0x001e8b3, 0x001f995, 0x0020acd, 0x0021c5c, 0x0022e42, 0x002407e,
	0x0025313, 0x0026600, 0x0027945, 0x0028ce4, 0x002a0dc, 0x002b52e,
	0x002c9db, 0x002dee3, 0x002f446, 0x0030a06, 0x0032021, 0x0033699,
	0x0034d6e, 0x00364a1, 0x0037c32, 0x0039421, 0x003ac6f, 0x003c51c,
	0x003de29, 0x003f796, 0x0041163, 0x0042b92, 0x0044621, 0x0046113,
	0x0047c66, 0x004981c, 0x004b434, 0x004d0b0, 0x004ed90, 0x0050ad3,
	0x005287b, 0x0054688, 0x00564fa, 0x00583d1, 0x005a30f, 0x005c2b2,
	0x005e2bd, 0x006032e, 0x0062407, 0x0064547, 0x00666f0, 0x0068901,
	0x006ab7b, 0x006ce5e, 0x006f1aa, 0x0071561, 0x0073982, 0x0075e0d,
	0x0078303, 0x007a865, 0x007ce32, 0x007f46c, 0x0081b11, 0x0084223,
	0x00869a3, 0x008918f, 0x008b9ea, 0x008e2b2, 0x0090be9, 0x009358e,
	0x0095fa2, 0x0098a26, 0x009b519, 0x009e07d, 0x00a0c50, 0x00a3895,
	0x00a654a, 0x00a9270, 0x00ac008, 0x00aee12, 0x00b1c8f, 0x00b4b7d,
	0x00b7adf, 0x00baab4, 0x00bdafc, 0x00c0bb8, 0x00c3ce8, 0x00c6e8c,
	0x00ca0a5, 0x00cd334, 0x00d0637, 0x00d39b0, 0x00d6d9f, 0x00da204,
	0x00dd6e0, 0x00e0c33, 0x00e41fc, 0x00e783d, 0x00eaef6, 0x00ee627,
	0x00f1dcf, 0x00f55f1, 0x00f8e8b, 0x00fc79f, 0x010012c, 0x0103b32,
	0x01075b3, 0x010b0ae, 0x010ec23, 0x0112814, 0x011647f, 0x011a166,
	0x011dec9, 0x0121ca7, 0x0125b02, 0x01299d9, 0x012d92e, 0x01318ff,
	0x013594d, 0x0139a1a, 0x013db64, 0x0141d2c, 0x0145f73, 0x014a238,
	0x014e57d, 0x0152940, 0x0156d83, 0x015b246, 0x015f789, 0x0163d4d,
	0x0168391, 0x016ca55, 0x017119b, 0x0175962, 0x017a1ab, 0x017ea76,
	0x01833c3, 0x0187d92, 0x018c7e4, 0x01912b9, 0x0195e11, 0x019a9ec,
	0x019f64b, 0x01a432e, 0x01a9096, 0x01ade81, 0x01b2cf2, 0x01b7be7,
	0x01bcb62, 0x01c1b62, 0x01c6be7, 0x01cbcf3, 0x01d0e85, 0x01d609d,
	0x01db33c, 0x01e0662, 0x01e5a0f, 0x01eae43, 0x01f02ff, 0x01f5843,
	0x01fae0f, 0x0200464, 0x0205b41, 0x020b2a7, 0x0210a96, 0x021630e,
	0x021bc10, 0x022159c, 0x0226fb2, 0x022ca52, 0x023257d, 0x0238133,
	0x023dd73, 0x0243a3f, 0x0249796, 0x024f579, 0x02553e8, 0x025b2e3,
	0x026126b, 0x026727f, 0x026d320, 0x027344e, 0x0279609, 0x027f852,
	0x0285b28, 0x028be8d, 0x0292280, 0x0298701, 0x029ec11, 0x02a51b0,
	0x02ab7de, 0x02b1e9c, 0x02b85e9, 0x02bedc5, 0x02c5632, 0x02cbf2f,
	0x02d28bd, 0x02d92db, 0x02dfd8a, 0x02e68ca, 0x02ed49c, 0x02f40ff,
	0x02fadf4, 0x0301b7b, 0x0308994, 0x030f840, 0x031677e, 0x031d74f,
	0x03247b3, 0x032b8ab, 0x0332a36, 0x0339c55, 0x0340f07, 0x034824e,
	0x034f62a, 0x0356a99, 0x035df9e, 0x0365538, 0x036cb66, 0x037422b,
	0x037b985, 0x0383174, 0x038a9fa, 0x0392316, 0x0399cc9, 0x03a1712,
	0x03a91f2, 0x03b0d69, 0x03b8978, 0x03c061e, 0x03c835c, 0x03d0131,
	0x03d7f9f, 0x03dfea5, 0x03e7e44, 0x03efe7b, 0x03f7f4c, 0x04000b5,
	0x04082b8, 0x0410554, 0x041888a, 0x0420c5a, 0x04290c5, 0x04315c9,
	0x0439b68, 0x04421a2, 0x044a877, 0x0452fe7, 0x045b7f2, 0x0464099,
	0x046c9dc, 0x04753ba, 0x047de35, 0x048694c, 0x048f500, 0x0498150,
	0x04a0e3d, 0x04a9bc8, 0x04b29ef, 0x04bb8b4, 0x04c4817, 0x04cd818,
	0x04d68b7, 0x04df9f4, 0x04e8bd0, 0x04f1e4a, 0x04fb163, 0x050451c,
	0x050d973, 0x0516e6a, 0x0520401, 0x0529a37, 0x053310d, 0x053c884,
	0x054609b, 0x054f952, 0x05592ab, 0x0562ca4, 0x056c73e, 0x057627a,
	0x057fe57, 0x0589ad6, 0x05937f7, 0x059d5ba, 0x05a741f, 0x05b1326,
	0x05bb2d1, 0x05c531e, 0x05cf40e, 0x05d95a1, 0x05e37d8, 0x05edab2,
	0x05f7e30, 0x0602252, 0x060c717, 0x0616c82, 0x0621290, 0x062b944,
	0x063609c, 0x0640899, 0x064b13b, 0x0655a83, 0x0660470, 0x066af03,
	0x0675a3c, 0x068061c, 0x068b2a1, 0x0695fcd, 0x06a0d9f, 0x06abc18,
	0x06b6b39, 0x06c1b00, 0x06ccb6f, 0x06d7c85, 0x06e2e43, 0x06ee0a9,
	0x06f93b7, 0x070476d, 0x070fbcb, 0x071b0d2, 0x0726682, 0x0731cdb,
	0x073d3dd, 0x0748b88, 0x07543dd, 0x075fcdb, 0x076b683, 0x07770d5,
	0x0782bd2, 0x078e778, 0x079a3c9, 0x07a60c5, 0x07b1e6b, 0x07bdcbd,
	0x07c9bba, 0x07d5b62, 0x07e1bb5, 0x07edcb5, 0x07f9e60, 0x08060b7,
	0x08123ba, 0x081e76a, 0x082abc7, 0x08370d0, 0x0843686, 0x084fce9,
	0x085c3f9, 0x0868bb7, 0x0875422, 0x0881d3b, 0x088e702, 0x089b176,
	0x08a7c9a, 0x08b486b, 0x08c14eb, 0x08ce21a, 0x08daff8, 0x08e7e85,
	0x08f4dc1, 0x0901dac, 0x090ee47, 0x091bf92, 0x092918c, 0x0936437,
	0x0943792, 0x0950b9d, 0x095e059, 0x096b5c5, 0x0978be3, 0x09862b1,
	0x0993a31, 0x09a1262, 0x09aeb44, 0x09bc4d8, 0x09c9f1e, 0x09d7a16,
	0x09e55c0, 0x09f321d, 0x0a00f2c, 0x0a0ecee, 0x0a1cb62, 0x0a2aa8a,
	0x0a38a64, 0x0a46af2, 0x0a54c34, 0x0a62e29, 0x0a710d2, 0x0a7f42e,
	0x0a8d83f, 0x0a9bd04, 0x0aaa27e, 0x0ab88ac, 0x0ac6f8f, 0x0ad5726,
	0x0ae3f73, 0x0af2875, 0x0b0122c, 0x0b0fc99, 0x0b1e7bc, 0x0b2d394,
	0x0b3c022, 0x0b4ad67, 0x0b59b62, 0x0b68a13, 0x0b7797b, 0x0b86999,
	0x0b95a6f, 0x0ba4bfc, 0x0bb3e3f, 0x0bc313b, 0x0bd24ed, 0x0be1958,
	0x0bf0e7a, 0x0c00455, 0x0c0fae7, 0x0c1f232, 0x0c2ea35, 0x0c3e2f1,
	0x0c4dc66, 0x0c5d693, 0x0c6d17a, 0x0c7cd1a, 0x0c8c973, 0x0c9c686,
	0x0cac453, 0x0cbc2d9, 0x0ccc21a, 0x0cdc214, 0x0cec2c9, 0x0cfc438,
	0x0d0c662, 0x0d1c947, 0x0d2cce6, 0x0d3d141, 0x0d4d656, 0x0d5dc27,
	0x0d6e2b4, 0x0d7e9fc, 0x0d8f200, 0x0d9fac0, 0x0db043c, 0x0dc0e75,
	0x0dd1969, 0x0de251b, 0x0df3189, 0x0e03eb3, 0x0e14c9b, 0x0e25b40,
	0x0e36aa2, 0x0e47ac2, 0x0e58b9f, 0x0e69d3a, 0x0e7af93, 0x0e8c2aa,
	0x0e9d67e, 0x0eaeb12, 0x0ec0063, 0x0ed1674, 0x0ee2d43, 0x0ef44d1,
	0x0f05d1e, 0x0f1762a, 0x0f28ff5, 0x0f3aa80, 0x0f4c5cb, 0x0f5e1d5,
	0x0f6fea0, 0x0f81c2a, 0x0f93a75, 0x0fa597f, 0x0fb794b, 0x0fc99d7,
	0x0fdbb24, 0x0fedd31, 0x1000000, 0x14eed74,
};

/*
 * With every color stage bypassed the panel's light output is linear in the
 * pixel value (measured on the iPad: a 50% checkerboard matches gray 128),
 * so sRGB content looks washed out. Decoding it in the plane fixes that.
 */
static bool degamma = true;

static void apple_h11p_set_degamma(struct apple_h11p *h11p)
{
	int n, i;

	if (!h11p->has_degamma)
		return;

	if (!degamma) {
		writel(GP_BYPASS_ALL, h11p->write + GP_COLOR_BYPASS);
	} else {
		for (n = 0; n < 3; n++)
			for (i = 0; i < GP_DEGAMMA_ENTRIES; i++)
				writel(apple_h11p_srgb_degamma[i],
				       h11p->write + GP_DEGAMMA +
				       n * GP_DEGAMMA_STEP + 4 * i);
		writel(GP_BYPASS_CSC | GP_BYPASS_MATRIX | GP_BYPASS_REGAMMA,
		       h11p->write + GP_COLOR_BYPASS);
	}
	apple_h11p_commit(h11p);
}

/*
 * Read-only at runtime: rewriting the tables from sysfs would race the frame
 * interrupt's commits and the clock gating of the chain. Set it on the
 * kernel command line instead.
 */
module_param(degamma, bool, 0444);
MODULE_PARM_DESC(degamma, "Decode sRGB in the plane on linear panels (default: on)");

static void apple_h11p_scanout(struct apple_h11p *h11p, bool on)
{
	u32 ctrl = readl(h11p->read + GP_CTRL);

	writel(on ? ctrl | GP_CTRL_ENABLE : ctrl & ~GP_CTRL_ENABLE,
	       h11p->write + GP_CTRL);
}

/*
 * ---- panel power ----
 *
 * The panel (timing controller, drivers) is by far the largest consumer
 * left when the screen is dark: about 1.6 W. Its supply is a switch behind
 * the SMC. The pipe and the transmitter keep running while it is off (they
 * need a full cold start otherwise, and a pipe whose output stalls freezes
 * until its domains are cycled), so the transmitter is told that the panel
 * is still plugged; without that it stops taking pixels when the panel's
 * hot plug line drops.
 *
 * When the supply returns the timing controller has forgotten its link
 * configuration. It is written again as the boot loader left it, including
 * the link power management bit without which the link never stays up, then
 * the training patterns are sent by time. The panel supports training
 * without the AUX handshake (DPCD 0x003 bit 6) and reports symbol lock only
 * once the patterns are over, so the status is polled afterwards.
 */
#define TX_SYS_CTL_3	0x608	/* bit 6 hot plug state, bits 5:4 force it */
#define TX_PATTERN	0x688	/* bits 1:0 training pattern, bit 5 scrambling off */

static bool panel_power = true;
module_param(panel_power, bool, 0644);
MODULE_PARM_DESC(panel_power, "Switch the panel supply off while the screen is off");

/* test knobs: wait between the plane-off commit and the supply, leave the plane on */
static unsigned int panel_off_delay_ms = 50;
module_param(panel_off_delay_ms, uint, 0644);
static bool panel_keep_scanout = true;
module_param(panel_keep_scanout, bool, 0644);

/*
 * Bringing the panel back runs inside an atomic commit with the modeset locks
 * held. However the AUX channel misbehaves, it must not take longer than this
 * in total; afterwards every AUX wait gives up at once and the power-on
 * reports a failed link.
 */
#define H11P_PANEL_ON_TIMEOUT_MS	5000

static bool apple_h11p_expired(struct apple_h11p *h11p)
{
	return h11p->aux_deadline && ktime_after(ktime_get(), h11p->aux_deadline);
}

static int apple_h11p_aux_once(struct apple_h11p *h11p, u8 cmd, u32 addr,
			       const u8 *out, u8 *in, int len, u8 *reply)
{
	void __iomem *t = h11p->tx;
	bool rd = cmd & 1;
	u32 sta, ints;
	int i, cnt;

	writel(0x200, t + 0x790);
	if (!rd)
		for (i = 0; i < len; i++)
			writel(out[i], t + 0xc00 + 4 * i);
	writel(len ? (len - 1) & 0xff : 0, t + 0x794);
	writel(addr & 0xff, t + 0x798);
	writel((addr >> 8) & 0xff, t + 0x79c);
	writel(cmd << 4 | ((addr >> 16) & 0xf), t + 0x7a0);
	writel(3, t + 0x3dc);
	writel((readl(t + 0x7a4) & ~2) | (len ? 0 : 2), t + 0x7a4);
	writel(readl(t + 0x7a4) | 1, t + 0x7a4);
	for (i = 0; i < 500 && (readl(t + 0x7a4) & 1) && !apple_h11p_expired(h11p); i++)
		usleep_range(1000, 1200);
	sta = readl(t + 0x780);
	ints = readl(t + 0x3dc);
	*reply = readl(t + 0x78c);
	writel(3, t + 0x3dc);
	if (readl(t + 0x7a4) & 1) {
		writel(readl(t + 0x7a4) & ~1, t + 0x7a4);
		return -ETIMEDOUT;
	}
	if ((sta & 0xf) || (ints & 1))
		return -EIO;
	if (!rd)
		return len;
	cnt = min_t(int, len, readl(t + 0x790) & 0x1ff);
	for (i = 0; i < cnt; i++)
		in[i] = readl(t + 0xc00 + 4 * i);
	return cnt;
}

static int apple_h11p_aux(struct apple_h11p *h11p, u8 cmd, u32 addr,
			  const u8 *out, u8 *in, int len)
{
	int ret = -EIO, k;
	u8 reply = 0;

	for (k = 0; k < 8; k++) {
		if (k && apple_h11p_expired(h11p))
			return -ETIMEDOUT;
		ret = apple_h11p_aux_once(h11p, cmd, addr, out, in, len, &reply);
		if (ret >= 0 && !(reply & 0xf))
			return ret == len ? 0 : -EIO;
		if (ret >= 0)
			ret = -EAGAIN;	/* NACK or DEFER */
		usleep_range(2000, 2500);
	}
	return ret;
}

static int apple_h11p_dpcd_read(struct apple_h11p *h11p, u32 addr, u8 *buf, int n)
{
	return apple_h11p_aux(h11p, 0x9, addr, NULL, buf, n);
}

static int apple_h11p_dpcd_write(struct apple_h11p *h11p, u32 addr, const u8 *buf, int n)
{
	return apple_h11p_aux(h11p, 0x8, addr, buf, NULL, n);
}

static int apple_h11p_dpcd_writeb(struct apple_h11p *h11p, u32 addr, u8 v)
{
	return apple_h11p_dpcd_write(h11p, addr, &v, 1);
}

/* all four lanes locked and aligned, and the panel takes the stream */
static bool apple_h11p_link_ok(struct apple_h11p *h11p)
{
	u8 st[4];

	if (apple_h11p_dpcd_read(h11p, 0x202, st, 4))
		return false;
	return st[0] == 0x77 && st[1] == 0x77 && (st[2] & 1) && (st[3] & 1);
}

/* What the boot loader configured, read once while the link it trained is up. */
static int apple_h11p_panel_snapshot(struct apple_h11p *h11p)
{
	int ret;

	if (!apple_h11p_link_ok(h11p))
		return -ENOLINK;
	ret = apple_h11p_dpcd_read(h11p, 0x100, h11p->dp_link, 2);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x107, &h11p->dp_spread, 1);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x10a, &h11p->dp_edp, 1);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x116, &h11p->dp_alpm, 1);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x451, h11p->dp_agile, 3);
	h11p->tx_pattern = readl(h11p->tx + TX_PATTERN) & ~0x2fu;
	return ret;
}

static int apple_h11p_panel_link(struct apple_h11p *h11p)
{
	void __iomem *t = h11p->tx;
	int ret, i;
	u8 v;

	/* the timing controller answers a few milliseconds after its supply is back */
	for (i = 0; i < 100; i++) {
		ret = apple_h11p_dpcd_read(h11p, 0x000, &v, 1);
		if (!ret || apple_h11p_expired(h11p))
			break;
		usleep_range(5000, 6000);
	}
	if (ret)
		return ret;
	ret = apple_h11p_dpcd_writeb(h11p, 0x600, 1);
	if (!ret)
		ret = apple_h11p_dpcd_write(h11p, 0x100, h11p->dp_link, 2);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x107, h11p->dp_spread);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x10a, h11p->dp_edp);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x116, h11p->dp_alpm);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x451, h11p->dp_agile[0]);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x453, h11p->dp_agile[2]);
	if (ret)
		return ret;
	writel(h11p->tx_pattern | 0x21, t + TX_PATTERN);
	usleep_range(2000, 2500);
	writel(h11p->tx_pattern | 0x22, t + TX_PATTERN);
	usleep_range(2000, 2500);
	writel(h11p->tx_pattern, t + TX_PATTERN);
	for (i = 0; i < 40; i++) {
		usleep_range(10000, 11000);
		if (apple_h11p_link_ok(h11p))
			return 0;
		if (apple_h11p_expired(h11p))
			return -ETIMEDOUT;
	}
	return -ENOLINK;
}

/*
 * With the panel off nothing needs the pipe or the transmitter, and they
 * draw another 0.25 W. Their power states are set to "clock gated", not
 * "power gated": everything keeps its registers and tables (several of
 * which cannot be read back to be restored) and the pipe simply carries on
 * when the clocks return. Only the transmitter's serializer has to be reset
 * then, otherwise the link never trains. No register of the chain may be
 * touched while it is gated.
 */
static bool panel_gate = true;
module_param(panel_gate, bool, 0644);
MODULE_PARM_DESC(panel_gate, "Clock gate the display chain while the panel is off");

/*
 * Gating waits a moment after the screen went dark, so that a quick off/on
 * does not stop and restart the chain, and pauses after each state.
 */
static unsigned int gate_delay_ms = 1500;
module_param(gate_delay_ms, uint, 0644);
static unsigned int gate_step_ms = 20;
module_param(gate_step_ms, uint, 0644);

/* the two above, bounded: a mistyped value must not stall commits or suspend */
static unsigned int apple_h11p_gate_delay_ms(void)
{
	return min(READ_ONCE(gate_delay_ms), 10000U);
}

static unsigned int apple_h11p_gate_step_ms(void)
{
	return min(READ_ONCE(gate_step_ms), 1000U);
}

static void apple_h11p_unmap(void *p)
{
	iounmap((void __iomem *)p);
}

/* front end, back end, transmitter, layer 0, layer 1, post processing; parents first */
#define H11P_PS_COUNT	6

static void apple_h11p_ps_set(struct apple_h11p *h11p, int idx, u32 state)
{
	void __iomem *a = h11p->ps + 8 * idx;
	int i;

	writel((readl(a) & ~0xfu) | state, a);
	for (i = 0; i < 200 && ((readl(a) >> 4) & 0xf) != state; i++)
		usleep_range(500, 600);
	if (((readl(a) >> 4) & 0xf) != state)
		dev_warn(h11p->drm.dev, "power state %d stays at %08x\n", idx, readl(a));
	if (apple_h11p_gate_step_ms())
		msleep(apple_h11p_gate_step_ms());
}

/*
 * The chain may only lose its clocks at rest. If the timing generator still
 * runs, the pipe underruns in the middle of a frame and the transmitter
 * loses its video input; the link trains afterwards and the frame counter
 * runs, but the panel shows stripes until the next boot. The order is the one
 * the vendor driver uses before it powers the chain down: the transmitter
 * stops taking video, then the timing generator stops.
 */
#define TX_VIDEO_CTL_1	0x020	/* bit 7 video enable */
#define TX_ALPM_CTL_1	0x110	/* bits 6:4 link power management on */
#define TX_INT_STA_1	0x3c4	/* bit 4 line sync missing, write 1 to clear */
#define TX_INT_MASK_1	0x3e0
#define VFTG_CTRL	0x48024	/* 31 enable, 30 running, 29 set with enable, 15 update strobe */

static void apple_h11p_vftg(struct apple_h11p *h11p, bool on)
{
	u32 v = readl(h11p->read + VFTG_CTRL) & 0xffff3fff;

	v = on ? v | 0xa0000000 : v & 0x7fffffff;
	writel(v | 0x8000, h11p->write + VFTG_CTRL);
	if (readl_poll_timeout(h11p->read + VFTG_CTRL, v, !(v & 0x8000), 500, 50000) ||
	    (!on && readl_poll_timeout(h11p->read + VFTG_CTRL, v, !(v & BIT(30)), 500, 50000)))
		dev_warn(h11p->drm.dev, "timing generator did not %s (%08x)\n", on ? "start" : "stop", v);
}

static void apple_h11p_video_stop(struct apple_h11p *h11p)
{
	writel(readl(h11p->tx + TX_INT_MASK_1) & ~0x10u, h11p->tx + TX_INT_MASK_1);
	writel(readl(h11p->tx + TX_SYS_CTL_3) & ~2u, h11p->tx + TX_SYS_CTL_3);
	writel(readl(h11p->tx + TX_VIDEO_CTL_1) & ~0x80u, h11p->tx + TX_VIDEO_CTL_1);
	apple_h11p_vftg(h11p, false);
}

static void apple_h11p_video_start(struct apple_h11p *h11p)
{
	static const u16 alpm[] = { 0x120, 0x124, 0x130, 0x154, 0x114 };
	u32 ctl = readl(h11p->tx + TX_ALPM_CTL_1);
	int i;

	/*
	 * The serializer reset puts the transmitter's copies of the link power
	 * management timings (0x158, 0x15c) back to their defaults. They are
	 * taken over again when the function is switched on; with the defaults
	 * the panel shows stripes although the link is up.
	 */
	writel((ctl & ~0xf0u) | 0x80, h11p->tx + TX_ALPM_CTL_1);
	msleep(20);
	for (i = 0; i < ARRAY_SIZE(alpm); i++)
		writel(readl(h11p->tx + alpm[i]), h11p->tx + alpm[i]);
	writel(ctl, h11p->tx + TX_ALPM_CTL_1);
	msleep(20);
	apple_h11p_vftg(h11p, true);
	writel(0x10, h11p->tx + TX_INT_STA_1);
	writel(readl(h11p->tx + TX_INT_MASK_1) | 0x10, h11p->tx + TX_INT_MASK_1);
	writel(readl(h11p->tx + TX_VIDEO_CTL_1) | 0x80, h11p->tx + TX_VIDEO_CTL_1);
	writel(readl(h11p->tx + TX_SYS_CTL_3) | 2, h11p->tx + TX_SYS_CTL_3);
}

static void apple_h11p_gate(struct apple_h11p *h11p)
{
	int i;

	if (!h11p->ps || !panel_gate || h11p->gated)
		return;
	disable_irq(h11p->irq);
	h11p->gated = true;
	apple_h11p_video_stop(h11p);
	for (i = H11P_PS_COUNT - 1; i >= 0; i--)
		apple_h11p_ps_set(h11p, i, 4);
}

static void apple_h11p_ungate(struct apple_h11p *h11p)
{
	int i;

	if (!h11p->gated)
		return;
	for (i = 0; i < H11P_PS_COUNT; i++)
		apple_h11p_ps_set(h11p, i, 0xf);
	msleep(20);
	writel(readl(h11p->tx + 0x18) | 2, h11p->tx + 0x18);
	usleep_range(1000, 1200);
	writel(readl(h11p->tx + 0x18) & ~2u, h11p->tx + 0x18);
	usleep_range(1000, 1200);
	apple_h11p_video_start(h11p);
	h11p->gated = false;
	enable_irq(h11p->irq);
}

static void apple_h11p_gate_work(struct work_struct *work)
{
	struct apple_h11p *h11p = container_of(to_delayed_work(work), struct apple_h11p, gate_work);

	apple_h11p_gate(h11p);
}

static void apple_h11p_panel_off(struct apple_h11p *h11p)
{
	if (!h11p->panel_supply || !panel_power || h11p->panel_is_off)
		return;
	writel(readl(h11p->tx + TX_SYS_CTL_3) | 0x30, h11p->tx + TX_SYS_CTL_3);
	gpiod_set_value_cansleep(h11p->panel_supply, 0);
	h11p->panel_off_time = ktime_get();
	h11p->panel_is_off = true;
	if (h11p->ps && panel_gate)
		schedule_delayed_work(&h11p->gate_work,
				      msecs_to_jiffies(apple_h11p_gate_delay_ms()));
}

static void apple_h11p_panel_on(struct apple_h11p *h11p)
{
	ktime_t t0;
	int ret = 0, try;
	s64 off;

	if (!h11p->panel_is_off)
		return;
	h11p->aux_deadline = ktime_add_ms(ktime_get(), H11P_PANEL_ON_TIMEOUT_MS);
	cancel_delayed_work_sync(&h11p->gate_work);
	apple_h11p_ungate(h11p);
	for (try = 0; try < 3; try++) {
		/* out of time: report the last failure, the supply is switched on below */
		if (try && apple_h11p_expired(h11p))
			break;
		/* the supply has to be off for half a second before it may return */
		off = ktime_ms_delta(ktime_get(), h11p->panel_off_time);
		if (off < 500)
			msleep(500 - off);
		gpiod_set_value_cansleep(h11p->panel_supply, 1);
		t0 = ktime_get();
		ret = apple_h11p_panel_link(h11p);
		if (!ret) {
			dev_dbg(h11p->drm.dev, "panel link up %lld ms after its supply (try %d)\n",
				ktime_ms_delta(ktime_get(), t0), try);
			break;
		}
		dev_warn(h11p->drm.dev, "panel link did not come up (%d), try %d\n", ret, try);
		gpiod_set_value_cansleep(h11p->panel_supply, 0);
		h11p->panel_off_time = ktime_get();
	}
	if (ret)	/* leave it powered: a later training attempt may still work */
		gpiod_set_value_cansleep(h11p->panel_supply, 1);
	h11p->aux_deadline = 0;
	h11p->panel_is_off = false;
}

/*
 * For unbind and reboot: whoever drives the display next (a rebound driver,
 * a kexec'd kernel) must not find the chain clock gated, the panel without
 * supply or the interrupt disabled. Ungating also re-enables the interrupt.
 */
static void apple_h11p_restore_chain(struct apple_h11p *h11p)
{
	cancel_delayed_work_sync(&h11p->gate_work);
	apple_h11p_panel_on(h11p);
}

/* The tables and the bypass word stay as they are while the plane is off; this is for testing only. */
static bool degamma_on_enable;
module_param(degamma_on_enable, bool, 0644);

static void apple_h11p_pipe_enable(struct drm_simple_display_pipe *pipe,
				   struct drm_crtc_state *crtc_state,
				   struct drm_plane_state *plane_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	u32 surface = h11p->live_surface, stride = h11p->live_stride;
	u32 format = h11p->live_format;

	if (plane_state && plane_state->fb) {
		surface = lower_32_bits(drm_fb_dma_get_gem_addr(plane_state->fb, plane_state, 0));
		stride = plane_state->fb->pitches[0];
		format = plane_state->fb->format->format == DRM_FORMAT_XRGB2101010 ?
			 GP_FORMAT_XRGB2101010 : GP_FORMAT_XRGB8888;
	}
	apple_h11p_panel_on(h11p);
	/* plane on and what it shows in a single commit, a frame after the last one */
	apple_h11p_commit_gap(h11p);
	if (degamma_on_enable) {
		apple_h11p_set_degamma(h11p);
		apple_h11p_commit_gap(h11p);
	}
	apple_h11p_scanout(h11p, true);
	if (plane_state && plane_state->fb)
		apple_h11p_write_flip(h11p, surface, stride, format);
	else
		apple_h11p_commit(h11p);
	/* the frame interrupt may commit a flip as soon as vblank is on */
	apple_h11p_commit_gap(h11p);
	drm_panel_enable(h11p->panel);
	backlight_enable(h11p->backlight);
	drm_crtc_vblank_on(&pipe->crtc);
	apple_h11p_send_event(pipe);
}

/*
 * Turning the panel off is what makes the screen go dark when the compositor
 * blanks it. Without it the last frame stays lit and the phone looks frozen.
 */
static void apple_h11p_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	spin_lock_irq(&h11p->drm.event_lock);
	h11p->flip_pending = false;
	if (h11p->held_event) {
		drm_crtc_send_vblank_event(&pipe->crtc, h11p->held_event);
		h11p->held_event = NULL;
		drm_crtc_vblank_put(&pipe->crtc);
	}
	spin_unlock_irq(&h11p->drm.event_lock);
	drm_crtc_vblank_off(&pipe->crtc);
	backlight_disable(h11p->backlight);
	drm_panel_disable(h11p->panel);
	/* the frame interrupt may just have committed a flip */
	apple_h11p_commit_gap(h11p);
	if (!(panel_keep_scanout && h11p->panel_supply && panel_power)) {
		apple_h11p_scanout(h11p, false);
		apple_h11p_commit(h11p);
	}
	/* only where the supply is really switched below */
	if (h11p->panel_supply && panel_power && panel_off_delay_ms)
		msleep(min(READ_ONCE(panel_off_delay_ms), 1000U));
	apple_h11p_panel_off(h11p);
}

static void apple_h11p_pipe_update(struct drm_simple_display_pipe *pipe,
				   struct drm_plane_state *old_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	struct drm_plane_state *state = pipe->plane.state;
	struct drm_crtc *crtc = &pipe->crtc;
	unsigned long flags;

	/* nothing may touch the chain once it is (about to be) gated; enable writes the buffer */
	if (h11p->gated || h11p->panel_is_off) {
		apple_h11p_send_event(pipe);
		return;
	}

	/*
	 * Hand the flip to the frame interrupt, which writes it and sends the
	 * event. Without a running vblank, or with the previous event still
	 * held, fall back to writing now.
	 */
	if (flip_in_irq && state && state->fb && crtc->state->active &&
	    drm_crtc_vblank_get(crtc) == 0) {
		spin_lock_irqsave(&h11p->drm.event_lock, flags);
		if (!h11p->held_event) {
			h11p->next_surface = lower_32_bits(
				drm_fb_dma_get_gem_addr(state->fb, state, 0));
			h11p->next_stride = state->fb->pitches[0];
			h11p->next_format =
				state->fb->format->format == DRM_FORMAT_XRGB2101010 ?
				GP_FORMAT_XRGB2101010 : GP_FORMAT_XRGB8888;
			h11p->flip_pending =
				h11p->next_surface != h11p->live_surface ||
				h11p->next_stride != h11p->live_stride ||
				h11p->next_format != h11p->live_format;
			if (crtc->state->event) {
				h11p->held_event = crtc->state->event;
				h11p->held_count = apple_h11p_flip_delay();
				crtc->state->event = NULL;
				spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
				return;
			}
			spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
			drm_crtc_vblank_put(crtc);
			return;
		}
		spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
		drm_crtc_vblank_put(crtc);
	}

	apple_h11p_flip(h11p, pipe->plane.state);
	apple_h11p_send_event(pipe);
}

static int apple_h11p_pipe_check(struct drm_simple_display_pipe *pipe,
				 struct drm_plane_state *plane_state,
				 struct drm_crtc_state *crtc_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);
	struct drm_framebuffer *fb = plane_state->fb;
	dma_addr_t addr;

	if (!fb)
		return 0;

	addr = drm_fb_dma_get_gem_addr(fb, plane_state, 0);

	/*
	 * Whatever supplies the high bits is set for the window iBoot's own
	 * framebuffer lives in, so a buffer outside it would be fetched from
	 * the wrong place entirely.
	 */
	if ((addr >> 32) != (h11p->surface_hi))
		return -EINVAL;
	if (!IS_ALIGNED(addr, GP_SURFACE_ALIGN))
		return -EINVAL;
	if (!IS_ALIGNED(fb->pitches[0], GP_SURFACE_ALIGN))
		return -EINVAL;

	return 0;
}

static const struct drm_simple_display_pipe_funcs apple_h11p_pipe_funcs = {
	.enable = apple_h11p_pipe_enable,
	.disable = apple_h11p_pipe_disable,
	.update = apple_h11p_pipe_update,
	.check = apple_h11p_pipe_check,
	.enable_vblank = apple_h11p_enable_vblank,
	.disable_vblank = apple_h11p_disable_vblank,
	/*
	 * No .prepare_fb: the default waits on the implicit fence, which is
	 * all a contiguous buffer the hardware scans directly needs.
	 */
};

static const u32 apple_h11p_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XRGB2101010,
};

static const struct drm_mode_config_funcs apple_h11p_mode_config_funcs = {
	/*
	 * The dirty variant is load bearing even though the hardware scans
	 * this buffer directly: fbdev renders into a shadow and only the
	 * damage path copies it across. Without it the console draws into
	 * nothing and the panel stays black.
	 */
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * The default dumb buffer pitch is the line length with no rounding, and this
 * hardware wants it aligned like the addresses are.
 */
static int apple_h11p_dumb_create(struct drm_file *file_priv,
				  struct drm_device *drm,
				  struct drm_mode_create_dumb *args)
{
	args->pitch = ALIGN(DIV_ROUND_UP(args->width * args->bpp, 8),
			    GP_SURFACE_ALIGN);
	args->size = args->pitch * args->height;

	return drm_gem_dma_dumb_create_internal(file_priv, drm, args);
}

/*
 * Without this the driver has no fops, and drm_fbdev_dma_fb_open() goes
 * straight through driver->fops->owner and oopses the moment anything opens
 * the framebuffer. fbcon does exactly that when it binds, which is why every
 * boot that took the console died there.
 */
DEFINE_DRM_GEM_DMA_FOPS(apple_h11p_fops);

static const struct drm_driver apple_h11p_driver = {
	.fops = &apple_h11p_fops,
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.name = "apple-h11p",
	.desc = "Apple H11P display pipe",
	.major = 0,
	.minor = 1,
	DRM_FBDEV_DMA_DRIVER_OPS,
	DRM_GEM_DMA_DRIVER_OPS_VMAP_WITH_DUMB_CREATE(apple_h11p_dumb_create),
};

/*
 * Take the mode from the registers iBoot programmed. Only the visible size is
 * real: the blanking and the clock are made up, because nothing here ever
 * programs the timing, and they exist so userspace has a mode to look at.
 */
/*
 * Builds on what iBoot left, so it must run once per boot. The driver is
 * built in, so it does.
 */
static void apple_h11p_boost_color(struct apple_h11p *h11p)
{
	s32 cal[9];
	int r, c, k;

	for (k = 0; k < 9; k++)
		cal[k] = (s16)readl(h11p->read + WPC_MATRIX + 4 * k);

	for (r = 0; r < 3; r++) {
		for (c = 0; c < 3; c++) {
			s32 v = 0;

			for (k = 0; k < 3; k++)
				v += cal[r * 3 + k] * apple_h11p_saturation[k * 3 + c];
			writel((u16)DIV_ROUND_CLOSEST(v, 4096),
			       h11p->write + WPC_MATRIX + 4 * (r * 3 + c));
		}
	}
	writel(1, h11p->write + WPC_LATCH);
}

/*
 * The status bit for the frame interrupt latches whether or not it is enabled,
 * so the refresh rate iBoot set up can be timed before the interrupt is
 * requested: clear it, wait for it, a few times over. T8027 (iPad Pro, 120 Hz
 * panel) is why this is not a constant.
 */
static u32 apple_h11p_measure_refresh(struct apple_h11p *h11p)
{
	ktime_t t0 = 0, t;
	u32 v;
	int i, ret;

	for (i = 0; i < 9; i++) {
		writel(IRQ_VBLANK, h11p->write + IRQ_STATUS);
		ret = readl_poll_timeout(h11p->read + IRQ_STATUS, v,
					 v & IRQ_VBLANK, 50, 100000);
		if (ret)
			return 60;
		t = ktime_get();
		if (i == 0)
			t0 = t;
	}
	t = ktime_sub(t, t0);
	if (!ktime_to_ns(t))
		return 60;
	return DIV_ROUND_CLOSEST_ULL(8ULL * NSEC_PER_SEC, ktime_to_ns(t));
}

static void apple_h11p_read_mode(struct apple_h11p *h11p)
{
	u32 size = readl(h11p->read + GP_DST_SIZE);
	u32 width = size >> 16;
	u32 height = size & 0xffff;

	h11p->mode = (struct drm_display_mode) {
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		.clock = width * height * h11p->refresh / 1000,
		.hdisplay = width,
		.hsync_start = width,
		.hsync_end = width,
		.htotal = width,
		.vdisplay = height,
		.vsync_start = height,
		.vsync_end = height,
		.vtotal = height,
	};

	drm_mode_set_name(&h11p->mode);
}

/*
 * The surface register holds 32 bits and the pipe fetches from a 36 bit
 * address, so the high bits come from somewhere this driver does not program.
 * Rather than assume, take them from the framebuffer iBoot handed over, and
 * check the low half against what the pipe is really fetching. If those two
 * disagree then this reasoning is wrong and scanning out of our own buffer
 * would put the display somewhere unpredictable, so refuse instead.
 */
static int apple_h11p_read_surface_hi(struct apple_h11p *h11p)
{
	struct device_node *fb;
	struct resource res;
	u32 live;
	int ret;

	/*
	 * By compatible, not by path: the loader renames the node to
	 * framebuffer@<address>, so "/chosen/framebuffer" does not match it.
	 */
	fb = of_find_compatible_node(NULL, NULL, "simple-framebuffer");
	if (!fb)
		return -ENODEV;

	ret = of_address_to_resource(fb, 0, &res);
	of_node_put(fb);
	if (ret)
		return ret;

	/*
	 * A loader that keeps a notch out of the framebuffer hands it over
	 * further in than the pipe's own base, never behind it. All this
	 * needs is the high half, which the register cannot hold.
	 */
	live = readl(h11p->read + GP_SURFACE);
	if (lower_32_bits(res.start) < live) {
		drm_err(&h11p->drm,
			"framebuffer %pa is behind the scanout at 0x%08x\n",
			&res.start, live);
		return -ERANGE;
	}

	h11p->surface_hi = upper_32_bits(res.start);

	return 0;
}

static const struct dev_pm_domain_attach_data apple_h11p_pd_data = {
	.pd_flags = PD_FLAG_DEV_LINK_ON,
};

static int apple_h11p_probe(struct platform_device *pdev)
{
	struct apple_h11p *h11p;
	struct drm_device *drm;
	struct device_node *np;
	u32 idle;
	int ret;

	h11p = devm_drm_dev_alloc(&pdev->dev, &apple_h11p_driver,
				  struct apple_h11p, drm);
	if (IS_ERR(h11p))
		return PTR_ERR(h11p);

	/*
	 * The iPad's eDP panel has no driver: iBoot trains the link and it
	 * stays up, so a pipe without a panel just leaves it alone.
	 */
	np = of_parse_phandle(pdev->dev.of_node, "panel", 0);
	if (np) {
		h11p->panel = of_drm_find_panel(np);
		of_node_put(np);
		if (IS_ERR(h11p->panel))
			return dev_err_probe(&pdev->dev, PTR_ERR(h11p->panel),
					     "no panel\n");
	}

	h11p->backlight = devm_of_find_backlight(&pdev->dev);
	if (IS_ERR(h11p->backlight))
		return dev_err_probe(&pdev->dev, PTR_ERR(h11p->backlight),
				     "no backlight\n");

	drm = &h11p->drm;
	platform_set_drvdata(pdev, h11p);

	h11p->read = devm_platform_ioremap_resource_byname(pdev, "read");
	if (IS_ERR(h11p->read))
		return PTR_ERR(h11p->read);

	h11p->write = devm_platform_ioremap_resource_byname(pdev, "write");
	if (IS_ERR(h11p->write))
		return PTR_ERR(h11p->write);

	/*
	 * Panel power is optional: it needs the transmitter's registers, the
	 * supply switch and a link whose configuration can be read back (done
	 * further down). The switch sits behind the SMC, which may come up after
	 * this driver, so it is taken here, before anything is written and
	 * before simpledrm is removed: a deferral leaves the screen as it is.
	 * Any other error only turns the feature off.
	 */
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "dptx")) {
		void __iomem *tx = devm_platform_ioremap_resource_byname(pdev, "dptx");

		if (IS_ERR(tx)) {
			dev_warn(&pdev->dev, "no transmitter registers (%d), no panel power\n",
				 (int)PTR_ERR(tx));
		} else {
			h11p->tx = tx;
			h11p->panel_supply = devm_gpiod_get_optional(&pdev->dev, "panel-supply",
								     GPIOD_OUT_HIGH);
			if (IS_ERR(h11p->panel_supply)) {
				ret = PTR_ERR(h11p->panel_supply);
				h11p->panel_supply = NULL;
				if (ret == -EPROBE_DEFER)
					return dev_err_probe(&pdev->dev, ret, "no panel supply switch\n");
				dev_warn(&pdev->dev, "no panel supply switch (%d), no panel power\n", ret);
			}
		}
	}

	/*
	 * Every disp0 domain is already on, left that way by iBoot, and until
	 * now simpledrm was what kept them there. It goes away further down,
	 * so this has to hold them before that happens, and attaching is not
	 * holding: without PD_FLAG_DEV_LINK_ON the links are made inactive,
	 * nothing ever resumes them because this device never uses runtime
	 * PM, and the domains go off the moment simpledrm lets go. That was
	 * the black panel. simpledrm gets the same effect by adding its links
	 * with DL_FLAG_RPM_ACTIVE itself.
	 */
	ret = devm_pm_domain_attach_list(&pdev->dev, &apple_h11p_pd_data,
					 &h11p->pds);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "no power domains\n");

	/*
	 * DRAM starts at 0x800000000 on this phone, so a 32 bit mask, which is
	 * what a platform device gets by default, can allocate nothing at all
	 * and every buffer comes back as -ENOMEM. 36 bits covers DRAM, and
	 * since all of it is inside the 0x8 window, every allocation lands
	 * where the pipe's spliced high bits point anyway.
	 */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(36));
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "no 36 bit DMA\n");

	/*
	 * On T8027 DRAM crosses from the 0x8 into the 0x9 window, so buffers
	 * must come from a pool inside the window the pipe's high bits point
	 * at. The device tree gives one through memory-region.
	 */
	if (of_property_present(pdev->dev.of_node, "memory-region")) {
		ret = of_reserved_mem_device_init(&pdev->dev);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "no buffer pool\n");
	}

	ret = apple_h11p_read_surface_hi(h11p);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "cannot tell where the pipe is fetching from\n");

	h11p->has_degamma = of_property_read_bool(pdev->dev.of_node,
						  "apple,linear-panel");
	apple_h11p_set_degamma(h11p);
	if (!of_property_read_u32(pdev->dev.of_node, "apple,idle-subframes",
				  &idle) && idle <= 8) {
		writel(idle, h11p->write + VFTG_IDLE_SUBFRAMES);
		msleep(50);
	}
	h11p->refresh = apple_h11p_measure_refresh(h11p);
	apple_h11p_read_mode(h11p);
	if (!of_property_read_bool(pdev->dev.of_node, "apple,no-color-boost"))
		apple_h11p_boost_color(h11p);
	drm_info(drm, "%ux%u@%u, surface high bits 0x%x\n", h11p->mode.hdisplay,
		 h11p->mode.vdisplay, h11p->refresh, h11p->surface_hi);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = h11p->mode.hdisplay;
	drm->mode_config.max_width = h11p->mode.hdisplay;
	drm->mode_config.min_height = h11p->mode.vdisplay;
	drm->mode_config.max_height = h11p->mode.vdisplay;
	drm->mode_config.funcs = &apple_h11p_mode_config_funcs;

	drm_connector_helper_add(&h11p->connector,
				 &apple_h11p_connector_helper_funcs);
	ret = drm_connector_init(drm, &h11p->connector,
				 &apple_h11p_connector_funcs,
				 h11p->panel ? DRM_MODE_CONNECTOR_DSI :
					       DRM_MODE_CONNECTOR_eDP);
	if (ret)
		return ret;

	/*
	 * The 10 bit word iBoot leaves is not plain XRGB2101010 on the iPad:
	 * dark colors come out black, as they would with Apple's extended
	 * range encoding, where black is 384. Offer 8 bit only there.
	 */
	ret = drm_simple_display_pipe_init(drm, &h11p->pipe, &apple_h11p_pipe_funcs,
					   apple_h11p_formats,
					   of_property_read_bool(pdev->dev.of_node,
								 "apple,no-xrgb2101010") ?
					   1 : ARRAY_SIZE(apple_h11p_formats), NULL,
					   &h11p->connector);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
	h11p->irq = ret;
	INIT_DELAYED_WORK(&h11p->gate_work, apple_h11p_gate_work);
	ret = devm_request_irq(&pdev->dev, ret, apple_h11p_irq, 0,
			       dev_name(&pdev->dev), h11p);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	/*
	 * simpledrm is on the same framebuffer, so it has to go before this
	 * driver registers or the two of them fight over the screen.
	 */
	ret = aperture_remove_all_conflicting_devices(apple_h11p_driver.name);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "could not take the screen\n");

	/* panel power, see the top of probe: the boot loader's link configuration */
	if (h11p->panel_supply) {
		h11p->aux_deadline = ktime_add_ms(ktime_get(), H11P_PANEL_ON_TIMEOUT_MS);
		ret = apple_h11p_panel_snapshot(h11p);
		h11p->aux_deadline = 0;
		if (ret) {
			dev_warn(&pdev->dev, "panel link not readable (%d), its supply stays on\n", ret);
			h11p->panel_supply = NULL;
		} else {
			struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ps");

			/*
			 * Inside the power manager's register block, so not claimed.
			 * Non-posted like all MMIO of this SoC: a write through a
			 * plain ioremap() hangs the machine.
			 */
			if (r && resource_size(r) >= 8 * H11P_PS_COUNT) {
				h11p->ps = ioremap_np(r->start, resource_size(r));
				if (h11p->ps && devm_add_action_or_reset(&pdev->dev, apple_h11p_unmap,
									  (void *)h11p->ps))
					h11p->ps = NULL;
			}
			dev_info(&pdev->dev, "panel power: link %02x %02x, alpm %02x%s\n",
				 h11p->dp_link[0], h11p->dp_link[1], h11p->dp_alpm,
				 h11p->ps ? ", chain clock gating" : "");
		}
	}

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);

	return 0;
}

static void apple_h11p_remove(struct platform_device *pdev)
{
	struct apple_h11p *h11p = platform_get_drvdata(pdev);

	drm_dev_unplug(&h11p->drm);
	drm_atomic_helper_shutdown(&h11p->drm);
	apple_h11p_restore_chain(h11p);
	/*
	 * The plane may have been left fetching for the panel power path; the
	 * buffers go away with the device, so stop it as a disable without
	 * panel power does.
	 */
	apple_h11p_commit_gap(h11p);
	apple_h11p_scanout(h11p, false);
	apple_h11p_commit(h11p);
}

static void apple_h11p_shutdown(struct platform_device *pdev)
{
	struct apple_h11p *h11p = platform_get_drvdata(pdev);

	/* hand over a chain that is clocked, with the panel powered */
	if (h11p)
		apple_h11p_restore_chain(h11p);
}

static int apple_h11p_suspend(struct device *dev)
{
	struct apple_h11p *h11p = dev_get_drvdata(dev);
	int ret = drm_mode_config_helper_suspend(&h11p->drm);

	/* the chain should sleep too: do now what the delayed work would have done later */
	if (!ret && cancel_delayed_work_sync(&h11p->gate_work)) {
		msleep(apple_h11p_gate_delay_ms());
		apple_h11p_gate(h11p);
	}
	return ret;
}

static int apple_h11p_resume(struct device *dev)
{
	struct apple_h11p *h11p = dev_get_drvdata(dev);

	return drm_mode_config_helper_resume(&h11p->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_h11p_pm_ops, apple_h11p_suspend, apple_h11p_resume);

static const struct of_device_id apple_h11p_of_table[] = {
	{ .compatible = "apple,t8020-display-pipe" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_h11p_of_table);

static struct platform_driver apple_h11p_platform_driver = {
	.probe = apple_h11p_probe,
	.remove = apple_h11p_remove,
	.shutdown = apple_h11p_shutdown,
	.driver = {
		.name = "apple-h11p",
		.of_match_table = apple_h11p_of_table,
		.pm = pm_sleep_ptr(&apple_h11p_pm_ops),
	},
};
module_platform_driver(apple_h11p_platform_driver);

MODULE_DESCRIPTION("Apple H11P display pipe");
MODULE_LICENSE("GPL");
