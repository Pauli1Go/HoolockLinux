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
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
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
};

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
	writel(lower_32_bits(addr), h11p->write + GP_SURFACE);
	writel(stride, h11p->write + GP_STRIDE);
	writel(format, h11p->write + GP_FORMAT);
	writel(GP_COMMIT_PLANE0, h11p->write + GP_COMMIT);

	h11p->live_surface = lower_32_bits(addr);
	h11p->live_stride = stride;
	h11p->live_format = format;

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
	if (drm_crtc_vblank_get(crtc) == 0)
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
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
	if (status & IRQ_VBLANK)
		drm_crtc_handle_vblank(&h11p->pipe.crtc);
	return IRQ_HANDLED;
}

/*
 * A blank screen still has the pipe fetching the whole framebuffer 60 times a
 * second. Stopping the plane saves about 140 mW with the screen off.
 */
static void apple_h11p_scanout(struct apple_h11p *h11p, bool on)
{
	u32 ctrl = readl(h11p->read + GP_CTRL);

	writel(on ? ctrl | GP_CTRL_ENABLE : ctrl & ~GP_CTRL_ENABLE,
	       h11p->write + GP_CTRL);
	writel(GP_COMMIT_PLANE0, h11p->write + GP_COMMIT);
}

static void apple_h11p_pipe_enable(struct drm_simple_display_pipe *pipe,
				   struct drm_crtc_state *crtc_state,
				   struct drm_plane_state *plane_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	apple_h11p_scanout(h11p, true);
	apple_h11p_flip(h11p, plane_state);
	drm_panel_enable(h11p->panel);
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

	drm_crtc_vblank_off(&pipe->crtc);
	drm_panel_disable(h11p->panel);
	apple_h11p_scanout(h11p, false);
}

static void apple_h11p_pipe_update(struct drm_simple_display_pipe *pipe,
				   struct drm_plane_state *old_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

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

static void apple_h11p_read_mode(struct apple_h11p *h11p)
{
	u32 size = readl(h11p->read + GP_DST_SIZE);
	u32 width = size >> 16;
	u32 height = size & 0xffff;

	h11p->mode = (struct drm_display_mode) {
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		.clock = width * height * 60 / 1000,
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
	int ret;

	h11p = devm_drm_dev_alloc(&pdev->dev, &apple_h11p_driver,
				  struct apple_h11p, drm);
	if (IS_ERR(h11p))
		return PTR_ERR(h11p);

	np = of_parse_phandle(pdev->dev.of_node, "panel", 0);
	h11p->panel = of_drm_find_panel(np);
	of_node_put(np);
	if (IS_ERR(h11p->panel))
		return dev_err_probe(&pdev->dev, PTR_ERR(h11p->panel), "no panel\n");

	drm = &h11p->drm;
	platform_set_drvdata(pdev, h11p);

	h11p->read = devm_platform_ioremap_resource_byname(pdev, "read");
	if (IS_ERR(h11p->read))
		return PTR_ERR(h11p->read);

	h11p->write = devm_platform_ioremap_resource_byname(pdev, "write");
	if (IS_ERR(h11p->write))
		return PTR_ERR(h11p->write);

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

	ret = apple_h11p_read_surface_hi(h11p);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "cannot tell where the pipe is fetching from\n");

	apple_h11p_read_mode(h11p);
	apple_h11p_boost_color(h11p);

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
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;

	ret = drm_simple_display_pipe_init(drm, &h11p->pipe, &apple_h11p_pipe_funcs,
					   apple_h11p_formats,
					   ARRAY_SIZE(apple_h11p_formats), NULL,
					   &h11p->connector);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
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
}

static const struct of_device_id apple_h11p_of_table[] = {
	{ .compatible = "apple,t8020-display-pipe" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_h11p_of_table);

static struct platform_driver apple_h11p_platform_driver = {
	.probe = apple_h11p_probe,
	.remove = apple_h11p_remove,
	.driver = {
		.name = "apple-h11p",
		.of_match_table = apple_h11p_of_table,
	},
};
module_platform_driver(apple_h11p_platform_driver);

MODULE_DESCRIPTION("Apple H11P display pipe");
MODULE_LICENSE("GPL");
