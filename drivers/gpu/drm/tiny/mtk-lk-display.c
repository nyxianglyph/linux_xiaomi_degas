// SPDX-License-Identifier: GPL-2.0-only
/*
 * KMS on a MediaTek DSI command mode pipe left running by the bootloader.
 *
 * LK leaves the whole display path programmed: the OVLs fetch its
 * framebuffer by physical address, DSC and DSI are set up and the panel is
 * lit. Until the full mediatek DRM driver works on this SoC, this driver
 * only swaps the OVL layer 0 address on every page flip and sends one frame
 * to the panel's RAM. A flip is written only after the previous frame has
 * left DSI, so a frame is never scanned out while it changes.
 *
 * The pipe is split in two halves; the second OVL fetches the same buffer
 * from a fixed horizontal offset, which is taken from LK's setup.
 */

#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#define DSI_START		0x00
#define DSI_INTSTA		0x0c
#define DSI_TE_RDY		BIT(2)
#define DSI_FRAME_DONE		BIT(4)
#define DSI_BUSY		BIT(31)

#define MUTEX_EN0		0x20

#define OVL_SRC_CON		0x2c
#define OVL_L0_EN		BIT(0)
#define OVL_L0_CON		0x30
#define OVL_CON_ALPHA_EN	BIT(8)
#define OVL_L0_PITCH		0x44
#define OVL_L0_PITCH_MASK	GENMASK(15, 0)
#define OVL_L0_ADDR		0xf40

#define FRAME_TIMEOUT_US	100000
#define TE_TIMEOUT_US		25000

static const char * const mutex_names[] = {
	"mutex-disp0", "mutex-disp1", "mutex-ovl0", "mutex-ovl1",
};
static const char * const ovl_names[] = { "ovl0", "ovl1" };

struct lk_disp {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct drm_display_mode mode;
	void __iomem *dsi;
	void __iomem *mutex[ARRAY_SIZE(mutex_names)];
	void __iomem *ovl[ARRAY_SIZE(ovl_names)];
	u32 ovl1_xoff;		/* bytes at 32 bpp */
	unsigned int timeouts;
	unsigned int frames;
	unsigned int odd_frames;
};

static struct lk_disp *to_lk(struct drm_device *drm)
{
	return container_of(drm, struct lk_disp, drm);
}

static int lk_wait_idle(struct lk_disp *lk)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(lk->dsi + DSI_INTSTA, val, !(val & DSI_BUSY),
				 100, FRAME_TIMEOUT_US);
	if (ret && lk->timeouts++ < 8)
		drm_warn(&lk->drm, "DSI still busy (INTSTA 0x%08x)\n", val);
	return ret;
}

/*
 * DSI waits for the panel's TE before it starts, and BUSY is not raised
 * while it waits: only FRAME_DONE says the OVLs have finished fetching.
 */
static int lk_wait_frame_done(struct lk_disp *lk)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(lk->dsi + DSI_INTSTA, val,
				 (val & DSI_FRAME_DONE) && !(val & DSI_BUSY),
				 100, FRAME_TIMEOUT_US);
	if (ret && lk->timeouts++ < 8)
		drm_warn(&lk->drm, "no frame done (INTSTA 0x%08x)\n", val);

	/* Bring-up: report frames that end with anything but CMD/TE/FRAME done. */
	lk->frames++;
	if (val & ~(DSI_BUSY | 0x16)) {
		lk->odd_frames++;
		dev_info_ratelimited(lk->drm.dev, "frame %u: INTSTA 0x%08x (%u odd)\n",
				     lk->frames, val, lk->odd_frames);
	}
	return ret;
}

static void lk_send_frame(struct lk_disp *lk)
{
	u32 val;
	int i;

	/*
	 * DSI does not hold the frame for the panel's TE: start right after
	 * one, so the transfer (shorter than a panel refresh) stays ahead of
	 * the scan-out of the panel RAM instead of tearing across it.
	 */
	writel(0, lk->dsi + DSI_INTSTA);
	if (readl_poll_timeout_atomic(lk->dsi + DSI_INTSTA, val, val & DSI_TE_RDY,
				      2, TE_TIMEOUT_US) && lk->timeouts++ < 8)
		drm_warn(&lk->drm, "no TE from the panel\n");
	writel(0, lk->dsi + DSI_INTSTA);

	for (i = 0; i < ARRAY_SIZE(lk->mutex); i++)
		writel(1, lk->mutex[i] + MUTEX_EN0);
	writel(0, lk->dsi + DSI_START);
	writel(1, lk->dsi + DSI_START);
}

static void lk_pipe_update(struct drm_simple_display_pipe *pipe,
			   struct drm_plane_state *old_state)
{
	struct lk_disp *lk = to_lk(pipe->crtc.dev);
	struct drm_plane_state *state = pipe->plane.state;
	struct drm_framebuffer *fb = state->fb;
	dma_addr_t addr;
	int i;

	if (!fb || !pipe->crtc.state->active)
		return;

	/* The previous frame must have left DSI before the OVLs change. */
	if (lk_wait_idle(lk))
		return;

	addr = drm_fb_dma_get_gem_addr(fb, state, 0);
	for (i = 0; i < ARRAY_SIZE(lk->ovl); i++) {
		void __iomem *ovl = lk->ovl[i];

		writel((readl(ovl + OVL_L0_PITCH) & ~OVL_L0_PITCH_MASK) |
		       fb->pitches[0], ovl + OVL_L0_PITCH);
		writel(addr + (i ? lk->ovl1_xoff : 0), ovl + OVL_L0_ADDR);
	}

	lk_send_frame(lk);

	/*
	 * No vblank: the flip event goes out at hw_done, right after this
	 * returns, so waiting here paces clients to the panel transfer.
	 */
	lk_wait_frame_done(lk);
}

static enum drm_mode_status lk_pipe_mode_valid(struct drm_simple_display_pipe *pipe,
					       const struct drm_display_mode *mode)
{
	struct lk_disp *lk = to_lk(pipe->crtc.dev);

	if (mode->hdisplay != lk->mode.hdisplay ||
	    mode->vdisplay != lk->mode.vdisplay)
		return MODE_BAD;
	return MODE_OK;
}

static const struct drm_simple_display_pipe_funcs lk_pipe_funcs = {
	.mode_valid = lk_pipe_mode_valid,
	.update = lk_pipe_update,
};

static int lk_connector_get_modes(struct drm_connector *connector)
{
	struct lk_disp *lk = to_lk(connector->dev);

	return drm_connector_helper_get_modes_fixed(connector, &lk->mode);
}

static const struct drm_connector_helper_funcs lk_connector_helper_funcs = {
	.get_modes = lk_connector_get_modes,
};

static const struct drm_connector_funcs lk_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs lk_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const u32 lk_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

DEFINE_DRM_GEM_DMA_FOPS(lk_fops);

/* "mediatek" lets Mesa's kmsro render into our buffers on the GPU. */
static const struct drm_driver lk_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "mediatek",
	.desc = "MediaTek bootloader display",
	.major = 1,
	.minor = 0,
	.fops = &lk_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int lk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct lk_disp *lk;
	struct drm_device *drm;
	u32 width, height, wmm = 0, hmm = 0, a0, a1;
	int i, ret;

	if (of_property_read_u32(np, "width", &width) ||
	    of_property_read_u32(np, "height", &height))
		return dev_err_probe(dev, -EINVAL, "width/height missing\n");
	of_property_read_u32(np, "width-mm", &wmm);
	of_property_read_u32(np, "height-mm", &hmm);

	lk = devm_drm_dev_alloc(dev, &lk_drm_driver, struct lk_disp, drm);
	if (IS_ERR(lk))
		return PTR_ERR(lk);
	drm = &lk->drm;

	lk->dsi = devm_platform_ioremap_resource_byname(pdev, "dsi");
	if (IS_ERR(lk->dsi))
		return PTR_ERR(lk->dsi);
	for (i = 0; i < ARRAY_SIZE(mutex_names); i++) {
		lk->mutex[i] = devm_platform_ioremap_resource_byname(pdev, mutex_names[i]);
		if (IS_ERR(lk->mutex[i]))
			return PTR_ERR(lk->mutex[i]);
	}
	for (i = 0; i < ARRAY_SIZE(ovl_names); i++) {
		lk->ovl[i] = devm_platform_ioremap_resource_byname(pdev, ovl_names[i]);
		if (IS_ERR(lk->ovl[i]))
			return PTR_ERR(lk->ovl[i]);
	}

	a0 = readl(lk->ovl[0] + OVL_L0_ADDR);
	a1 = readl(lk->ovl[1] + OVL_L0_ADDR);
	if (a1 <= a0 || a1 - a0 >= width * 4 || (a1 - a0) % 4)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected LK layer setup 0x%08x/0x%08x\n", a0, a1);
	lk->ovl1_xoff = a1 - a0;

	/* The OVLs fetch physical addresses below 4 GiB. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Layer 0 only, opaque: what LK's splash and our buffers need. */
	for (i = 0; i < ARRAY_SIZE(lk->ovl); i++) {
		writel(OVL_L0_EN, lk->ovl[i] + OVL_SRC_CON);
		writel(readl(lk->ovl[i] + OVL_L0_CON) & ~OVL_CON_ALPHA_EN,
		       lk->ovl[i] + OVL_L0_CON);
	}

	lk->mode = (struct drm_display_mode){
		DRM_SIMPLE_MODE(width, height, wmm, hmm),
	};
	/* The panel refreshes from its own RAM at 60 Hz; report that rate. */
	lk->mode.clock = DIV_ROUND_UP(width * height * 60, 1000);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = width;
	drm->mode_config.max_width = width;
	drm->mode_config.min_height = height;
	drm->mode_config.max_height = height;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &lk_mode_config_funcs;

	ret = drm_connector_init(drm, &lk->connector, &lk_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&lk->connector, &lk_connector_helper_funcs);

	ret = drm_simple_display_pipe_init(drm, &lk->pipe, &lk_pipe_funcs,
					   lk_formats, ARRAY_SIZE(lk_formats),
					   NULL, &lk->connector);
	if (ret)
		return ret;
	drm_plane_enable_fb_damage_clips(&lk->pipe.plane);

	drm_mode_config_reset(drm);
	platform_set_drvdata(pdev, drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);
	drm_info(drm, "%ux%u, second half at +%u bytes\n", width, height,
		 lk->ovl1_xoff);
	return 0;
}

static void lk_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void lk_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static const struct of_device_id lk_of_match[] = {
	{ .compatible = "mediatek,mt6897-lk-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, lk_of_match);

static struct platform_driver lk_platform_driver = {
	.driver = {
		.name = "mtk-lk-display",
		.of_match_table = lk_of_match,
	},
	.probe = lk_probe,
	.remove = lk_remove,
	.shutdown = lk_shutdown,
};
module_platform_driver(lk_platform_driver);

MODULE_DESCRIPTION("KMS on a MediaTek bootloader-initialised DSI command mode pipe");
MODULE_LICENSE("GPL");
