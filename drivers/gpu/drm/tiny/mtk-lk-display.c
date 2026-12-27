// SPDX-License-Identifier: GPL-2.0-only
/*
 * KMS on a MediaTek DSI command mode pipe left running by the bootloader.
 *
 * LK leaves the whole display path programmed: the OVLs fetch its
 * framebuffer by physical address, DSC and DSI are set up and the panel is
 * lit. Until the full mediatek DRM driver works on this SoC, this driver
 * only swaps the OVL layer 0 address on every page flip and sends one frame
 * to the panel's RAM. A flip is written only after the previous frame has
 * left DSI, so a frame is never scanned out while it changes. The flip is
 * complete as soon as its own transfer has started, which leaves userspace
 * the rest of the refresh period for the next frame.
 *
 * The pipe is split in two halves; the second OVL fetches the same buffer
 * from a fixed horizontal offset, which is taken from LK's setup.
 *
 * Disabling the pipe puts the panel to sleep with DCS commands sent through
 * the DSI command queue, which LK leaves holding the frame write command;
 * brightness is DCS 0x51 behind a backlight device.
 */

#include <linux/backlight.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-dvfsrc-mt6897.h>
#include <linux/unaligned.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <video/mipi_display.h>

#define DSI_START		0x00
#define DSI_INTEN		0x08
#define DSI_INTSTA		0x0c
#define DSI_CMD_DONE		BIT(1)
#define DSI_TE_RDY		BIT(2)
#define DSI_FRAME_DONE		BIT(4)
#define DSI_BUSY		BIT(31)

#define DSI_CMDQ_SIZE		0x60
#define DSI_CMDQ_SIZE_SEL	BIT(15)
#define DSI_CMDQ0		0xd00
#define DSI_CMDQ_WORDS		5
#define DCS_MAX_LEN		16
#define CMDQ_SHORT		0x00
#define CMDQ_LONG		0x02
#define CMDQ_HSTX		BIT(3)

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
#define CMD_TIMEOUT_US		20000

#define BRIGHTNESS_MAX		2047
#define BRIGHTNESS_DEFAULT	1024

/*
 * Refresh rates of the n12a 36-02-0b panel, production version P2, from the
 * stock panel driver. It also does 144 Hz, but with the DSI clock of LK a
 * frame takes 7.4 ms, longer than such a period, and every other one is lost.
 */
static const struct lk_rate {
	unsigned int hz;
	u8 select;
} lk_rates[] = {
	{ 120, 0x01 },	/* preferred */
	{ 90, 0x02 },
	{ 60, 0x30 },
};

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
	struct mutex dsi_lock;	/* frames and DCS commands */
	struct backlight_device *bl;
	int irq;
	bool armed;		/* trigger on the next TE */
	bool in_flight;		/* a transfer was started and not waited for */
	struct completion frame_started;
	struct completion frame_done;
	ktime_t te;
	u32 period_us;		/* between the last two transfers */
	u32 transfer_us;
	bool panel_on;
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

static void lk_trigger(struct lk_disp *lk)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(lk->mutex); i++)
		writel(1, lk->mutex[i] + MUTEX_EN0);
	writel(0, lk->dsi + DSI_START);
	writel(1, lk->dsi + DSI_START);
}

/*
 * With the DSI interrupt, the frame is started from the TE interrupt itself,
 * so nothing can delay it past the panel's blanking; the next flip waits
 * for its FRAME_DONE. INTSTA bits are cleared by writing them as zero.
 */
static irqreturn_t lk_irq(int irq, void *data)
{
	struct lk_disp *lk = data;
	u32 sta = readl(lk->dsi + DSI_INTSTA);
	ktime_t now = ktime_get();

	if (READ_ONCE(lk->armed) && (sta & DSI_TE_RDY)) {
		writel(sta & ~(DSI_TE_RDY | DSI_FRAME_DONE), lk->dsi + DSI_INTSTA);
		WRITE_ONCE(lk->armed, false);
		writel(DSI_FRAME_DONE, lk->dsi + DSI_INTEN);
		lk_trigger(lk);
		lk->period_us = ktime_us_delta(now, lk->te);
		lk->te = now;
		complete(&lk->frame_started);
		return IRQ_HANDLED;
	}

	if (!READ_ONCE(lk->armed) && (sta & DSI_FRAME_DONE)) {
		writel(0, lk->dsi + DSI_INTEN);
		writel(sta & ~DSI_FRAME_DONE, lk->dsi + DSI_INTSTA);
		lk->transfer_us = ktime_us_delta(now, lk->te);
		complete(&lk->frame_done);
		return IRQ_HANDLED;
	}

	/* Not ours to act on: mask everything so a level IRQ cannot storm. */
	writel(0, lk->dsi + DSI_INTEN);
	return sta ? IRQ_HANDLED : IRQ_NONE;
}

/* Returns once the transfer has started. */
static void lk_send_frame_irq(struct lk_disp *lk)
{
	reinit_completion(&lk->frame_started);
	reinit_completion(&lk->frame_done);
	writel(0, lk->dsi + DSI_INTSTA);
	WRITE_ONCE(lk->armed, true);
	writel(DSI_TE_RDY, lk->dsi + DSI_INTEN);

	lk->in_flight = wait_for_completion_timeout(&lk->frame_started,
						    usecs_to_jiffies(TE_TIMEOUT_US));
	if (!lk->in_flight) {
		writel(0, lk->dsi + DSI_INTEN);
		WRITE_ONCE(lk->armed, false);
		if (lk->timeouts++ < 8)
			drm_warn(&lk->drm, "no TE from the panel\n");
	}
	lk->frames++;
}

/* The OVLs and the command queue are free after this. */
static int lk_finish_frame(struct lk_disp *lk)
{
	if (lk->in_flight) {
		lk->in_flight = false;
		if (!wait_for_completion_timeout(&lk->frame_done,
						 usecs_to_jiffies(FRAME_TIMEOUT_US))) {
			writel(0, lk->dsi + DSI_INTEN);
			if (lk->timeouts++ < 8)
				drm_warn(&lk->drm, "frame not done (INTSTA 0x%08x)\n",
					 readl(lk->dsi + DSI_INTSTA));
		}
	}
	return lk_wait_idle(lk);
}

static void lk_send_frame(struct lk_disp *lk)
{
	u32 val;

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
	lk_trigger(lk);
}

/*
 * Send one DCS write in place of the frame command, then put LK's frame
 * command back.
 */
static int lk_dcs_write(struct lk_disp *lk, const u8 *buf, size_t len)
{
	u32 saved[DSI_CMDQ_WORDS], size, val;
	int i, ret;

	if (WARN_ON(!len || len > DCS_MAX_LEN))
		return -EINVAL;

	lockdep_assert_held(&lk->dsi_lock);
	ret = lk_finish_frame(lk);
	if (ret)
		return ret;

	for (i = 0; i < DSI_CMDQ_WORDS; i++)
		saved[i] = readl(lk->dsi + DSI_CMDQ0 + 4 * i);
	size = readl(lk->dsi + DSI_CMDQ_SIZE);

	if (len > 2) {
		writel(len << 16 | MIPI_DSI_DCS_LONG_WRITE << 8 | CMDQ_LONG | CMDQ_HSTX,
		       lk->dsi + DSI_CMDQ0);
		for (i = 0; i < DIV_ROUND_UP(len, 4); i++) {
			u8 word[4] = {};

			memcpy(word, buf + 4 * i, min_t(size_t, 4, len - 4 * i));
			writel(get_unaligned_le32(word), lk->dsi + DSI_CMDQ0 + 4 + 4 * i);
		}
		writel(DSI_CMDQ_SIZE_SEL | (1 + i), lk->dsi + DSI_CMDQ_SIZE);
	} else {
		u8 type = len == 1 ? MIPI_DSI_DCS_SHORT_WRITE :
				     MIPI_DSI_DCS_SHORT_WRITE_PARAM;

		writel((len == 2 ? buf[1] << 24 : 0) | buf[0] << 16 | type << 8 |
		       CMDQ_SHORT | CMDQ_HSTX, lk->dsi + DSI_CMDQ0);
		writel(DSI_CMDQ_SIZE_SEL | 1, lk->dsi + DSI_CMDQ_SIZE);
	}

	writel(0, lk->dsi + DSI_INTSTA);
	writel(0, lk->dsi + DSI_START);
	writel(1, lk->dsi + DSI_START);
	ret = readl_poll_timeout(lk->dsi + DSI_INTSTA, val,
				 (val & DSI_CMD_DONE) && !(val & DSI_BUSY),
				 20, CMD_TIMEOUT_US);

	for (i = 0; i < DSI_CMDQ_WORDS; i++)
		writel(saved[i], lk->dsi + DSI_CMDQ0 + 4 * i);
	writel(size, lk->dsi + DSI_CMDQ_SIZE);
	writel(0, lk->dsi + DSI_INTSTA);

	if (ret)
		drm_warn(&lk->drm, "DCS 0x%02x not sent (INTSTA 0x%08x)\n", buf[0], val);
	return ret;
}

static int lk_dcs(struct lk_disp *lk, u8 cmd)
{
	return lk_dcs_write(lk, &cmd, 1);
}

static int lk_set_brightness(struct lk_disp *lk, unsigned int level)
{
	u8 buf[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level >> 8, level & 0xff };

	return lk_dcs_write(lk, buf, sizeof(buf));
}

static void lk_set_rate(struct lk_disp *lk, unsigned int hz)
{
	static const u8 page8[] = { 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08 };
	static const u8 timing14[] = { 0xb7, 0x03, 0xc2, 0x03, 0xc2, 0x08, 0x00,
				       0x08, 0x00, 0x08, 0x00, 0x08, 0x00 };
	static const u8 timing20[] = { 0xb7, 0x08, 0x00, 0x08, 0x00, 0x08, 0x00,
				       0x08, 0x00, 0x0c, 0x14, 0x0c, 0x14, 0x00, 0x00 };
	const struct lk_rate *rate = lk_rates;
	int i;

	for (i = 0; i < ARRAY_SIZE(lk_rates); i++)
		if (lk_rates[i].hz == hz)
			rate = &lk_rates[i];

	lk_dcs_write(lk, (const u8[]){ 0x2f, rate->select }, 2);
	lk_dcs_write(lk, page8, sizeof(page8));
	lk_dcs_write(lk, (const u8[]){ 0x6f, 0x14 }, 2);
	lk_dcs_write(lk, timing14, sizeof(timing14));
	lk_dcs_write(lk, (const u8[]){ 0x6f, 0x20 }, 2);
	lk_dcs_write(lk, timing20, sizeof(timing20));
}

static int lk_bl_update_status(struct backlight_device *bl)
{
	struct lk_disp *lk = bl_get_data(bl);
	int ret = 0;

	mutex_lock(&lk->dsi_lock);
	if (lk->panel_on)
		ret = lk_set_brightness(lk, backlight_get_brightness(bl));
	mutex_unlock(&lk->dsi_lock);
	return ret;
}

static const struct backlight_ops lk_bl_ops = {
	.update_status = lk_bl_update_status,
};

static void lk_pipe_enable(struct drm_simple_display_pipe *pipe,
			   struct drm_crtc_state *crtc_state,
			   struct drm_plane_state *plane_state)
{
	struct lk_disp *lk = to_lk(pipe->crtc.dev);

	mutex_lock(&lk->dsi_lock);
	if (!lk->panel_on) {
		/* DRAM up first: the next frame must not underflow. */
		mtk_dvfsrc_mt6897_display_active(true);
		lk_dcs(lk, MIPI_DCS_EXIT_SLEEP_MODE);
		msleep(120);
		lk_dcs(lk, MIPI_DCS_SET_DISPLAY_ON);
		lk_set_brightness(lk, backlight_get_brightness(lk->bl));
		lk->panel_on = true;
	}
	lk_set_rate(lk, drm_mode_vrefresh(&crtc_state->mode));
	mutex_unlock(&lk->dsi_lock);
	/* The panel RAM was lost in sleep; update() sends the first frame. */
}

static void lk_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct lk_disp *lk = to_lk(pipe->crtc.dev);

	mutex_lock(&lk->dsi_lock);
	if (lk->panel_on) {
		lk_dcs(lk, MIPI_DCS_SET_DISPLAY_OFF);
		msleep(20);
		lk_dcs(lk, MIPI_DCS_ENTER_SLEEP_MODE);
		msleep(120);
		lk->panel_on = false;
		mtk_dvfsrc_mt6897_display_active(false);
	}
	mutex_unlock(&lk->dsi_lock);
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

	mutex_lock(&lk->dsi_lock);
	/* The previous frame must have left DSI before the OVLs change. */
	if (!lk->panel_on || lk_finish_frame(lk))
		goto out;

	addr = drm_fb_dma_get_gem_addr(fb, state, 0);
	for (i = 0; i < ARRAY_SIZE(lk->ovl); i++) {
		void __iomem *ovl = lk->ovl[i];

		writel((readl(ovl + OVL_L0_PITCH) & ~OVL_L0_PITCH_MASK) |
		       fb->pitches[0], ovl + OVL_L0_PITCH);
		writel(addr + (i ? lk->ovl1_xoff : 0), ovl + OVL_L0_ADDR);
	}

	if (lk->irq > 0) {
		lk_send_frame_irq(lk);
		goto out;
	}

	lk_send_frame(lk);

	/*
	 * No vblank: the flip event goes out at hw_done, right after this
	 * returns, so waiting here paces clients to the panel transfer.
	 */
	lk_wait_frame_done(lk);
out:
	mutex_unlock(&lk->dsi_lock);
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
	.enable = lk_pipe_enable,
	.disable = lk_pipe_disable,
	.update = lk_pipe_update,
};

static int lk_connector_get_modes(struct drm_connector *connector)
{
	struct lk_disp *lk = to_lk(connector->dev);
	int i;

	for (i = 0; i < ARRAY_SIZE(lk_rates); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &lk->mode);
		if (!mode)
			break;
		mode->clock = DIV_ROUND_UP(mode->hdisplay * mode->vdisplay * lk_rates[i].hz, 1000);
		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = lk->mode.width_mm;
	connector->display_info.height_mm = lk->mode.height_mm;
	return i;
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
	/*
	 * No gem_prime_import_sg_table: only our own buffers can be imported.
	 * A 32 bit device without IOMMU cannot map the GPU's pages, and each
	 * try logged "swiotlb buffer is full" (2026-12-27).
	 */
	.dumb_create = drm_gem_dma_dumb_create,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int lk_frames_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct lk_disp *lk = to_lk(entry->dev);

	seq_printf(m, "frames %u timeouts %u period %u us transfer %u us\n",
		   lk->frames, lk->timeouts, lk->period_us, lk->transfer_us);
	return 0;
}

static int lk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct lk_disp *lk;
	struct drm_device *drm;
	u32 width, height, wmm = 0, hmm = 0, a0, a1;
	struct clk_bulk_data *clks;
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

	/*
	 * LK leaves the pipe clocked but nobody owns its top level clocks, so
	 * any consumer that walks the tree may gate them: starting the modem
	 * turned mminfra_sel off and with it every register of the pipe. Hold
	 * whatever the board lists for as long as the pipe is in use.
	 */
	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");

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
	lk->panel_on = true;		/* LK leaves the panel lit */
	init_completion(&lk->frame_started);
	init_completion(&lk->frame_done);
	writel(0, lk->dsi + DSI_INTEN);
	lk->irq = platform_get_irq_optional(pdev, 0);
	if (lk->irq > 0) {
		ret = devm_request_irq(dev, lk->irq, lk_irq, 0, "mtk-lk-display", lk);
		if (ret)
			return ret;
	}
	ret = drmm_mutex_init(&lk->drm, &lk->dsi_lock);
	if (ret)
		return ret;

	{
		struct backlight_properties props = {
			.type = BACKLIGHT_RAW,
			.max_brightness = BRIGHTNESS_MAX,
			.brightness = BRIGHTNESS_DEFAULT,
		};

		lk->bl = devm_backlight_device_register(dev, "panel-dcs", dev, lk,
							&lk_bl_ops, &props);
		if (IS_ERR(lk->bl))
			return PTR_ERR(lk->bl);
	}
	mutex_lock(&lk->dsi_lock);
	lk_set_brightness(lk, BRIGHTNESS_DEFAULT);
	mutex_unlock(&lk->dsi_lock);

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
	drm_debugfs_add_file(drm, "frames", lk_frames_show, NULL);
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

/* System sleep: turn the pipe off so the panel sleeps and DRAM drops. */
static int lk_pm_suspend(struct device *dev)
{
	return drm_mode_config_helper_suspend(dev_get_drvdata(dev));
}

static int lk_pm_resume(struct device *dev)
{
	return drm_mode_config_helper_resume(dev_get_drvdata(dev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(lk_pm_ops, lk_pm_suspend, lk_pm_resume);

static const struct of_device_id lk_of_match[] = {
	{ .compatible = "mediatek,mt6897-lk-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, lk_of_match);

static struct platform_driver lk_platform_driver = {
	.driver = {
		.name = "mtk-lk-display",
		.of_match_table = lk_of_match,
		.pm = pm_sleep_ptr(&lk_pm_ops),
	},
	.probe = lk_probe,
	.remove = lk_remove,
	.shutdown = lk_shutdown,
};
module_platform_driver(lk_platform_driver);

MODULE_DESCRIPTION("KMS on a MediaTek bootloader-initialised DSI command mode pipe");
MODULE_LICENSE("GPL");
