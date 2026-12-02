// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi 14T (degas) n12a 1220x2712 DSC command-mode AMOLED panels,
 * for the MediaTek mediatek_v2 DRM stack (mtk_panel_ext).
 *
 * Reconstructed from the stock vendor modules panel-n12a-36-02-0b-dsc-cmd.ko
 * (the panel LK reports on this device) and panel-n12a-42-02-0a-dsc-cmd.ko.
 * Only plain power, init, refresh-rate switching and DCS brightness are
 * carried over; the Xiaomi mi_disp features (HBM, local HBM, FOD, doze,
 * GIR, dimming, gamma OTP readback) are not.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

#include "../mediatek/mediatek_v2/mtk_drm_graphics_base.h"
#include "../mediatek/mediatek_v2/mtk_panel_ext.h"

#include "panel-xiaomi-n12a-data.h"

/*
 * LK passes "<stock module name>.build_id=<hex>". Keep the stock parameter
 * names so the bootloader value reaches this driver unchanged when built in.
 */
static char n12a36_build_id[16];
static char n12a42_build_id[16];
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "panel_n12a_36_02_0b_dsc_cmd."
module_param_string(build_id, n12a36_build_id, sizeof(n12a36_build_id), 0400);
MODULE_PARM_DESC(build_id, "n12a 36-02-0b panel build id (hex), passed by LK");
#undef MODULE_PARAM_PREFIX
/* Same trick for the second panel: the name token must differ in C. */
#define MODULE_PARAM_PREFIX "panel_n12a_42_02_0a_dsc_cmd.build_"
module_param_string(id, n12a42_build_id, sizeof(n12a42_build_id), 0400);
MODULE_PARM_DESC(id, "n12a 42-02-0a panel build id (hex), passed by LK");

struct n12a_seq {
	const u8 *cmds;
	size_t len;
};

#define N12A_SEQ(table) { .cmds = (table), .len = sizeof(table) }

struct n12a_ctx;

struct n12a_desc {
	const char *build_id_arg;
	u32 default_build_id;
	void (*init)(struct n12a_ctx *ctx);
	/* Per-mode refresh-rate commands, indexed like n12a_modes[]. */
	const struct n12a_seq *(*fps_cmds)(u32 build_id);
	unsigned long power_off_gap_us;
};

struct n12a_ctx {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct n12a_desc *desc;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *dvdd_gpio;
	struct regulator *vddi;	/* vio18-supply, 1.8 V */
	struct regulator *vci;	/* vibr30-supply, 3.0 V */
	u32 build_id;
	unsigned int mode_idx;
	bool prepared;
	int error;
};

static inline struct n12a_ctx *to_n12a(struct drm_panel *panel)
{
	return container_of(panel, struct n12a_ctx, panel);
}

/* Stock push_table(): commands below 0xB0 go out as DCS, the rest generic. */
static void n12a_write(struct n12a_ctx *ctx, const u8 *data, size_t len)
{
	ssize_t ret;

	if (ctx->error < 0)
		return;

	if (data[0] < 0xB0)
		ret = mipi_dsi_dcs_write_buffer(ctx->dsi, data, len);
	else
		ret = mipi_dsi_generic_write(ctx->dsi, data, len);
	if (ret < 0) {
		dev_err(&ctx->dsi->dev, "error %zd writing seq: %*ph\n",
			ret, (int)len, data);
		ctx->error = ret;
	}
}

static void n12a_push(struct n12a_ctx *ctx, const struct n12a_seq *seq)
{
	size_t i = 0;

	while (i < seq->len) {
		u8 len = seq->cmds[i++];

		if (!len) {
			msleep(seq->cmds[i++]);
			continue;
		}
		n12a_write(ctx, &seq->cmds[i], len);
		i += len;
	}
}

static void n12a36_init(struct n12a_ctx *ctx)
{
	static const struct n12a_seq init = N12A_SEQ(n12a36_init_cmds);
	static const struct n12a_seq init_p10 = N12A_SEQ(n12a36_init_p10_cmds);

	n12a_push(ctx, ctx->build_id == 0x1110 || ctx->build_id == 0x10 ?
		  &init : &init_p10);
}

static const struct n12a_seq *n12a36_fps_cmds(u32 build_id)
{
	static const struct n12a_seq p2[N12A_NUM_MODES] = {
		N12A_SEQ(n12a36_fps60_p2), N12A_SEQ(n12a36_fps90_p2),
		N12A_SEQ(n12a36_fps120_p2), N12A_SEQ(n12a36_fps144_p2),
	};
	static const struct n12a_seq legacy[N12A_NUM_MODES] = {
		N12A_SEQ(n12a36_fps60), N12A_SEQ(n12a36_fps90),
		N12A_SEQ(n12a36_fps120), N12A_SEQ(n12a36_fps144),
	};

	return (build_id >> 4) >= 0x871 ? p2 : legacy;
}

static void n12a42_init(struct n12a_ctx *ctx)
{
	static const struct n12a_seq ffd_setting = N12A_SEQ(n12a42_ffd_setting);
	static const struct n12a_seq ffd_on = N12A_SEQ(n12a42_ffd_on);
	static const struct n12a_seq init = N12A_SEQ(n12a42_init_cmds);

	switch (ctx->build_id) {
	case 0x8040:
	case 0x8140:
	case 0x9040:
		n12a_push(ctx, &ffd_setting);
		n12a_push(ctx, &ffd_on);
		break;
	case 0xc040:
		n12a_push(ctx, &ffd_on);
		break;
	default:
		break;
	}
	n12a_push(ctx, &init);
}

static const struct n12a_seq *n12a42_fps_cmds(u32 build_id)
{
	static const struct n12a_seq cmds[N12A_NUM_MODES] = {
		N12A_SEQ(n12a42_fps60), N12A_SEQ(n12a42_fps90),
		N12A_SEQ(n12a42_fps120), N12A_SEQ(n12a42_fps144),
	};

	return cmds;
}

static int n12a_power_on(struct n12a_ctx *ctx)
{
	int ret;

	ret = regulator_enable(ctx->vddi);
	if (ret)
		return ret;
	fsleep(1000);
	gpiod_set_value(ctx->dvdd_gpio, 1);
	fsleep(1000);
	ret = regulator_enable(ctx->vci);
	if (ret) {
		gpiod_set_value(ctx->dvdd_gpio, 0);
		regulator_disable(ctx->vddi);
		return ret;
	}
	fsleep(12000);
	return 0;
}

static void n12a_power_off(struct n12a_ctx *ctx)
{
	unsigned long gap = ctx->desc->power_off_gap_us;

	gpiod_set_value(ctx->reset_gpio, 0);
	fsleep(gap);
	regulator_disable(ctx->vci);
	fsleep(gap);
	gpiod_set_value(ctx->dvdd_gpio, 0);
	fsleep(gap);
	regulator_disable(ctx->vddi);
	fsleep(gap);
}

static int n12a_unprepare(struct drm_panel *panel)
{
	static const u8 display_off[] = { MIPI_DCS_SET_DISPLAY_OFF };
	static const u8 enter_sleep[] = { MIPI_DCS_ENTER_SLEEP_MODE };
	struct n12a_ctx *ctx = to_n12a(panel);

	if (!ctx->prepared)
		return 0;

	n12a_write(ctx, display_off, sizeof(display_off));
	msleep(20);
	n12a_write(ctx, enter_sleep, sizeof(enter_sleep));
	msleep(125);
	ctx->error = 0;
	ctx->prepared = false;
	n12a_power_off(ctx);
	return 0;
}

static int n12a_prepare(struct drm_panel *panel)
{
	struct n12a_ctx *ctx = to_n12a(panel);
	int ret;

	if (ctx->prepared)
		return 0;

	ret = n12a_power_on(ctx);
	if (ret)
		return ret;

	gpiod_set_value(ctx->reset_gpio, 0);
	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(10000, 10020);
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(1000, 1020);
	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(11000, 11020);

	ctx->desc->init(ctx);
	n12a_push(ctx, &ctx->desc->fps_cmds(ctx->build_id)[ctx->mode_idx]);
	ctx->prepared = true;

	ret = ctx->error;
	if (ret < 0)
		n12a_unprepare(panel);
	return ret;
}

static int n12a_get_modes(struct drm_panel *panel,
			  struct drm_connector *connector)
{
	unsigned int i;

	for (i = 0; i < N12A_NUM_MODES; i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &n12a_modes[i]);
		if (!mode)
			return -ENOMEM;
		drm_mode_set_name(mode);
		mode->type = DRM_MODE_TYPE_DRIVER;
		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, mode);
	}

	/* Stock lcm_get_modes() reports 71 x 153 mm. */
	connector->display_info.width_mm = 71;
	connector->display_info.height_mm = 153;
	return N12A_NUM_MODES;
}

static const struct drm_panel_funcs n12a_drm_funcs = {
	.prepare = n12a_prepare,
	.unprepare = n12a_unprepare,
	.get_modes = n12a_get_modes,
};

/* Map a connector mode index to the matching n12a_modes[] index. */
static int n12a_mode_idx(struct drm_connector *connector, unsigned int mode)
{
	struct drm_display_mode *m;
	unsigned int i = 0, fps;

	list_for_each_entry(m, &connector->modes, head) {
		if (i++ != mode)
			continue;
		fps = drm_mode_vrefresh(m);
		for (i = 0; i < N12A_NUM_MODES; i++)
			if (drm_mode_vrefresh(&n12a_modes[i]) == fps)
				return i;
		break;
	}
	return -EINVAL;
}

static int n12a_set_backlight_cmdq(void *dsi, dcs_write_gce cb, void *handle,
				   unsigned int level)
{
	u8 bl[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level >> 8, level & 0xff };

	cb(dsi, handle, bl, sizeof(bl));
	return 0;
}

static int n12a_ext_reset(struct drm_panel *panel, int on)
{
	gpiod_set_value(to_n12a(panel)->reset_gpio, on);
	return 0;
}

static int n12a_ext_param_set(struct drm_panel *panel,
			      struct drm_connector *connector,
			      unsigned int mode)
{
	/* Every mode shares n12a_params; only validate the request. */
	return n12a_mode_idx(connector, mode) < 0 ? -EINVAL : 0;
}

static int n12a_ext_param_get(struct drm_panel *panel,
			      struct drm_connector *connector,
			      struct mtk_panel_params **ext_para,
			      unsigned int mode)
{
	if (n12a_mode_idx(connector, mode) < 0)
		return -EINVAL;
	*ext_para = &n12a_params;
	return 0;
}

static int n12a_mode_switch(struct drm_panel *panel,
			    struct drm_connector *connector,
			    unsigned int cur_mode, unsigned int dst_mode,
			    enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	struct n12a_ctx *ctx = to_n12a(panel);
	int cur = n12a_mode_idx(connector, cur_mode);
	int dst = n12a_mode_idx(connector, dst_mode);

	if (cur_mode == dst_mode || (cur >= 0 && cur == dst))
		return 0;
	if (dst < 0)
		return 1;
	if (stage == BEFORE_DSI_POWERDOWN) {
		n12a_push(ctx, &ctx->desc->fps_cmds(ctx->build_id)[dst]);
		ctx->mode_idx = dst;
	}
	return 0;
}

static struct mtk_panel_funcs n12a_ext_funcs = {
	.set_backlight_cmdq = n12a_set_backlight_cmdq,
	.reset = n12a_ext_reset,
	.ext_param_set = n12a_ext_param_set,
	.ext_param_get = n12a_ext_param_get,
	.mode_switch = n12a_mode_switch,
};

/* Both panel nodes share the DSI host; probe only the one the graph links. */
static bool n12a_is_connected(struct device *dev)
{
	struct device_node *host, *ep, *remote = NULL;

	host = of_get_parent(dev->of_node);
	ep = of_graph_get_next_endpoint(host, NULL);
	of_node_put(host);
	if (ep) {
		remote = of_graph_get_remote_port_parent(ep);
		of_node_put(ep);
	}
	of_node_put(remote);
	return remote == dev->of_node;
}

static int n12a_get_supply(struct device *dev, const char *name, int uv,
			   struct regulator **out)
{
	struct regulator *reg = devm_regulator_get(dev, name);
	int ret;

	if (IS_ERR(reg))
		return dev_err_probe(dev, PTR_ERR(reg), "get %s supply\n", name);
	ret = regulator_set_voltage(reg, uv, uv);
	if (ret)
		dev_warn(dev, "set %s to %d uV: %d\n", name, uv, ret);
	*out = reg;
	return 0;
}

static int n12a_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct n12a_ctx *ctx;
	int ret;

	if (!n12a_is_connected(dev))
		return -ENODEV;

	ctx = devm_drm_panel_alloc(dev, struct n12a_ctx, panel,
				   &n12a_drm_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dsi = dsi;
	ctx->desc = of_device_get_match_data(dev);
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->build_id = ctx->desc->default_build_id;
	if (ctx->desc->build_id_arg[0] &&
	    kstrtou32(ctx->desc->build_id_arg, 16, &ctx->build_id)) {
		dev_warn(dev, "ignoring bad build_id '%s'\n",
			 ctx->desc->build_id_arg);
		ctx->build_id = ctx->desc->default_build_id;
	}

	/* LK leaves the panel lit: claim the outputs in their on state. */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio), "get reset\n");
	ctx->dvdd_gpio = devm_gpiod_get(dev, "dvdd", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->dvdd_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->dvdd_gpio), "get dvdd\n");

	ret = n12a_get_supply(dev, "vibr30", 3000000, &ctx->vci);
	if (ret)
		return ret;
	ret = n12a_get_supply(dev, "vio18", 1800000, &ctx->vddi);
	if (ret)
		return ret;
	ret = regulator_enable(ctx->vci);
	if (ret)
		return ret;
	ret = regulator_enable(ctx->vddi);
	if (ret) {
		regulator_disable(ctx->vci);
		return ret;
	}
	ctx->prepared = true;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret < 0)
		goto err_remove;
	ret = mtk_panel_ext_create(dev, &n12a_params, &n12a_ext_funcs,
				   &ctx->panel);
	if (ret < 0)
		goto err_detach;
	return 0;

err_detach:
	mipi_dsi_detach(dsi);
err_remove:
	drm_panel_remove(&ctx->panel);
	regulator_disable(ctx->vddi);
	regulator_disable(ctx->vci);
	return ret;
}

static void n12a_remove(struct mipi_dsi_device *dsi)
{
	struct n12a_ctx *ctx = mipi_dsi_get_drvdata(dsi);
	struct mtk_panel_ctx *ext_ctx = find_panel_ctx(&ctx->panel);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
	mtk_panel_detach(ext_ctx);
	mtk_panel_remove(ext_ctx);
	if (ctx->prepared) {
		regulator_disable(ctx->vddi);
		regulator_disable(ctx->vci);
	}
}

static const struct n12a_desc n12a36_desc = {
	.build_id_arg = n12a36_build_id,
	.default_build_id = 0xc810,
	.init = n12a36_init,
	.fps_cmds = n12a36_fps_cmds,
	.power_off_gap_us = 2000,
};

static const struct n12a_desc n12a42_desc = {
	.build_id_arg = n12a42_build_id,
	.default_build_id = 0xc040,
	.init = n12a42_init,
	.fps_cmds = n12a42_fps_cmds,
	.power_off_gap_us = 1000,
};

static const struct of_device_id n12a_of_match[] = {
	{ .compatible = "n12a_36_02_0b_dsc_cmd,lcm", .data = &n12a36_desc },
	{ .compatible = "n12a_42_02_0a_dsc_cmd,lcm", .data = &n12a42_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, n12a_of_match);

static struct mipi_dsi_driver n12a_driver = {
	.probe = n12a_probe,
	.remove = n12a_remove,
	.driver = {
		.name = "panel-xiaomi-n12a",
		.of_match_table = n12a_of_match,
	},
};
module_mipi_dsi_driver(n12a_driver);

MODULE_DESCRIPTION("Xiaomi 14T n12a 36-02-0b / 42-02-0a DSC command-mode panel driver");
MODULE_LICENSE("GPL");
