// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech FT3683 SPI touchscreen driver
 *
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd., all rights reserved.
 *
 * Derived from the FocalTech V3.x vendor drivers (FT3680/FT3658U); FT3683
 * specifics were taken from the Xiaomi 14T (degas) stock module.
 *
 * Input events:
 *   ABS_MT_*		contacts (MT_TOOL_PALM while palm_enable reports a palm)
 *   KEY_SLEEP		palm cover detected (palm_enable)
 *   0x152 (KEY_FOD)	finger in the fingerprint area (fod_enable)
 *   KEY_WAKEUP		double tap while suspended (double_tap_enable)
 *   KEY_GOTO		single tap while suspended (single_tap_enable)
 *   KEY_<letter/arrow>	drawn gestures while suspended (any tap enabled)
 *
 * sysfs attributes on the SPI device:
 *   chip_id (ro), irq_enable (rw), reset (wo, "1")
 *   fw_version (ro), update_fw (wo, "1" if newer/different, "2" force)
 *   double_tap_enable, single_tap_enable, fod_enable, palm_enable,
 *   glove_mode, cover_mode, charger_mode, esd_check (rw, bool)
 *   game_mode, active_mode, up_threshold, tolerance, aim_sensitivity,
 *   tap_stability, expert_mode, edge_filter, panel_orientation,
 *   report_rate (rw; read gives "value min max default", the range comes
 *   from the focaltech,<name>-array DT properties)
 *   selftest (ro, runs the INI-driven production test)
 *
 * When the node is a DRM panel follower ("panel" phandle), the controller
 * sleeps and wakes with the panel instead of with system suspend.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>

#include "ft3683.h"

#define FT3683_DEFAULT_FW		"focaltech_ts_fw_degas.bin"

/* bytes 0-3: 0x00, TD_STATUS, two 0xff; contacts follow */
#define FT3683_POINT_OFF		4
#define FT3683_POINT_LEN		6
#define FT3683_TOUCH_LEN		(FT3683_POINT_OFF + FT3683_MAX_POINTS * FT3683_POINT_LEN)

/* TD_STATUS (touch buffer byte 1): event type in bits 7:4 */
#define FT3683_EVENT_POINTS		0x0	/* slots listed until an id >= max */
#define FT3683_EVENT_NUM		0x2	/* bits 3:0 hold the entry count */

#define FT3683_POINT_FLAG_UP		1
#define FT3683_HIRES_FACTOR		10

static const unsigned int ft3683_keys[] = {
	KEY_WAKEUP, KEY_GOTO, KEY_SLEEP, FT3683_KEY_FOD,
	KEY_LEFT, KEY_RIGHT, KEY_UP, KEY_DOWN, KEY_O, KEY_W, KEY_M, KEY_E,
	KEY_C, KEY_Z, KEY_L, KEY_S, KEY_V,
};

struct ft3683_point {
	unsigned int id;
	unsigned int x;
	unsigned int y;
	unsigned int pressure;
	unsigned int area;
	bool down;
};

void ft3683_hw_reset(struct ft3683 *ts, unsigned int settle_ms)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(settle_ms);
}

/* Poll the chip id until the application answers (stock: up to 1 s). */
int ft3683_wait_ready(struct ft3683 *ts)
{
	u8 id_h = 0, id_l = 0;
	int i;

	for (i = 0; i < 100; i++) {
		if (!ft3683_read_reg(ts, FT3683_REG_CHIP_ID, &id_h) &&
		    !ft3683_read_reg(ts, FT3683_REG_CHIP_ID2, &id_l) &&
		    id_h == FT3683_CHIP_ID_H && id_l == FT3683_CHIP_ID_L)
			return 0;
		usleep_range(10000, 11000);
	}

	dev_err(&ts->spi->dev, "no FT3683 application (id %02x%02x)\n", id_h, id_l);
	return -ENODEV;
}

void ft3683_release_contacts(struct ft3683 *ts)
{
	input_mt_sync_frame(ts->input);
	if (ts->fod_down)
		input_report_key(ts->input, FT3683_KEY_FOD, 0);
	ts->fod_down = false;
	ts->palm_down = false;
	input_sync(ts->input);
}

static void ft3683_decode_point(struct ft3683 *ts, const u8 *p,
				struct ft3683_point *pt)
{
	pt->id = p[2] >> 4;
	pt->down = (p[0] >> 6) != FT3683_POINT_FLAG_UP;

	if (ts->super_res == FT3683_HIRES_FACTOR) {
		pt->x = (p[0] & 0x0f) << 11 | p[1] << 3 |
			((p[4] >> 6) & 0x3) << 1 | ((p[0] >> 5) & 0x1);
		pt->y = (p[2] & 0x0f) << 11 | p[3] << 3 |
			((p[4] >> 4) & 0x3) << 1 | ((p[2] >> 4) & 0x1);
		pt->pressure = p[4] & 0x0f;
		pt->area = p[5] & 0x7f;
	} else {
		pt->x = (p[0] & 0x0f) << 8 | p[1];
		pt->y = (p[2] & 0x0f) << 8 | p[3];
		pt->pressure = p[4];
		pt->area = p[5];
	}

	/* Stock substitutes these defaults for contacts without data. */
	if (!pt->pressure)
		pt->pressure = 0x3f;
	if (!pt->area)
		pt->area = 0x09;
}

static bool ft3683_palm_active(struct ft3683 *ts)
{
	u8 val;

	return READ_ONCE(ts->modes.palm) &&
	       !ft3683_read_reg(ts, FT3683_REG_PALM_STATUS, &val) && val == 1;
}

static void ft3683_report_touches(struct ft3683 *ts)
{
	struct input_dev *input = ts->input;
	u8 buf[FT3683_TOUCH_LEN];
	struct ft3683_point pt;
	unsigned int count, i;
	bool palm, fod = false;
	int error;

	error = ft3683_read(ts, FT3683_REG_TOUCH, buf, sizeof(buf));
	if (error) {
		dev_err_ratelimited(&ts->spi->dev, "touch read failed: %d\n", error);
		return;
	}

	dev_dbg(&ts->spi->dev, "touch data %*ph\n", 16, buf);

	/* All 0xff: firmware is (re)initialising, no touch data. */
	if (buf[1] == 0xff && buf[2] == 0xff && buf[3] == 0xff && buf[4] == 0xff)
		return;

	switch (buf[1] >> 4) {
	case FT3683_EVENT_POINTS:
		count = FT3683_MAX_POINTS;
		break;
	case FT3683_EVENT_NUM:
		count = min(buf[1] & 0x0f, FT3683_MAX_POINTS);
		break;
	default:
		return;
	}

	palm = ft3683_palm_active(ts);

	for (i = 0; i < count; i++) {
		ft3683_decode_point(ts, &buf[FT3683_POINT_OFF + i * FT3683_POINT_LEN], &pt);
		if (pt.id >= FT3683_MAX_POINTS)
			break;

		input_mt_slot(input, pt.id);
		if (!input_mt_report_slot_state(input, palm ? MT_TOOL_PALM : MT_TOOL_FINGER,
						pt.down))
			continue;

		touchscreen_report_pos(input, &ts->prop, pt.x, pt.y, true);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, pt.area);
		input_report_abs(input, ABS_MT_PRESSURE, pt.pressure);
		fod |= ft3683_in_fod_area(ts, pt.x, pt.y);
	}

	input_mt_sync_frame(input);

	if (palm != ts->palm_down) {
		ts->palm_down = palm;
		input_report_key(input, KEY_SLEEP, palm);
	}

	fod &= READ_ONCE(ts->modes.fod);
	if (fod != ts->fod_down) {
		ts->fod_down = fod;
		input_report_key(input, FT3683_KEY_FOD, fod);
	}

	input_sync(input);
}

/* The handler never takes mode_lock: lock holders call disable_irq(). */
static irqreturn_t ft3683_irq(int irq, void *dev_id)
{
	struct ft3683 *ts = dev_id;

	WRITE_ONCE(ts->esd_irq_seen, true);

	if (!READ_ONCE(ts->suspended))
		ft3683_report_touches(ts);
	else if (READ_ONCE(ts->wake_armed))
		ft3683_handle_wake_irq(ts);

	return IRQ_HANDLED;
}

int ft3683_exclusive_begin(struct ft3683 *ts)
{
	ft3683_esd_stop(ts);
	mutex_lock(&ts->mode_lock);

	if (ts->suspended) {
		mutex_unlock(&ts->mode_lock);
		return -EBUSY;
	}

	disable_irq(ts->spi->irq);
	return 0;
}

void ft3683_exclusive_end(struct ft3683 *ts)
{
	ft3683_hw_reset(ts, 200);
	ft3683_release_contacts(ts);
	if (!ft3683_wait_ready(ts))
		ft3683_apply_modes(ts);

	enable_irq(ts->spi->irq);
	ft3683_esd_start(ts);
	mutex_unlock(&ts->mode_lock);
}

/* Gesture/FOD sleep when wake events are wanted, else deep sleep (0xa5 = 3). */
static int ft3683_controller_suspend(struct ft3683 *ts)
{
	struct device *dev = &ts->spi->dev;
	bool wake = device_may_wakeup(dev) && ft3683_wake_wanted(ts);
	int error = 0;

	ft3683_esd_stop(ts);

	guard(mutex)(&ts->mode_lock);
	if (ts->suspended)
		return 0;

	disable_irq(ts->spi->irq);
	ft3683_release_contacts(ts);
	WRITE_ONCE(ts->suspended, true);

	if (wake)
		error = ft3683_arm_wake(ts, true);
	if (!wake || error)
		error = ft3683_write_reg(ts, FT3683_REG_POWER_MODE,
					 FT3683_POWER_MODE_SLEEP);
	if (error)
		dev_warn(dev, "failed to enter sleep mode: %d\n", error);

	if (ts->wake_armed)
		enable_irq(ts->spi->irq);

	return 0;
}

static int ft3683_controller_resume(struct ft3683 *ts)
{
	scoped_guard(mutex, &ts->mode_lock) {
		if (!ts->suspended)
			return 0;

		if (ts->wake_armed)
			disable_irq(ts->spi->irq);

		/* The reset drops gesture mode; stock resume uses a 40 ms settle. */
		ft3683_hw_reset(ts, 40);
		ts->wake_armed = false;
		if (!ft3683_wait_ready(ts))
			ft3683_apply_modes(ts);

		ft3683_release_contacts(ts);
		WRITE_ONCE(ts->suspended, false);
		enable_irq(ts->spi->irq);
		ft3683_esd_start(ts);
	}

	return 0;
}

static int ft3683_panel_prepared(struct drm_panel_follower *follower)
{
	struct ft3683 *ts = container_of(follower, struct ft3683, panel_follower);

	return ft3683_controller_resume(ts);
}

static int ft3683_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft3683 *ts = container_of(follower, struct ft3683, panel_follower);

	return ft3683_controller_suspend(ts);
}

static const struct drm_panel_follower_funcs ft3683_panel_follower_funcs = {
	.panel_prepared = ft3683_panel_prepared,
	.panel_unpreparing = ft3683_panel_unpreparing,
};

static int ft3683_suspend(struct device *dev)
{
	struct ft3683 *ts = dev_get_drvdata(dev);

	if (!ts->is_panel_follower)
		ft3683_controller_suspend(ts);

	if (ts->wake_armed && device_may_wakeup(dev))
		ts->irq_wake = !enable_irq_wake(ts->spi->irq);

	return 0;
}

static int ft3683_resume(struct device *dev)
{
	struct ft3683 *ts = dev_get_drvdata(dev);

	if (ts->irq_wake) {
		disable_irq_wake(ts->spi->irq);
		ts->irq_wake = false;
	}

	if (ts->is_panel_follower)
		return 0;

	return ft3683_controller_resume(ts);
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft3683_pm_ops, ft3683_suspend, ft3683_resume);

static ssize_t chip_id_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	u8 id_h, id_l;
	int error;

	error = ft3683_read_reg(ts, FT3683_REG_CHIP_ID, &id_h);
	if (!error)
		error = ft3683_read_reg(ts, FT3683_REG_CHIP_ID2, &id_l);
	if (error)
		return error;

	return sysfs_emit(buf, "%02x%02x\n", id_h, id_l);
}
static DEVICE_ATTR_RO(chip_id);

static ssize_t irq_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ft3683 *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->mode_lock);
	return sysfs_emit(buf, "%d\n", !ts->irq_user_disabled);
}

static ssize_t irq_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	bool enable;
	int error;

	error = kstrtobool(buf, &enable);
	if (error)
		return error;

	guard(mutex)(&ts->mode_lock);
	if (enable == !ts->irq_user_disabled)
		return count;

	if (enable)
		enable_irq(ts->spi->irq);
	else
		disable_irq(ts->spi->irq);
	ts->irq_user_disabled = !enable;

	return count;
}
static DEVICE_ATTR_RW(irq_enable);

static ssize_t reset_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	bool doit;
	int error;

	error = kstrtobool(buf, &doit);
	if (error)
		return error;
	if (!doit)
		return count;

	error = ft3683_exclusive_begin(ts);
	if (error)
		return error;

	ft3683_exclusive_end(ts);
	return count;
}
static DEVICE_ATTR_WO(reset);

static struct attribute *ft3683_core_attrs[] = {
	&dev_attr_chip_id.attr,
	&dev_attr_irq_enable.attr,
	&dev_attr_reset.attr,
	NULL
};

const struct attribute_group ft3683_core_group = {
	.attrs = ft3683_core_attrs,
};

static const struct attribute_group *ft3683_groups[] = {
	&ft3683_core_group,
	&ft3683_mode_group,
	&ft3683_fw_group,
	&ft3683_selftest_group,
	NULL
};

static int ft3683_power_on(struct ft3683 *ts)
{
	int error;

	/* Reset is held asserted since the GPIO was requested. */
	usleep_range(2000, 2100);

	error = regulator_enable(ts->iovdd);
	if (error)
		return error;

	gpiod_set_value_cansleep(ts->avdd_gpio, 1);
	usleep_range(500, 1000);

	return 0;
}

static void ft3683_power_off(void *data)
{
	struct ft3683 *ts = data;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	gpiod_set_value_cansleep(ts->avdd_gpio, 0);
	regulator_disable(ts->iovdd);
}

static void ft3683_stop_esd(void *data)
{
	ft3683_esd_stop(data);
}

static int ft3683_input_init(struct ft3683 *ts)
{
	struct device *dev = &ts->spi->dev;
	struct input_dev *input;
	unsigned int i;
	int error;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;
	input->name = "FocalTech FT3683";
	input->id.bustype = BUS_SPI;

	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOOL_TYPE, 0, MT_TOOL_MAX, 0, 0);
	for (i = 0; i < ARRAY_SIZE(ft3683_keys); i++)
		input_set_capability(input, EV_KEY, ft3683_keys[i]);

	touchscreen_parse_properties(input, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y)
		return dev_err_probe(dev, -EINVAL,
				     "touchscreen-size-x/y are required\n");

	error = input_mt_init_slots(input, FT3683_MAX_POINTS,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;

	return input_register_device(input);
}

static int ft3683_get_resources(struct ft3683 *ts)
{
	struct device *dev = &ts->spi->dev;

	ts->iovdd = devm_regulator_get(dev, "iovdd");
	if (IS_ERR(ts->iovdd))
		return dev_err_probe(dev, PTR_ERR(ts->iovdd), "failed to get iovdd\n");

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset GPIO\n");

	ts->avdd_gpio = devm_gpiod_get_optional(dev, "avdd", GPIOD_OUT_LOW);
	if (IS_ERR(ts->avdd_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->avdd_gpio),
				     "failed to get avdd GPIO\n");

	return 0;
}

static int ft3683_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft3683 *ts;
	int error;

	spi->bits_per_word = 8;
	error = spi_setup(spi);
	if (error)
		return error;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	spi_set_drvdata(spi, ts);

	error = devm_mutex_init(dev, &ts->bus_lock);
	if (!error)
		error = devm_mutex_init(dev, &ts->mode_lock);
	if (error)
		return error;

	ts->fw_name = FT3683_DEFAULT_FW;
	device_property_read_string(dev, "firmware-name", &ts->fw_name);
	ts->super_res = 1;
	device_property_read_u32(dev, "focaltech,super-resolution-factors",
				 &ts->super_res);
	ft3683_features_init(ts);

	error = ft3683_get_resources(ts);
	if (error)
		return error;

	error = ft3683_power_on(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to power on\n");

	error = devm_add_action_or_reset(dev, ft3683_power_off, ts);
	if (error)
		return error;

	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(200);

	error = ft3683_fw_probe(ts, !ft3683_wait_ready(ts));
	if (error)
		return error;

	error = ft3683_input_init(ts);
	if (error)
		return error;

	ft3683_apply_modes(ts);
	device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));

	error = devm_request_threaded_irq(dev, spi->irq, NULL, ft3683_irq,
					  IRQF_ONESHOT, dev_name(dev), ts);
	if (error)
		return dev_err_probe(dev, error, "failed to request IRQ\n");

	if (drm_is_panel_follower(dev)) {
		ts->panel_follower.funcs = &ft3683_panel_follower_funcs;
		error = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (error)
			return dev_err_probe(dev, error, "failed to follow panel\n");
		ts->is_panel_follower = true;
	}

	error = devm_add_action_or_reset(dev, ft3683_stop_esd, ts);
	if (error)
		return error;

	ft3683_esd_start(ts);
	return 0;
}

static const struct of_device_id ft3683_of_match[] = {
	{ .compatible = "focaltech,ft3683" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft3683_of_match);

static const struct spi_device_id ft3683_spi_ids[] = {
	{ "ft3683" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft3683_spi_ids);

static struct spi_driver ft3683_driver = {
	.driver = {
		.name = "focaltech-ft3683",
		.of_match_table = ft3683_of_match,
		.dev_groups = ft3683_groups,
		.pm = pm_sleep_ptr(&ft3683_pm_ops),
	},
	.id_table = ft3683_spi_ids,
	.probe = ft3683_probe,
};
module_spi_driver(ft3683_driver);

MODULE_FIRMWARE(FT3683_DEFAULT_FW);
MODULE_FIRMWARE("Conf_MultipleTest.ini");
MODULE_DESCRIPTION("FocalTech FT3683 SPI touchscreen driver");
MODULE_LICENSE("GPL");
