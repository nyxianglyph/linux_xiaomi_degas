// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech FT3683 SPI touchscreen driver - modes, wake events and ESD
 *
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd., all rights reserved.
 *
 * Register values follow the stock Xiaomi degas module: glove 0xc0, cover
 * 0xc1, charger 0x8b, palm 0x9a/0x9b, game 0x99, report rate 0x13,
 * orientation 0x8c, edge filter 0x8d, touch parameters 0xc1 (7-byte
 * packet), gesture enable 0xd0-0xd8, wake events 0xcf/0xe1, gesture data
 * 0xd3, ESD heartbeat 0x91.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include "ft3683.h"

#define FT3683_REPORT_RATE_NORMAL	0x87	/* 135 Hz */
#define FT3683_REPORT_RATE_HIGH		0xf0	/* 240 Hz */

#define FT3683_WAKE_DOUBLE_TAP		0x24
#define FT3683_WAKE_SINGLE_TAP		0x25
#define FT3683_WAKE_FOD			0x26
#define FT3683_WAKE_EVENT_LEN		9
#define FT3683_GESTURE_DATA_LEN		26

#define FT3683_ESD_INTERVAL_MS		1000
#define FT3683_ESD_HOLD_MAX		5

struct ft3683_tune_desc {
	const char *prop;
	struct ft3683_range def;
};

/* DT property names and the stock degas defaults (mi_tp,*-array: max, min, def). */
static const struct ft3683_tune_desc ft3683_tunes[FT3683_TUNE_COUNT] = {
	[FT3683_TUNE_GAME]		= { "focaltech,game-mode-array",	{ 0, 1, 0 } },
	[FT3683_TUNE_ACTIVE]		= { "focaltech,active-mode-array",	{ 0, 1, 0 } },
	[FT3683_TUNE_UP_THRESHOLD]	= { "focaltech,up-threshold-array",	{ 0, 4, 3 } },
	[FT3683_TUNE_TOLERANCE]		= { "focaltech,tolerance-array",	{ 0, 4, 2 } },
	[FT3683_TUNE_AIM_SENSITIVITY]	= { "focaltech,aim-sensitivity-array", { 0, 4, 2 } },
	[FT3683_TUNE_TAP_STABILITY]	= { "focaltech,tap-stability-array",	{ 0, 4, 2 } },
	[FT3683_TUNE_EXPERT]		= { "focaltech,expert-mode-array",	{ 0, 3, 0 } },
	[FT3683_TUNE_EDGE_FILTER]	= { "focaltech,edge-filter-array",	{ 0, 3, 2 } },
	[FT3683_TUNE_ORIENTATION]	= { "focaltech,panel-orien-array",	{ 0, 3, 0 } },
	[FT3683_TUNE_REPORT_RATE]	= { "focaltech,report-rate-array",	{ 0, 1, 0 } },
};

static const u32 ft3683_default_touch_range[5] = { 1, 5, 10, 15, 20 };
static const u32 ft3683_default_touch_expert[12] = {
	10, 10, 10, 10, 20, 20, 15, 10, 20, 20, 20, 10,
};

static const struct {
	u8 id;
	u16 key;
} ft3683_gesture_keys[] = {
	{ 0x20, KEY_LEFT }, { 0x21, KEY_RIGHT }, { 0x22, KEY_UP },
	{ 0x23, KEY_DOWN }, { 0x30, KEY_O }, { 0x31, KEY_W },
	{ 0x32, KEY_M }, { 0x33, KEY_E }, { 0x34, KEY_C },
	{ 0x41, KEY_Z }, { 0x44, KEY_L }, { 0x46, KEY_S }, { 0x54, KEY_V },
};

static void ft3683_parse_tune(struct device *dev, const struct ft3683_tune_desc *desc,
			      struct ft3683_range *range)
{
	u32 val[3];

	*range = desc->def;
	if (device_property_read_u32_array(dev, desc->prop, val, ARRAY_SIZE(val)))
		return;

	if (val[1] > val[0] || val[2] < val[1] || val[2] > val[0]) {
		dev_warn(dev, "%s: invalid range, using defaults\n", desc->prop);
		return;
	}

	range->max = val[0];
	range->min = val[1];
	range->def = val[2];
}

static void ft3683_parse_area(struct ft3683 *ts)
{
	struct device *dev = &ts->spi->dev;
	struct ft3683_area *a = &ts->fod_area;

	ts->has_fod_area =
		!device_property_read_u32(dev, "focaltech,fod-lx", &a->x) &&
		!device_property_read_u32(dev, "focaltech,fod-ly", &a->y) &&
		!device_property_read_u32(dev, "focaltech,fod-x-size", &a->width) &&
		!device_property_read_u32(dev, "focaltech,fod-y-size", &a->height);
}

static void ft3683_parse_table(struct device *dev, const char *prop,
			       const u32 *def, u32 *table, size_t n)
{
	if (device_property_read_u32_array(dev, prop, table, n))
		memcpy(table, def, n * sizeof(*table));
}

bool ft3683_in_fod_area(struct ft3683 *ts, unsigned int x, unsigned int y)
{
	const struct ft3683_area *a = &ts->fod_area;

	return ts->has_fod_area &&
	       x >= a->x && x < a->x + a->width &&
	       y >= a->y && y < a->y + a->height;
}

/* Tunables 1..5 index touch-range-array (stock reads index v - 1 unclamped). */
static u8 ft3683_range_value(struct ft3683 *ts, u32 v)
{
	return ts->touch_range[clamp(v, 1, 5) - 1];
}

static int ft3683_write_touch_param(struct ft3683 *ts)
{
	const u32 *t = ts->modes.tune;
	u32 expert = t[FT3683_TUNE_EXPERT];
	u8 pkt[6];
	int i;

	pkt[0] = t[FT3683_TUNE_GAME];
	pkt[1] = t[FT3683_TUNE_ACTIVE] ? 30 : 3;

	if (expert) {
		for (i = 0; i < 4; i++)
			pkt[2 + i] = ts->touch_expert[(expert - 1) * 4 + i];
	} else {
		pkt[2] = ft3683_range_value(ts, t[FT3683_TUNE_TOLERANCE]);
		pkt[3] = ft3683_range_value(ts, t[FT3683_TUNE_UP_THRESHOLD]);
		pkt[4] = ft3683_range_value(ts, t[FT3683_TUNE_AIM_SENSITIVITY]);
		pkt[5] = ft3683_range_value(ts, t[FT3683_TUNE_TAP_STABILITY]);
	}

	return ft3683_write(ts, FT3683_CMD_TOUCH_PARAM, pkt, sizeof(pkt));
}

static u8 ft3683_orientation_value(u32 orientation, bool game)
{
	switch (orientation) {
	case 1:
		return game ? 3 : 1;
	case 3:
		return game ? 4 : 2;
	default:
		return 0;
	}
}

static int ft3683_write_report_rate(struct ft3683 *ts)
{
	const u32 *t = ts->modes.tune;
	bool high = t[FT3683_TUNE_GAME] || t[FT3683_TUNE_REPORT_RATE];
	u8 val[2] = { 0, high ? FT3683_REPORT_RATE_HIGH : FT3683_REPORT_RATE_NORMAL };

	return ft3683_write(ts, FT3683_CMD_REPORT_RATE, val, sizeof(val));
}

/* Read-modify-write with read-back, as stock fts_gesture_reg_write(). */
static int ft3683_update_bits(struct ft3683 *ts, u8 reg, u8 mask, bool set)
{
	u8 val, check;
	int i, error;

	for (i = 0; i < 5; i++) {
		error = ft3683_read_reg(ts, reg, &val);
		if (error)
			continue;

		val = set ? val | mask : val & ~mask;
		error = ft3683_write_reg(ts, reg, val);
		if (error)
			continue;

		usleep_range(1000, 2000);
		if (!ft3683_read_reg(ts, reg, &check) && check == val)
			return 0;
	}

	return error ?: -EIO;
}

/*
 * The degas firmware streams raw THP frames (0xa5 0x5f header) after reset;
 * stock only leaves that mode for trusted UI (focal_tpd_enter_tui ->
 * fts_enable_touch_raw(0)). Write 0 with read-back, 3 tries, as stock does.
 */
static int ft3683_disable_touch_raw(struct ft3683 *ts)
{
	u8 val;
	int i, error;

	for (i = 0; i < 3; i++) {
		error = ft3683_write_reg(ts, FT3683_REG_TOUCH_RAW, 0x00);
		if (!error)
			error = ft3683_read_reg(ts, FT3683_REG_TOUCH_RAW, &val);
		if (!error && !val)
			return 0;
		usleep_range(1000, 2000);
	}

	return error ?: -EIO;
}

int ft3683_apply_modes(struct ft3683 *ts)
{
	const struct ft3683_modes *m = &ts->modes;
	const u32 *t = m->tune;
	int error;

	error = ft3683_disable_touch_raw(ts);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_REG_GLOVE, m->glove);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_REG_COVER, m->cover);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_REG_CHARGER, m->charger);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_REG_PALM_EN, m->palm);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_REG_GAME_MODE, t[FT3683_TUNE_GAME]);
	if (!error)
		error = ft3683_write_touch_param(ts);
	if (!error)
		error = ft3683_write_report_rate(ts);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_REG_ORIENTATION,
					 ft3683_orientation_value(t[FT3683_TUNE_ORIENTATION],
								  t[FT3683_TUNE_GAME]));
	if (!error)
		error = ft3683_write_reg(ts, FT3683_REG_EDGE_FILTER,
					 t[FT3683_TUNE_EDGE_FILTER]);
	if (!error)
		error = ft3683_update_bits(ts, FT3683_REG_WAKE_EVENT_EN,
					   FT3683_WAKE_EVENT_FOD, m->fod);
	if (error)
		dev_err(&ts->spi->dev, "failed to apply touch modes: %d\n", error);

	return error;
}

bool ft3683_wake_wanted(struct ft3683 *ts)
{
	return ts->modes.double_tap || ts->modes.single_tap || ts->modes.fod;
}

static int ft3683_enable_gestures(struct ft3683 *ts)
{
	static const u8 type_regs[] = { 0xd1, 0xd2, 0xd5, 0xd6, 0xd7, 0xd8 };
	unsigned int i;
	int error;

	for (i = 0; i < ARRAY_SIZE(type_regs); i++) {
		error = ft3683_write_reg(ts, type_regs[i], 0xff);
		if (error)
			return error;
	}

	return ft3683_update_bits(ts, FT3683_REG_GESTURE_EN, FT3683_GESTURE_EN, true);
}

int ft3683_arm_wake(struct ft3683 *ts, bool arm)
{
	bool taps = arm && (ts->modes.double_tap || ts->modes.single_tap);
	int error;

	if (taps)
		error = ft3683_enable_gestures(ts);
	else
		error = ft3683_update_bits(ts, FT3683_REG_GESTURE_EN,
					   FT3683_GESTURE_EN, false);
	if (!error)
		error = ft3683_update_bits(ts, FT3683_REG_WAKE_EVENT_EN,
					   FT3683_WAKE_EVENT_TAP, taps);
	if (!error)
		error = ft3683_update_bits(ts, FT3683_REG_WAKE_EVENT_EN,
					   FT3683_WAKE_EVENT_FOD, ts->modes.fod);
	if (!error)
		ts->wake_armed = arm;

	return error;
}

static void ft3683_report_key(struct ft3683 *ts, unsigned int key)
{
	input_report_key(ts->input, key, 1);
	input_sync(ts->input);
	input_report_key(ts->input, key, 0);
	input_sync(ts->input);
	pm_wakeup_event(&ts->spi->dev, 0);
}

static void ft3683_report_gesture(struct ft3683 *ts)
{
	u8 buf[FT3683_GESTURE_DATA_LEN];
	unsigned int i;

	if (ft3683_read(ts, FT3683_REG_GESTURE_DATA, buf, sizeof(buf)))
		return;

	for (i = 0; i < ARRAY_SIZE(ft3683_gesture_keys); i++) {
		if (ft3683_gesture_keys[i].id == buf[0]) {
			ft3683_report_key(ts, ft3683_gesture_keys[i].key);
			return;
		}
	}
}

static void ft3683_report_fod(struct ft3683 *ts, bool down)
{
	if (ts->fod_down == down)
		return;

	ts->fod_down = down;
	input_report_key(ts->input, FT3683_KEY_FOD, down);
	input_sync(ts->input);
	if (down)
		pm_wakeup_event(&ts->spi->dev, 0);
}

/* Wake event layout (0xe1): [1] event id, [4..7] x/y BE, [8] FOD down. */
void ft3683_handle_wake_irq(struct ft3683 *ts)
{
	u8 ev[FT3683_WAKE_EVENT_LEN];

	if (ft3683_read(ts, FT3683_REG_WAKE_EVENT, ev, sizeof(ev)))
		return;

	switch (ev[1]) {
	case FT3683_WAKE_DOUBLE_TAP:
		if (ts->modes.double_tap)
			ft3683_report_key(ts, KEY_WAKEUP);
		break;
	case FT3683_WAKE_SINGLE_TAP:
		if (ts->modes.single_tap)
			ft3683_report_key(ts, KEY_GOTO);
		break;
	case FT3683_WAKE_FOD:
		if (ts->modes.fod)
			ft3683_report_fod(ts, ev[8]);
		break;
	default:
		ft3683_report_gesture(ts);
		break;
	}
}

static bool ft3683_esd_check_failed(struct ft3683 *ts)
{
	u8 val;
	int i;

	if (ft3683_read_reg(ts, FT3683_REG_WORKMODE, &val) ||
	    (val & 0x70) != FT3683_WORKMODE_WORK)
		return false;

	for (i = 0; i < 3; i++) {
		if (!ft3683_read_reg(ts, FT3683_REG_CHIP_ID, &val) &&
		    val == FT3683_CHIP_ID_H)
			break;
		usleep_range(10000, 11000);
	}
	if (i == 3)
		return true;

	if (ft3683_read_reg(ts, FT3683_REG_FLOW_WORK_CNT, &val))
		return false;

	if (val == ts->esd_flow_last)
		ts->esd_flow_hold++;
	else
		ts->esd_flow_hold = 0;
	ts->esd_flow_last = val;

	return ts->esd_flow_hold >= FT3683_ESD_HOLD_MAX;
}

static void ft3683_esd_work(struct work_struct *work)
{
	struct ft3683 *ts = container_of(to_delayed_work(work), struct ft3683,
					 esd_work);

	scoped_guard(mutex, &ts->mode_lock) {
		if (ts->suspended || !ts->esd_enabled)
			return;

		/* Interrupts since the last check prove the firmware is alive. */
		if (READ_ONCE(ts->esd_irq_seen)) {
			WRITE_ONCE(ts->esd_irq_seen, false);
		} else if (ft3683_esd_check_failed(ts)) {
			dev_warn(&ts->spi->dev, "ESD check failed, resetting controller\n");
			disable_irq(ts->spi->irq);
			ft3683_hw_reset(ts, 200);
			ft3683_release_contacts(ts);
			if (!ft3683_wait_ready(ts))
				ft3683_apply_modes(ts);
			ts->esd_flow_hold = 0;
			enable_irq(ts->spi->irq);
		}
	}

	schedule_delayed_work(&ts->esd_work, msecs_to_jiffies(FT3683_ESD_INTERVAL_MS));
}

void ft3683_esd_start(struct ft3683 *ts)
{
	if (!ts->esd_enabled)
		return;

	ts->esd_flow_hold = 0;
	schedule_delayed_work(&ts->esd_work, msecs_to_jiffies(FT3683_ESD_INTERVAL_MS));
}

/* Must not be called with mode_lock held: the worker takes it. */
void ft3683_esd_stop(struct ft3683 *ts)
{
	cancel_delayed_work_sync(&ts->esd_work);
}

void ft3683_features_init(struct ft3683 *ts)
{
	struct device *dev = &ts->spi->dev;
	int i;

	for (i = 0; i < FT3683_TUNE_COUNT; i++) {
		ft3683_parse_tune(dev, &ft3683_tunes[i], &ts->range[i]);
		ts->modes.tune[i] = ts->range[i].def;
	}

	ft3683_parse_table(dev, "focaltech,touch-range-array",
			   ft3683_default_touch_range, ts->touch_range,
			   ARRAY_SIZE(ts->touch_range));
	ft3683_parse_table(dev, "focaltech,touch-expert-array",
			   ft3683_default_touch_expert, ts->touch_expert,
			   ARRAY_SIZE(ts->touch_expert));
	ft3683_parse_area(ts);

	ts->esd_enabled = true;
	INIT_DELAYED_WORK(&ts->esd_work, ft3683_esd_work);
}

/* sysfs: one attribute per switch / tunable, all re-applied after resets */

enum ft3683_switch {
	FT3683_SW_DOUBLE_TAP,
	FT3683_SW_SINGLE_TAP,
	FT3683_SW_FOD,
	FT3683_SW_PALM,
	FT3683_SW_GLOVE,
	FT3683_SW_COVER,
	FT3683_SW_CHARGER,
};

struct ft3683_attr {
	struct device_attribute attr;
	unsigned int index;
};

#define to_ft3683_attr(a) container_of(a, struct ft3683_attr, attr)

static bool *ft3683_switch(struct ft3683_modes *m, enum ft3683_switch sw)
{
	switch (sw) {
	case FT3683_SW_DOUBLE_TAP:
		return &m->double_tap;
	case FT3683_SW_SINGLE_TAP:
		return &m->single_tap;
	case FT3683_SW_FOD:
		return &m->fod;
	case FT3683_SW_PALM:
		return &m->palm;
	case FT3683_SW_GLOVE:
		return &m->glove;
	case FT3683_SW_COVER:
		return &m->cover;
	case FT3683_SW_CHARGER:
		return &m->charger;
	}

	return NULL;
}

static ssize_t ft3683_switch_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ft3683 *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->mode_lock);
	return sysfs_emit(buf, "%d\n", *ft3683_switch(&ts->modes,
						      to_ft3683_attr(attr)->index));
}

/* Applies at once while awake; wake switches take effect at the next suspend. */
static ssize_t ft3683_commit(struct ft3683 *ts, size_t count)
{
	int error;

	if (ts->suspended)
		return count;

	error = ft3683_apply_modes(ts);
	return error ?: count;
}

static ssize_t ft3683_switch_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	bool val;
	int error;

	error = kstrtobool(buf, &val);
	if (error)
		return error;

	guard(mutex)(&ts->mode_lock);
	*ft3683_switch(&ts->modes, to_ft3683_attr(attr)->index) = val;
	return ft3683_commit(ts, count);
}

static ssize_t ft3683_tune_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	unsigned int idx = to_ft3683_attr(attr)->index;

	guard(mutex)(&ts->mode_lock);
	return sysfs_emit(buf, "%u %u %u %u\n", ts->modes.tune[idx],
			  ts->range[idx].min, ts->range[idx].max,
			  ts->range[idx].def);
}

static ssize_t ft3683_tune_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	unsigned int idx = to_ft3683_attr(attr)->index;
	u32 val;
	int error;

	error = kstrtou32(buf, 0, &val);
	if (error)
		return error;

	if (val < ts->range[idx].min || val > ts->range[idx].max)
		return -ERANGE;

	guard(mutex)(&ts->mode_lock);
	ts->modes.tune[idx] = val;
	return ft3683_commit(ts, count);
}

static ssize_t esd_check_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ft3683 *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ts->esd_enabled));
}

static ssize_t esd_check_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	bool val;
	int error;

	error = kstrtobool(buf, &val);
	if (error)
		return error;

	ft3683_esd_stop(ts);
	scoped_guard(mutex, &ts->mode_lock) {
		ts->esd_enabled = val;
		if (!ts->suspended)
			ft3683_esd_start(ts);
	}

	return count;
}
static DEVICE_ATTR_RW(esd_check);

#define FT3683_SWITCH_ATTR(_name, _sw)					\
	static struct ft3683_attr ft3683_attr_##_name = {		\
		.attr = __ATTR(_name, 0644, ft3683_switch_show,		\
			       ft3683_switch_store),			\
		.index = _sw,						\
	}

#define FT3683_TUNE_ATTR(_name, _tune)					\
	static struct ft3683_attr ft3683_attr_##_name = {		\
		.attr = __ATTR(_name, 0644, ft3683_tune_show,		\
			       ft3683_tune_store),			\
		.index = _tune,						\
	}

FT3683_SWITCH_ATTR(double_tap_enable, FT3683_SW_DOUBLE_TAP);
FT3683_SWITCH_ATTR(single_tap_enable, FT3683_SW_SINGLE_TAP);
FT3683_SWITCH_ATTR(fod_enable, FT3683_SW_FOD);
FT3683_SWITCH_ATTR(palm_enable, FT3683_SW_PALM);
FT3683_SWITCH_ATTR(glove_mode, FT3683_SW_GLOVE);
FT3683_SWITCH_ATTR(cover_mode, FT3683_SW_COVER);
FT3683_SWITCH_ATTR(charger_mode, FT3683_SW_CHARGER);

FT3683_TUNE_ATTR(game_mode, FT3683_TUNE_GAME);
FT3683_TUNE_ATTR(active_mode, FT3683_TUNE_ACTIVE);
FT3683_TUNE_ATTR(up_threshold, FT3683_TUNE_UP_THRESHOLD);
FT3683_TUNE_ATTR(tolerance, FT3683_TUNE_TOLERANCE);
FT3683_TUNE_ATTR(aim_sensitivity, FT3683_TUNE_AIM_SENSITIVITY);
FT3683_TUNE_ATTR(tap_stability, FT3683_TUNE_TAP_STABILITY);
FT3683_TUNE_ATTR(expert_mode, FT3683_TUNE_EXPERT);
FT3683_TUNE_ATTR(edge_filter, FT3683_TUNE_EDGE_FILTER);
FT3683_TUNE_ATTR(panel_orientation, FT3683_TUNE_ORIENTATION);
FT3683_TUNE_ATTR(report_rate, FT3683_TUNE_REPORT_RATE);

static struct attribute *ft3683_mode_attrs[] = {
	&ft3683_attr_double_tap_enable.attr.attr,
	&ft3683_attr_single_tap_enable.attr.attr,
	&ft3683_attr_fod_enable.attr.attr,
	&ft3683_attr_palm_enable.attr.attr,
	&ft3683_attr_glove_mode.attr.attr,
	&ft3683_attr_cover_mode.attr.attr,
	&ft3683_attr_charger_mode.attr.attr,
	&ft3683_attr_game_mode.attr.attr,
	&ft3683_attr_active_mode.attr.attr,
	&ft3683_attr_up_threshold.attr.attr,
	&ft3683_attr_tolerance.attr.attr,
	&ft3683_attr_aim_sensitivity.attr.attr,
	&ft3683_attr_tap_stability.attr.attr,
	&ft3683_attr_expert_mode.attr.attr,
	&ft3683_attr_edge_filter.attr.attr,
	&ft3683_attr_panel_orientation.attr.attr,
	&ft3683_attr_report_rate.attr.attr,
	&dev_attr_esd_check.attr,
	NULL
};

const struct attribute_group ft3683_mode_group = {
	.attrs = ft3683_mode_attrs,
};
