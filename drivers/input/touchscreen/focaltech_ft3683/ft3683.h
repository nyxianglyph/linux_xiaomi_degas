/* SPDX-License-Identifier: GPL-2.0 */
/*
 * FocalTech FT3683 SPI touchscreen driver - shared definitions
 *
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd., all rights reserved.
 */

#ifndef _FOCALTECH_FT3683_H
#define _FOCALTECH_FT3683_H

#include <drm/drm_panel.h>
#include <linux/cache.h>
#include <linux/input/touchscreen.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct attribute_group;
struct gpio_desc;
struct input_dev;
struct regulator;
struct spi_device;

/* Application registers (FocalTech V3.x register map) */
#define FT3683_REG_WORKMODE		0x00
#define FT3683_WORKMODE_WORK		0x00
#define FT3683_WORKMODE_FACTORY		0x40
#define FT3683_REG_TOUCH		0x01
#define FT3683_CMD_REPORT_RATE		0x13
#define FT3683_REG_CHARGER		0x8b
#define FT3683_REG_ORIENTATION		0x8c
#define FT3683_REG_EDGE_FILTER		0x8d
#define FT3683_REG_FLOW_WORK_CNT	0x91
#define FT3683_REG_GAME_MODE		0x99
#define FT3683_REG_PALM_EN		0x9a
/* 0x41: raw THP frames for a host-side algorithm, 0x00: firmware reports points */
#define FT3683_REG_TOUCH_RAW		0x9e
#define FT3683_REG_PALM_STATUS		0x9b
#define FT3683_REG_CHIP_ID2		0x9f
#define FT3683_REG_CHIP_ID		0xa3
#define FT3683_REG_POWER_MODE		0xa5
#define FT3683_POWER_MODE_SLEEP		0x03
#define FT3683_REG_FW_VER		0xa6
#define FT3683_REG_GLOVE		0xc0
/* 0xc1 is the cover-mode register and also takes the 7-byte touch-param packet */
#define FT3683_REG_COVER		0xc1
#define FT3683_CMD_TOUCH_PARAM		0xc1
#define FT3683_REG_WAKE_EVENT_EN	0xcf
#define FT3683_WAKE_EVENT_TAP		BIT(0)
#define FT3683_WAKE_EVENT_FOD		BIT(1)
#define FT3683_REG_GESTURE_EN		0xd0
#define FT3683_GESTURE_EN		BIT(0)
#define FT3683_REG_GESTURE_DATA		0xd3
#define FT3683_REG_WAKE_EVENT		0xe1

#define FT3683_CHIP_ID_H		0x36
#define FT3683_CHIP_ID_L		0x83
#define FT3683_BOOT_ID_L		0xa3

#define FT3683_MAX_POINTS		10

/* Stock Xiaomi BTN_INFO; mainline has no fingerprint-area keycode (0x152 is unassigned). */
#define FT3683_KEY_FOD			0x152

/* One SPI frame carries at most this much payload (stock SPI_BUF_LENGTH). */
#define FT3683_XFER_MAX			4096
#define FT3683_FRAME_OVERHEAD		9	/* header + dummy + crc */
#define FT3683_MAX_PAYLOAD		(FT3683_XFER_MAX - FT3683_FRAME_OVERHEAD)

/* Xiaomi touch-mode tunables, indexed like the stock touch_mode[] table */
enum ft3683_tunable {
	FT3683_TUNE_GAME,
	FT3683_TUNE_ACTIVE,
	FT3683_TUNE_UP_THRESHOLD,
	FT3683_TUNE_TOLERANCE,
	FT3683_TUNE_AIM_SENSITIVITY,
	FT3683_TUNE_TAP_STABILITY,
	FT3683_TUNE_EXPERT,
	FT3683_TUNE_EDGE_FILTER,
	FT3683_TUNE_ORIENTATION,
	FT3683_TUNE_REPORT_RATE,
	FT3683_TUNE_COUNT,
};

struct ft3683_range {
	u32 min;
	u32 max;
	u32 def;
};

/* User-selected modes; re-applied after every controller reset. */
struct ft3683_modes {
	bool double_tap;
	bool single_tap;
	bool fod;
	bool palm;
	bool glove;
	bool cover;
	bool charger;
	u32 tune[FT3683_TUNE_COUNT];
};

struct ft3683_area {
	u32 x;
	u32 y;
	u32 width;
	u32 height;
};

struct ft3683 {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator *iovdd;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *avdd_gpio;
	const char *fw_name;

	u32 super_res;
	bool has_fod_area;
	struct ft3683_area fod_area;
	struct ft3683_range range[FT3683_TUNE_COUNT];
	u32 touch_range[5];
	u32 touch_expert[12];

	/* Serialises SPI frames and tx_buf/rx_buf. */
	struct mutex bus_lock;
	/* Serialises modes, suspend state and exclusive controller access. */
	struct mutex mode_lock;
	struct ft3683_modes modes;
	bool suspended;
	bool wake_armed;
	bool irq_wake;
	bool irq_user_disabled;
	bool fod_down;
	bool palm_down;

	struct drm_panel_follower panel_follower;
	bool is_panel_follower;

	struct delayed_work esd_work;
	bool esd_enabled;
	bool esd_irq_seen;
	u8 esd_flow_last;
	u8 esd_flow_hold;

	u8 tx_buf[FT3683_XFER_MAX] ____cacheline_aligned;
	u8 rx_buf[FT3683_XFER_MAX] ____cacheline_aligned;
};

/* spi.c: framed register access (CRC-checked reads) and raw frames */
int ft3683_read(struct ft3683 *ts, u8 addr, void *data, size_t len);
int ft3683_write(struct ft3683 *ts, u8 addr, const void *data, size_t len);
int ft3683_read_reg(struct ft3683 *ts, u8 reg, u8 *val);
int ft3683_write_reg(struct ft3683 *ts, u8 reg, u8 val);
int ft3683_raw_xfer(struct ft3683 *ts, const u8 *tx, u8 *rx, size_t len);

void ft3683_hw_reset(struct ft3683 *ts, unsigned int settle_ms);
int ft3683_wait_ready(struct ft3683 *ts);
void ft3683_release_contacts(struct ft3683 *ts);
int ft3683_exclusive_begin(struct ft3683 *ts);
void ft3683_exclusive_end(struct ft3683 *ts);

/* features.c: modes, wake events, ESD, mode sysfs */
void ft3683_features_init(struct ft3683 *ts);
int ft3683_apply_modes(struct ft3683 *ts);
int ft3683_arm_wake(struct ft3683 *ts, bool arm);
bool ft3683_wake_wanted(struct ft3683 *ts);
void ft3683_handle_wake_irq(struct ft3683 *ts);
bool ft3683_in_fod_area(struct ft3683 *ts, unsigned int x, unsigned int y);
void ft3683_esd_start(struct ft3683 *ts);
void ft3683_esd_stop(struct ft3683 *ts);

/* fw.c: firmware version check and opt-in flash update */
int ft3683_fw_probe(struct ft3683 *ts, bool app_running);
int ft3683_read_boot_id(struct ft3683 *ts, u8 id[2]);

extern const struct attribute_group ft3683_selftest_group;
extern const struct attribute_group ft3683_core_group;
extern const struct attribute_group ft3683_mode_group;
extern const struct attribute_group ft3683_fw_group;

#endif
