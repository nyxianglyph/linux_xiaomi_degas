// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech FT3683 SPI touchscreen driver - production self-test
 *
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd., all rights reserved.
 *
 * Reading the "selftest" attribute runs the items that Conf_MultipleTest.ini
 * (loaded with request_firmware(), as the stock driver does) enables, with
 * the thresholds it gives. Factory-mode helpers and register values follow
 * the stock degas module (enter_factory_mode, start_scan, get_rawdata,
 * get_cb_mc_sc, get_rawdata_mc_sc, short_get_adc_data_mc, ft5672_*); the
 * item algorithms follow the FocalTech FT3658U (ft5652) reference.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/kstrtox.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include "ft3683.h"

#define FT3683_TEST_INI			"Conf_MultipleTest.ini"

#define FT3683_FREG_LINE_ADDR		0x01
#define FT3683_FREG_CHX_NUM		0x02
#define FT3683_FREG_CHY_NUM		0x03
#define FT3683_FREG_DATA_SELECT		0x06
#define FT3683_FREG_WC_SEL		0x09
#define FT3683_FREG_FRE_LIST		0x0a
#define FT3683_FREG_PARAM_UPDATE	0x0e
#define FT3683_FREG_HC_SEL		0x0f
#define FT3683_FREG_NORMALIZE		0x16
#define FT3683_FREG_RAWDATA_MC_SC	0x36
#define FT3683_FREG_MC_SC_MODE		0x44
#define FT3683_FREG_CB_OFF		0x45
#define FT3683_FREG_CB_OFF_H		0x49
#define FT3683_FREG_CB_DATA		0x4e
#define FT3683_FREG_PATTERN		0x53
#define FT3683_FREG_NOMAPPING		0x54
#define FT3683_FREG_CHX_NUM_NOMAP	0x55
#define FT3683_FREG_CHY_NUM_NOMAP	0x56
#define FT3683_FREG_RESET_TEST		0xad
#define FT3683_FREG_FIR			0xbd
#define FT3683_FREG_SHORT_EN		0xc0
#define FT3683_FREG_SHORT_STATE		0xc3
#define FT3683_FREG_SHORT_DATA		0xc4

#define FT3683_SCAN_START		0xc0
#define FT3683_STATE_OK			0xaa
#define FT3683_SHORT_MODE_CA		0x01
#define FT3683_LINE_RAWDATA		0xaa
#define FT3683_LINE_SCAP_WP_ON		0xac
#define FT3683_LINE_SCAP_WP_OFF		0xab

#define FT3683_TEST_CHUNK		32
#define FT3683_TX_MAX			60
#define FT3683_RX_MAX			100
#define FT3683_RETRY_DELAY_MS		18

enum ft3683_map { FT3683_MAPPING = 0, FT3683_NO_MAPPING = 1 };

enum ft3683_wp { FT3683_WP_OFF = 0, FT3683_WP_ON = 1 };

struct ft3683_test {
	struct ft3683 *ts;
	const char *ini;
	size_t ini_len;
	unsigned int tx, rx;		/* mapped nodes: tx * rx */
	unsigned int sc_tx, sc_rx;	/* self-cap channels: rx first, then tx */
	int *data;
	int *min;
	int *max;
};

/* --- INI access (bounded, read-only view of the firmware blob) --- */

static const char *ft3683_ini_line_end(const char *p, const char *end)
{
	const char *nl = memchr(p, '\n', end - p);

	return nl ? nl : end;
}

static bool ft3683_ini_lookup(const struct ft3683_test *t, const char *section,
			      const char *key, const char **val, size_t *len)
{
	const char *p = t->ini, *end = t->ini + t->ini_len;
	size_t slen = strlen(section), klen = strlen(key);
	bool in_section = false;

	while (p < end) {
		const char *eol = ft3683_ini_line_end(p, end);
		size_t n = eol - p;

		while (n && (p[n - 1] == '\r' || p[n - 1] == ' '))
			n--;

		if (n && p[0] == '[') {
			in_section = n == slen + 2 && !memcmp(p + 1, section, slen);
		} else if (in_section && n > klen && p[klen] == '=' &&
			   !memcmp(p, key, klen)) {
			*val = p + klen + 1;
			*len = n - klen - 1;
			return true;
		}

		p = eol + 1;
	}

	return false;
}

static int ft3683_parse_int(const char *s, size_t len, int *out)
{
	char tmp[16];

	while (len && *s == ' ') {
		s++;
		len--;
	}
	if (!len || len >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, s, len);
	tmp[len] = '\0';
	return kstrtoint(strim(tmp), 10, out);
}

static int ft3683_ini_int(const struct ft3683_test *t, const char *section,
			  const char *key, int def)
{
	const char *val;
	size_t len;
	int out;

	if (!ft3683_ini_lookup(t, section, key, &val, &len) ||
	    ft3683_parse_int(val, len, &out))
		return def;

	return out;
}

static bool ft3683_item_enabled(const struct ft3683_test *t, const char *item)
{
	return ft3683_ini_int(t, "TestItem", item, 0) == 1;
}

/* Fill one row from "<key><row>=v0, v1, ..."; returns false if absent. */
static bool ft3683_ini_row(const struct ft3683_test *t, const char *key,
			   unsigned int row, int *out, unsigned int n)
{
	char name[48];
	const char *val, *end;
	size_t len;
	unsigned int i;

	snprintf(name, sizeof(name), "%s%u", key, row);
	if (!ft3683_ini_lookup(t, "SpecialSet", name, &val, &len))
		return false;

	end = val + len;
	for (i = 0; i < n && val < end; i++) {
		const char *comma = memchr(val, ',', end - val);
		const char *stop = comma ?: end;

		if (ft3683_parse_int(val, stop - val, &out[i]))
			return false;
		val = stop + 1;
	}

	return i == n;
}

/* Per-node limits from SpecialSet rows, falling back to the basic limits. */
static void ft3683_node_limits(struct ft3683_test *t, const char *min_key,
			       const char *max_key, int def_min, int def_max)
{
	unsigned int row, i, nodes = t->tx * t->rx;

	for (i = 0; i < nodes; i++) {
		t->min[i] = def_min;
		t->max[i] = def_max;
	}

	for (row = 0; row < t->tx; row++) {
		ft3683_ini_row(t, min_key, row + 1, &t->min[row * t->rx], t->rx);
		ft3683_ini_row(t, max_key, row + 1, &t->max[row * t->rx], t->rx);
	}
}

/* --- factory-mode helpers (stock degas values) --- */

static int ft3683_set_mode(struct ft3683 *ts, u8 mode, unsigned int settle_ms)
{
	u8 val;
	int i, j;

	if (!ft3683_read_reg(ts, FT3683_REG_WORKMODE, &val) && val == mode)
		return 0;

	for (i = 0; i < 5; i++) {
		if (!ft3683_write_reg(ts, FT3683_REG_WORKMODE, mode)) {
			for (j = 0; j < 20; j++) {
				msleep(FT3683_RETRY_DELAY_MS);
				if (!ft3683_read_reg(ts, FT3683_REG_WORKMODE, &val) &&
				    val == mode) {
					msleep(settle_ms);
					return 0;
				}
			}
		}
		msleep(50);
	}

	return -ETIMEDOUT;
}

static int ft3683_enter_factory(struct ft3683 *ts)
{
	return ft3683_set_mode(ts, FT3683_WORKMODE_FACTORY, 200);
}

static int ft3683_enter_work(struct ft3683 *ts)
{
	return ft3683_set_mode(ts, FT3683_WORKMODE_WORK, 0);
}

static int ft3683_poll_reg(struct ft3683 *ts, u8 reg, u8 want,
			   unsigned int delay_ms)
{
	u8 val;
	int i;

	for (i = 0; i < 50; i++) {
		msleep(delay_ms);
		if (!ft3683_read_reg(ts, reg, &val) && val == want)
			return 0;
	}

	return -ETIMEDOUT;
}

static int ft3683_write_settle(struct ft3683 *ts, u8 reg, u8 val)
{
	int error = ft3683_write_reg(ts, reg, val);

	return error ?: ft3683_poll_reg(ts, FT3683_FREG_PARAM_UPDATE,
					FT3683_STATE_OK, FT3683_RETRY_DELAY_MS);
}

static int ft3683_start_scan(struct ft3683 *ts)
{
	int error = ft3683_write_reg(ts, FT3683_REG_WORKMODE, FT3683_SCAN_START);

	return error ?: ft3683_poll_reg(ts, FT3683_REG_WORKMODE,
					FT3683_WORKMODE_FACTORY,
					FT3683_RETRY_DELAY_MS);
}

static int ft3683_mapping(struct ft3683 *ts, enum ft3683_map map)
{
	u8 val;
	int error;

	error = ft3683_read_reg(ts, FT3683_FREG_NOMAPPING, &val);
	if (error || val == map)
		return error;

	error = ft3683_write_reg(ts, FT3683_FREG_NOMAPPING, map);
	msleep(FT3683_RETRY_DELAY_MS);
	return error;
}

/* Big-endian 16-bit values read in 32-byte chunks from one address. */
static int ft3683_read_words(struct ft3683 *ts, u8 addr, unsigned int count,
			     int *out, bool is_signed)
{
	u8 chunk[FT3683_TEST_CHUNK];
	unsigned int bytes = count * 2, off, i, n;
	int error;

	for (off = 0; off < bytes; off += n) {
		n = min(bytes - off, FT3683_TEST_CHUNK);
		error = ft3683_read(ts, addr, chunk, n);
		if (error)
			return error;

		for (i = 0; i + 1 < n; i += 2) {
			u16 v = get_unaligned_be16(&chunk[i]);

			out[(off + i) / 2] = is_signed ? (s16)v : v;
		}
	}

	return 0;
}

static int ft3683_get_rawdata(struct ft3683_test *t)
{
	struct ft3683 *ts = t->ts;
	int error;

	error = ft3683_enter_factory(ts);
	if (!error)
		error = ft3683_start_scan(ts);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_FREG_LINE_ADDR, FT3683_LINE_RAWDATA);
	if (!error)
		error = ft3683_read_words(ts, FT3683_FREG_RAWDATA_MC_SC,
					  t->tx * t->rx, t->data, true);
	return error;
}

static int ft3683_get_rawdata_frames(struct ft3683_test *t)
{
	int i, error = 0;

	/* Drop two frames for stable data, as stock does. */
	for (i = 0; i < 3 && !error; i++)
		error = ft3683_get_rawdata(t);

	return error;
}

static int ft3683_get_scap_cb(struct ft3683_test *t, enum ft3683_wp wp)
{
	struct ft3683 *ts = t->ts;
	unsigned int count = t->sc_tx + t->sc_rx, off, n, i;
	u8 chunk[FT3683_TEST_CHUNK];
	int error;

	error = ft3683_write_settle(ts, FT3683_FREG_MC_SC_MODE, wp);
	if (error)
		return error;

	for (off = 0; off < count * 2; off += n) {
		n = min(count * 2 - off, FT3683_TEST_CHUNK);
		error = ft3683_write_reg(ts, FT3683_FREG_CB_OFF, off & 0xff);
		if (!error)
			error = ft3683_write_reg(ts, FT3683_FREG_CB_OFF_H, off >> 8);
		if (!error)
			error = ft3683_read(ts, FT3683_FREG_CB_DATA, chunk, n);
		if (error)
			return error;

		for (i = 0; i + 1 < n; i += 2)
			t->data[(off + i) / 2] = get_unaligned_be16(&chunk[i]);
	}

	return 0;
}

static int ft3683_get_channels(struct ft3683_test *t)
{
	struct ft3683 *ts = t->ts;
	u8 tx, rx, sc_tx, sc_rx, pattern = 0;
	int error;

	error = ft3683_read_reg(ts, FT3683_FREG_CHX_NUM, &tx);
	if (!error)
		error = ft3683_read_reg(ts, FT3683_FREG_CHY_NUM, &rx);
	if (error)
		return error;
	if (!tx || !rx || tx > FT3683_TX_MAX || rx > FT3683_RX_MAX)
		return -EIO;

	sc_tx = tx;
	sc_rx = rx;
	ft3683_read_reg(ts, FT3683_FREG_PATTERN, &pattern);
	if (pattern == 1 &&
	    (ft3683_read_reg(ts, FT3683_FREG_CHX_NUM_NOMAP, &sc_tx) ||
	     ft3683_read_reg(ts, FT3683_FREG_CHY_NUM_NOMAP, &sc_rx) ||
	     sc_tx > FT3683_TX_MAX || sc_rx > FT3683_RX_MAX))
		return -EIO;

	t->tx = tx;
	t->rx = rx;
	t->sc_tx = sc_tx;
	t->sc_rx = sc_rx;
	return 0;
}

static bool ft3683_check_nodes(struct ft3683_test *t, const char *item,
			       unsigned int count)
{
	struct device *dev = &t->ts->spi->dev;
	bool pass = true;
	unsigned int i;

	for (i = 0; i < count; i++) {
		if (t->data[i] < t->min[i] || t->data[i] > t->max[i]) {
			dev_dbg(dev, "%s: node %u = %d, range [%d, %d]\n", item, i,
				t->data[i], t->min[i], t->max[i]);
			pass = false;
		}
	}

	return pass;
}

/* --- test items --- */

/* Stock: 0xad survives nothing but a hardware reset (ResetPinTest_RegAddr=173). */
static int ft3683_test_reset_pin(struct ft3683_test *t, bool *pass)
{
	struct ft3683 *ts = t->ts;
	u8 val, after;
	int error;

	error = ft3683_enter_work(ts);
	if (!error)
		error = ft3683_read_reg(ts, FT3683_FREG_RESET_TEST, &val);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_FREG_RESET_TEST, val + 1);
	if (error)
		return error;

	ft3683_hw_reset(ts, 50);
	error = ft3683_wait_ready(ts);
	if (!error)
		error = ft3683_read_reg(ts, FT3683_FREG_RESET_TEST, &after);
	if (error)
		return error;

	*pass = after != (u8)(val + 1);
	return 0;
}

struct ft3683_saved_reg {
	u8 reg;
	u8 val;
};

static int ft3683_save_regs(struct ft3683 *ts, struct ft3683_saved_reg *r, int n)
{
	int i, error;

	for (i = 0; i < n; i++) {
		error = ft3683_read_reg(ts, r[i].reg, &r[i].val);
		if (error)
			return error;
	}

	return 0;
}

static void ft3683_restore_regs(struct ft3683 *ts, const struct ft3683_saved_reg *r,
				int n)
{
	int i;

	for (i = 0; i < n; i++)
		ft3683_write_settle(ts, r[i].reg, r[i].val);
}

static int ft3683_test_rawdata(struct ft3683_test *t, bool *pass)
{
	struct ft3683 *ts = t->ts;
	struct ft3683_saved_reg saved[] = {
		{ FT3683_FREG_FRE_LIST }, { FT3683_FREG_DATA_SELECT },
	};
	int error;

	ft3683_node_limits(t, "RawData_Min_High_Tx", "RawData_Max_High_Tx",
			   ft3683_ini_int(t, "Basic_Threshold", "RawDataTest_High_Min", 3000),
			   ft3683_ini_int(t, "Basic_Threshold", "RawDataTest_High_Max", 30000));

	error = ft3683_enter_factory(ts);
	if (!error)
		error = ft3683_mapping(ts, FT3683_MAPPING);
	if (!error)
		error = ft3683_save_regs(ts, saved, ARRAY_SIZE(saved));
	if (error)
		return error;

	/* High frequency, raw (not differential) data. */
	error = ft3683_write_settle(ts, FT3683_FREG_FRE_LIST, 0x81);
	if (!error)
		error = ft3683_write_settle(ts, FT3683_FREG_DATA_SELECT, 0x00);
	if (!error)
		error = ft3683_get_rawdata_frames(t);
	if (!error)
		*pass = ft3683_check_nodes(t, "rawdata", t->tx * t->rx);

	ft3683_restore_regs(ts, saved, ARRAY_SIZE(saved));
	return error;
}

static int ft3683_test_panel_differ(struct ft3683_test *t, bool *pass)
{
	struct ft3683 *ts = t->ts;
	struct ft3683_saved_reg saved[] = {
		{ FT3683_FREG_FRE_LIST }, { FT3683_FREG_DATA_SELECT },
		{ FT3683_FREG_FIR }, { FT3683_FREG_NORMALIZE },
	};
	unsigned int i;
	int error;

	ft3683_node_limits(t, "Panel_Differ_Min_Tx", "Panel_Differ_Max_Tx",
			   ft3683_ini_int(t, "Basic_Threshold", "PanelDifferTest_Min", 300),
			   ft3683_ini_int(t, "Basic_Threshold", "PanelDifferTest_Max", 3000));

	error = ft3683_enter_factory(ts);
	if (!error)
		error = ft3683_mapping(ts, FT3683_MAPPING);
	if (!error)
		error = ft3683_save_regs(ts, saved, ARRAY_SIZE(saved));
	if (error)
		return error;

	/* 0x06/0xbd values: reference value 0, not confirmed in stock. */
	error = ft3683_write_settle(ts, FT3683_FREG_FRE_LIST, 0x81);
	if (!error)
		error = ft3683_write_settle(ts, FT3683_FREG_DATA_SELECT, 0x00);
	if (!error)
		error = ft3683_write_settle(ts, FT3683_FREG_FIR, 0x00);
	if (!error)
		error = ft3683_write_settle(ts, FT3683_FREG_NORMALIZE, 0x00);
	if (!error)
		error = ft3683_get_rawdata_frames(t);
	if (!error) {
		for (i = 0; i < t->tx * t->rx; i++)
			t->data[i] /= 10;
		*pass = ft3683_check_nodes(t, "panel differ", t->tx * t->rx);
	}

	ft3683_restore_regs(ts, saved, ARRAY_SIZE(saved));
	return error;
}

/* Waterproof channel-select bits (reference get_fw_wp). */
static bool ft3683_wp_checked(u8 wc_sel, enum ft3683_wp wp)
{
	return wp == FT3683_WP_ON ? !(wc_sel & 0x20) : !(wc_sel & 0x80);
}

static void ft3683_wp_channels(u8 wc_sel, enum ft3683_wp wp, bool *tx, bool *rx)
{
	if (wp == FT3683_WP_ON) {
		*tx = !(wc_sel & 0x40) || !(wc_sel & 0x04);
		*rx = !(wc_sel & 0x40) || (wc_sel & 0x04);
	} else {
		*tx = (wc_sel & 0x03) == 0x00 || (wc_sel & 0x03) == 0x02;
		*rx = (wc_sel & 0x03) == 0x01 || (wc_sel & 0x03) == 0x02;
	}
}

static bool ft3683_check_sc(struct ft3683_test *t, const char *item, u8 wc_sel,
			    enum ft3683_wp wp, int min, int max)
{
	unsigned int i, n = t->sc_rx + t->sc_tx;
	bool tx, rx;

	ft3683_wp_channels(wc_sel, wp, &tx, &rx);
	for (i = 0; i < n; i++) {
		bool is_rx = i < t->sc_rx;

		if ((is_rx && !rx) || (!is_rx && !tx)) {
			t->min[i] = INT_MIN;
			t->max[i] = INT_MAX;
		} else {
			t->min[i] = min;
			t->max[i] = max;
		}
	}

	return ft3683_check_nodes(t, item, n);
}

struct ft3683_scap_item {
	const char *name;
	const char *enable_key[2];	/* indexed by enum ft3683_wp */
	const char *min_key[2];
	const char *max_key[2];
	int (*acquire)(struct ft3683_test *t, enum ft3683_wp wp);
};

static int ft3683_acquire_scap_raw(struct ft3683_test *t, enum ft3683_wp wp)
{
	u8 line = wp == FT3683_WP_ON ? FT3683_LINE_SCAP_WP_ON : FT3683_LINE_SCAP_WP_OFF;
	int error;

	error = ft3683_write_reg(t->ts, FT3683_FREG_LINE_ADDR, line);
	return error ?: ft3683_read_words(t->ts, FT3683_FREG_RAWDATA_MC_SC,
					  t->sc_rx + t->sc_tx, t->data, true);
}

static const struct ft3683_scap_item ft3683_scap_cb = {
	.name = "scap cb",
	.enable_key = { "ScapCBTest_SetWaterproof_OFF", "ScapCBTest_SetWaterproof_ON" },
	.min_key = { "SCapCbTest_OFF_Min", "SCapCbTest_ON_Min" },
	.max_key = { "SCapCbTest_OFF_Max", "SCapCbTest_ON_Max" },
	.acquire = ft3683_get_scap_cb,
};

static const struct ft3683_scap_item ft3683_scap_raw = {
	.name = "scap rawdata",
	.enable_key = { "SCapRawDataTest_SetWaterproof_OFF", "SCapRawDataTest_SetWaterproof_ON" },
	.min_key = { "SCapRawDataTest_OFF_Min", "SCapRawDataTest_ON_Min" },
	.max_key = { "SCapRawDataTest_OFF_Max", "SCapRawDataTest_ON_Max" },
	.acquire = ft3683_acquire_scap_raw,
};

static int ft3683_test_scap(struct ft3683_test *t, const struct ft3683_scap_item *item,
			    bool *pass)
{
	struct ft3683 *ts = t->ts;
	static const enum ft3683_wp modes[] = { FT3683_WP_ON, FT3683_WP_OFF };
	u8 wc_sel, sc_mode;
	unsigned int i;
	int error;

	error = ft3683_enter_factory(ts);
	if (!error)
		error = ft3683_mapping(ts, FT3683_NO_MAPPING);
	if (!error)
		error = ft3683_read_reg(ts, FT3683_FREG_WC_SEL, &wc_sel);
	if (!error)
		error = ft3683_read_reg(ts, FT3683_FREG_MC_SC_MODE, &sc_mode);
	if (!error && item->acquire == ft3683_acquire_scap_raw)
		error = ft3683_start_scan(ts);
	if (error)
		return error;

	*pass = true;
	for (i = 0; i < ARRAY_SIZE(modes) && !error; i++) {
		enum ft3683_wp wp = modes[i];

		if (ft3683_ini_int(t, "Basic_Threshold", item->enable_key[wp], 0) != 1 ||
		    !ft3683_wp_checked(wc_sel, wp))
			continue;

		error = item->acquire(t, wp);
		if (!error)
			*pass &= ft3683_check_sc(t, item->name, wc_sel, wp,
						 ft3683_ini_int(t, "Basic_Threshold",
								item->min_key[wp], 0),
						 ft3683_ini_int(t, "Basic_Threshold",
								item->max_key[wp], 0));
	}

	ft3683_write_settle(ts, FT3683_FREG_MC_SC_MODE, sc_mode);
	return error;
}

/*
 * Stock ft5672_short_test: one channel-to-all ADC pass (mode 0x01), then
 * R = |(2005 * (adc * 25 / 2047) + 8020) / (172 - adc * 250 / 2047)|,
 * failing any channel below WeakShortTest_CG.
 */
static int ft3683_test_weak_short(struct ft3683_test *t, bool *pass)
{
	struct ft3683 *ts = t->ts;
	unsigned int i, n = t->sc_tx + t->sc_rx;
	int min_res = ft3683_ini_int(t, "Basic_Threshold", "WeakShortTest_CG", 800);
	int error;

	error = ft3683_enter_factory(ts);
	if (!error)
		error = ft3683_mapping(ts, FT3683_NO_MAPPING);
	if (!error)
		error = ft3683_write_reg(ts, FT3683_FREG_SHORT_STATE, 0x03);
	if (error)
		return error;
	msleep(50);

	error = ft3683_write_reg(ts, FT3683_FREG_SHORT_EN, FT3683_SHORT_MODE_CA);
	if (!error)
		error = ft3683_poll_reg(ts, FT3683_FREG_SHORT_STATE, FT3683_STATE_OK, 100);
	if (!error)
		error = ft3683_read_words(ts, FT3683_FREG_SHORT_DATA, n, t->data, true);
	if (error)
		return error;

	*pass = true;
	for (i = 0; i < n; i++) {
		int adc = t->data[i];
		int den = 172 - adc * 250 / 2047;
		int res = den ? abs((2005 * (adc * 25 / 2047) + 8020) / den) : 50000;

		if (res < min_res) {
			dev_dbg(&ts->spi->dev, "weak short: channel %u = %d\n", i, res);
			*pass = false;
		}
	}

	return 0;
}

struct ft3683_test_item {
	const char *key;
	int (*run)(struct ft3683_test *t, bool *pass);
};

static int ft3683_test_scap_cb(struct ft3683_test *t, bool *pass)
{
	return ft3683_test_scap(t, &ft3683_scap_cb, pass);
}

static int ft3683_test_scap_raw(struct ft3683_test *t, bool *pass)
{
	return ft3683_test_scap(t, &ft3683_scap_raw, pass);
}

/* NOISE_TEST has no entry: its stock sequence was not recoverable. */
static const struct ft3683_test_item ft3683_test_items[] = {
	{ "RESET_PIN_TEST", ft3683_test_reset_pin },
	{ "RAWDATA_TEST", ft3683_test_rawdata },
	{ "PANEL_DIFFER_TEST", ft3683_test_panel_differ },
	{ "SCAP_CB_TEST", ft3683_test_scap_cb },
	{ "SCAP_RAWDATA_TEST", ft3683_test_scap_raw },
	{ "WEAK_SHORT_CIRCUIT_TEST", ft3683_test_weak_short },
};

static ssize_t ft3683_run_items(struct ft3683_test *t, char *buf)
{
	bool all = true;
	ssize_t len = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ft3683_test_items); i++) {
		const struct ft3683_test_item *item = &ft3683_test_items[i];
		bool pass = false;
		int error;

		if (!ft3683_item_enabled(t, item->key))
			continue;

		error = item->run(t, &pass);
		if (error)
			dev_err(&t->ts->spi->dev, "%s: %d\n", item->key, error);

		pass &= !error;
		all &= pass;
		len += sysfs_emit_at(buf, len, "%s: %s\n", item->key,
				     pass ? "PASS" : "FAIL");
	}

	if (ft3683_item_enabled(t, "NOISE_TEST"))
		len += sysfs_emit_at(buf, len, "NOISE_TEST: NOT RUN\n");

	ft3683_enter_work(t->ts);
	len += sysfs_emit_at(buf, len, "RESULT: %s\n", all ? "PASS" : "FAIL");
	dev_info(&t->ts->spi->dev, "self-test %s\n", all ? "passed" : "failed");

	return len;
}

static ssize_t selftest_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct ft3683_test t = { .ts = dev_get_drvdata(dev) };
	const struct firmware *ini;
	size_t nodes;
	ssize_t ret = 0;
	int error;

	error = request_firmware(&ini, FT3683_TEST_INI, dev);
	if (error)
		return error;

	t.ini = (const char *)ini->data;
	t.ini_len = ini->size;

	error = ft3683_exclusive_begin(t.ts);
	if (error)
		goto out_release;

	error = ft3683_enter_factory(t.ts);
	if (!error)
		error = ft3683_get_channels(&t);
	if (error)
		goto out_end;

	nodes = max(t.tx * t.rx, t.sc_tx + t.sc_rx);
	t.data = kvcalloc(nodes, sizeof(int), GFP_KERNEL);
	t.min = kvcalloc(nodes, sizeof(int), GFP_KERNEL);
	t.max = kvcalloc(nodes, sizeof(int), GFP_KERNEL);
	if (t.data && t.min && t.max)
		ret = ft3683_run_items(&t, buf);
	else
		error = -ENOMEM;

	kvfree(t.data);
	kvfree(t.min);
	kvfree(t.max);
out_end:
	ft3683_exclusive_end(t.ts);
out_release:
	release_firmware(ini);
	return error ?: ret;
}
static DEVICE_ATTR_RO(selftest);

static struct attribute *ft3683_selftest_attrs[] = {
	&dev_attr_selftest.attr,
	NULL
};

const struct attribute_group ft3683_selftest_group = {
	.attrs = ft3683_selftest_attrs,
};
