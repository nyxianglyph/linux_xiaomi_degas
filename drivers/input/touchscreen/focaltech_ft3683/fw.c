// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech FT3683 SPI touchscreen driver - firmware version and flash update
 *
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd., all rights reserved.
 *
 * The FT3683 runs its application from on-chip flash behind a ROM
 * bootloader (boot id 0x36a3). The update sequence follows the stock
 * fts_ft5008_upgrade(): bootloader entry, app length (0x7a), upgrade mode
 * (0x09 = 0x0b), erase (0x61), 1 KiB program packets (0xab address, 0xbf
 * data, status 0x6a), and a CRC16 compare (0x64/0x65/0x66). Flash is only
 * written when DT sets "focaltech,fw-upgrade" or user space writes update_fw.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/kstrtox.h>
#include <linux/property.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include "ft3683.h"

#define FT3683_FW_VER_OFF		0x10e
#define FT3683_FW_MIN_LEN		0x120
#define FT3683_FW_MAX_LEN		0x40000

#define FT3683_REG_UPGRADE		0xfc
#define FT3683_CMD_START		0x55
#define FT3683_CMD_READ_ID		0x90
#define FT3683_CMD_RESET		0x07
#define FT3683_CMD_FLASH_MODE		0x09
#define FT3683_FLASH_MODE_UPGRADE	0x0b
#define FT3683_CMD_ERASE_APP		0x61
#define FT3683_CMD_ECC_INIT		0x64
#define FT3683_CMD_ECC_CAL		0x65
#define FT3683_CMD_ECC_READ		0x66
#define FT3683_CMD_FLASH_STATUS		0x6a
#define FT3683_CMD_APP_LEN		0x7a
#define FT3683_CMD_SET_WADDR		0xab
#define FT3683_CMD_WRITE		0xbf

#define FT3683_STATUS_ERASE_OK		0xf0aa
#define FT3683_STATUS_ECC_OK		0xf055
#define FT3683_STATUS_WRITE_OK		0x1000

#define FT3683_PACKET_LEN		1024
#define FT3683_UPGRADE_TRIES		2
#define FT3683_RECOVERY_TRIES		3

/* Raw boot-ROM frames sent by stock after a failed update (fts_ft5008_upgrade+0x9cc). */
static const u8 ft3683_recovery_unlock[] = { 0x70, 0x55, 0xaa };
static const u8 ft3683_recovery_regs[][11] = {
	{ 0x70, 0x07, 0xf8, 0x81, 0xca, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc7, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc6, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc2, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc0, 0x00, 0x00, 0x7f, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc1, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc8, 0x00, 0x00, 0xa5, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc8, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc8, 0x00, 0x00, 0x6a, 0x00, 0x00, 0x00 },
	{ 0x70, 0x07, 0xf8, 0x81, 0xc4, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00 },
};

static const u8 ft3683_recovery_commit[] = { 0x70, 0x06, 0xf9, 0x81, 0xc4, 0x00, 0x00 };
static const u8 ft3683_recovery_status[5] = { 0x71 };

struct ft3683_image {
	const u8 *data;
	u32 len;
	u8 version;
};

static int ft3683_parse_image(const struct firmware *fw, struct ft3683_image *img)
{
	if (fw->size < FT3683_FW_MIN_LEN || fw->size > FT3683_FW_MAX_LEN)
		return -EINVAL;

	if ((fw->data[FT3683_FW_VER_OFF] ^ fw->data[FT3683_FW_VER_OFF + 1]) != 0xff)
		return -EINVAL;

	img->data = fw->data;
	img->len = fw->size;
	img->version = fw->data[FT3683_FW_VER_OFF];
	return 0;
}

static void ft3683_put_be24(u32 val, u8 *buf)
{
	buf[0] = val >> 16;
	buf[1] = val >> 8;
	buf[2] = val;
}

static int ft3683_cmd(struct ft3683 *ts, u8 cmd)
{
	return ft3683_write(ts, cmd, NULL, 0);
}

/* Spec V1.0 boot entry: a bare 0x55, then the 2-byte id from 0x90. */
int ft3683_read_boot_id(struct ft3683 *ts, u8 id[2])
{
	int error;

	error = ft3683_cmd(ts, FT3683_CMD_START);
	if (error)
		return error;

	usleep_range(12000, 13000);

	return ft3683_read(ts, FT3683_CMD_READ_ID, id, 2);
}

static bool ft3683_in_bootloader(struct ft3683 *ts)
{
	u8 id[2];

	return !ft3683_read_boot_id(ts, id) &&
	       id[0] == FT3683_CHIP_ID_H && id[1] == FT3683_BOOT_ID_L;
}

static int ft3683_enter_bootloader(struct ft3683 *ts, bool app_running)
{
	int i, error;

	if (app_running) {
		error = ft3683_write_reg(ts, FT3683_REG_UPGRADE, 0xaa);
		if (error)
			return error;
		usleep_range(10000, 11000);

		error = ft3683_write_reg(ts, FT3683_REG_UPGRADE, 0x55);
		if (error)
			return error;
		msleep(80);
	}

	for (i = 0; i < 30; i++) {
		if (ft3683_in_bootloader(ts))
			return 0;
		msleep(20);
	}

	return -ETIMEDOUT;
}

static int ft3683_wait_flash_status(struct ft3683 *ts, u16 want,
				    unsigned int tries, unsigned int delay_ms)
{
	u8 val[2];

	while (tries--) {
		if (!ft3683_read(ts, FT3683_CMD_FLASH_STATUS, val, sizeof(val)) &&
		    get_unaligned_be16(val) == want)
			return 0;
		msleep(delay_ms);
	}

	return -ETIMEDOUT;
}

static int ft3683_erase(struct ft3683 *ts, u32 len)
{
	int error;

	error = ft3683_cmd(ts, FT3683_CMD_ERASE_APP);
	if (error)
		return error;

	msleep(6 * (len >> 8));

	return ft3683_wait_flash_status(ts, FT3683_STATUS_ERASE_OK, 50, 400);
}

static int ft3683_program(struct ft3683 *ts, const struct ft3683_image *img)
{
	u32 addr, chunk;
	u8 waddr[3];
	int error;

	for (addr = 0; addr < img->len; addr += chunk) {
		chunk = min(img->len - addr, FT3683_PACKET_LEN);

		ft3683_put_be24(addr, waddr);
		error = ft3683_write(ts, FT3683_CMD_SET_WADDR, waddr, sizeof(waddr));
		if (error)
			return error;

		error = ft3683_write(ts, FT3683_CMD_WRITE, img->data + addr, chunk);
		if (error)
			return error;

		usleep_range(8000, 9000);

		/* Stock ignores a status timeout here; the final CRC catches it. */
		ft3683_wait_flash_status(ts, FT3683_STATUS_WRITE_OK +
					 addr / FT3683_PACKET_LEN, 100, 1);
	}

	return 0;
}

static u16 ft3683_crc16_host(const u8 *buf, u32 len)
{
	u16 crc = 0;
	u32 i;
	int bit;

	for (i = 0; i + 1 < len; i += 2) {
		crc ^= get_unaligned_be16(&buf[i]);
		for (bit = 0; bit < 16; bit++)
			crc = crc & 1 ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}

	return crc;
}

static int ft3683_flash_crc(struct ft3683 *ts, u32 len, u16 *crc)
{
	u8 cmd[6];
	u8 val[2];
	int error;

	error = ft3683_cmd(ts, FT3683_CMD_ECC_INIT);
	if (error)
		return error;

	ft3683_put_be24(0, &cmd[0]);
	ft3683_put_be24(len, &cmd[3]);
	error = ft3683_write(ts, FT3683_CMD_ECC_CAL, cmd, sizeof(cmd));
	if (error)
		return error;

	msleep(len / 256);

	error = ft3683_wait_flash_status(ts, FT3683_STATUS_ECC_OK, 10, 50);
	if (error)
		return error;

	error = ft3683_read(ts, FT3683_CMD_ECC_READ, val, sizeof(val));
	if (error)
		return error;

	*crc = get_unaligned_be16(val);
	return 0;
}

static void ft3683_pulse_reset(struct ft3683 *ts)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
}

static bool ft3683_recovery_once(struct ft3683 *ts)
{
	u8 status[sizeof(ft3683_recovery_status)];
	unsigned int i;

	ft3683_pulse_reset(ts);
	usleep_range(2000, 2500);

	ft3683_raw_xfer(ts, ft3683_recovery_unlock, NULL,
			sizeof(ft3683_recovery_unlock));
	for (i = 0; i < ARRAY_SIZE(ft3683_recovery_regs); i++)
		ft3683_raw_xfer(ts, ft3683_recovery_regs[i], NULL,
				sizeof(ft3683_recovery_regs[i]));
	usleep_range(8000, 9000);

	ft3683_raw_xfer(ts, ft3683_recovery_commit, NULL,
			sizeof(ft3683_recovery_commit));
	if (ft3683_raw_xfer(ts, ft3683_recovery_status, status, sizeof(status)))
		return false;

	return status[1] == 0x50 && !status[2] && !status[3] && !status[4];
}

/* Bring a failed controller back to a bootable state (stock fw_reset path). */
static void ft3683_recover_flash(struct ft3683 *ts)
{
	int i;

	for (i = 0; i < FT3683_RECOVERY_TRIES; i++) {
		if (ft3683_recovery_once(ts)) {
			ft3683_pulse_reset(ts);
			msleep(100);
			return;
		}
	}

	dev_err(&ts->spi->dev, "flash recovery sequence failed\n");
}

static int ft3683_flash_once(struct ft3683 *ts, const struct ft3683_image *img,
			     bool app_running)
{
	u8 len24[3];
	u8 mode = FT3683_FLASH_MODE_UPGRADE;
	u16 crc;
	int error;

	error = ft3683_enter_bootloader(ts, app_running);
	if (error)
		return error;

	ft3683_put_be24(img->len, len24);
	error = ft3683_write(ts, FT3683_CMD_APP_LEN, len24, sizeof(len24));
	if (!error)
		error = ft3683_write(ts, FT3683_CMD_FLASH_MODE, &mode, 1);
	if (!error)
		error = ft3683_erase(ts, img->len);
	if (!error)
		error = ft3683_program(ts, img);
	if (!error)
		error = ft3683_flash_crc(ts, img->len, &crc);
	if (!error && crc != ft3683_crc16_host(img->data, img->len))
		error = -EBADMSG;
	if (error)
		return error;

	error = ft3683_cmd(ts, FT3683_CMD_RESET);
	msleep(80 + 200);

	return error;
}

static int ft3683_flash(struct ft3683 *ts, const struct ft3683_image *img,
			bool app_running)
{
	struct device *dev = &ts->spi->dev;
	int i, error = -EIO;

	dev_info(dev, "updating flash firmware to %#04x (%u bytes)\n",
		 img->version, img->len);

	for (i = 0; i < FT3683_UPGRADE_TRIES; i++) {
		error = ft3683_flash_once(ts, img, app_running);
		if (!error) {
			dev_info(dev, "flash firmware update done\n");
			return 0;
		}

		dev_err(dev, "flash update attempt %d failed: %d\n", i + 1, error);
		ft3683_recover_flash(ts);
		app_running = false;
	}

	return error;
}

static int ft3683_request_image(struct ft3683 *ts, const struct firmware **fw,
				struct ft3683_image *img)
{
	struct device *dev = &ts->spi->dev;
	int error;

	error = firmware_request_nowarn(fw, ts->fw_name, dev);
	if (error)
		return error;

	error = ft3683_parse_image(*fw, img);
	if (error) {
		dev_err(dev, "%s: invalid firmware image\n", ts->fw_name);
		release_firmware(*fw);
	}

	return error;
}

/*
 * Called from probe before the IRQ exists. Returns 0 once the application
 * runs, -ENODEV if it does not and no update was allowed or possible.
 */
int ft3683_fw_probe(struct ft3683 *ts, bool app_running)
{
	struct device *dev = &ts->spi->dev;
	bool allow = device_property_read_bool(dev, "focaltech,fw-upgrade");
	const struct firmware *fw;
	struct ft3683_image img;
	u8 ver = 0;
	int error;

	if (app_running && ft3683_read_reg(ts, FT3683_REG_FW_VER, &ver))
		dev_warn(dev, "failed to read firmware version\n");

	error = ft3683_request_image(ts, &fw, &img);
	if (error) {
		dev_info(dev, "firmware %#04x, %s not usable: %d\n",
			 ver, ts->fw_name, error);
		return app_running ? 0 : -ENODEV;
	}

	if (app_running && img.version == ver) {
		dev_dbg(dev, "firmware %#04x matches %s\n", ver, ts->fw_name);
	} else if (!allow) {
		dev_warn(dev, "flash firmware %#04x, %s is %#04x; set focaltech,fw-upgrade or write update_fw to flash it\n",
			 ver, ts->fw_name, img.version);
	} else {
		ft3683_flash(ts, &img, app_running);
		ft3683_hw_reset(ts, 200);
		app_running = !ft3683_wait_ready(ts);
	}

	release_firmware(fw);

	if (!app_running && ft3683_in_bootloader(ts))
		dev_err(dev, "controller stuck in bootloader, flash firmware invalid\n");

	return app_running ? 0 : -ENODEV;
}

static ssize_t fw_version_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	u8 ver;
	int error;

	error = ft3683_read_reg(ts, FT3683_REG_FW_VER, &ver);
	if (error)
		return error;

	return sysfs_emit(buf, "0x%02x\n", ver);
}
static DEVICE_ATTR_RO(fw_version);

/* "1": update when the image version differs, "2": always rewrite flash. */
static ssize_t update_fw_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ft3683 *ts = dev_get_drvdata(dev);
	const struct firmware *fw;
	struct ft3683_image img;
	unsigned int mode;
	u8 ver = 0;
	int error;

	error = kstrtouint(buf, 0, &mode);
	if (error)
		return error;
	if (mode != 1 && mode != 2)
		return -EINVAL;

	error = ft3683_request_image(ts, &fw, &img);
	if (error)
		return error;

	error = ft3683_exclusive_begin(ts);
	if (error)
		goto out_release;

	ft3683_read_reg(ts, FT3683_REG_FW_VER, &ver);
	if (mode == 2 || ver != img.version)
		error = ft3683_flash(ts, &img, true);

	ft3683_exclusive_end(ts);

out_release:
	release_firmware(fw);
	return error ?: count;
}
static DEVICE_ATTR_WO(update_fw);

static struct attribute *ft3683_fw_attrs[] = {
	&dev_attr_fw_version.attr,
	&dev_attr_update_fw.attr,
	NULL
};

const struct attribute_group ft3683_fw_group = {
	.attrs = ft3683_fw_attrs,
};
