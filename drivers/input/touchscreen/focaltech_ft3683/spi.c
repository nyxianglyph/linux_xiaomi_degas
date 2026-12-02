// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech FT3683 SPI touchscreen driver - SPI transport
 *
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd., all rights reserved.
 *
 * Frame: addr, ctrl, len_hi, len_lo, 3 dummy bytes, data, and for reads a
 * CRC16 (reflected 0x8408, init 0xffff, LE) over the data.
 */

#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "ft3683.h"

#define FT3683_CTRL_WRITE		0x00
#define FT3683_CTRL_READ		0xa0	/* read | data CRC enable */
#define FT3683_HDR_LEN			4
#define FT3683_DUMMY_LEN		3
#define FT3683_DATA_OFF			(FT3683_HDR_LEN + FT3683_DUMMY_LEN)
#define FT3683_STATUS_ERR		0xa0	/* error bits in rx header byte 3 */
#define FT3683_RETRIES			3
#define FT3683_CS_HIGH_US		150

static int ft3683_xfer(struct ft3683 *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx_buf,
		.rx_buf = ts->rx_buf,
		.len = len,
	};
	int error;

	error = spi_sync_transfer(ts->spi, &xfer, 1);
	fsleep(FT3683_CS_HIGH_US);

	return error;
}

static void ft3683_put_header(struct ft3683 *ts, u8 addr, u8 ctrl, size_t len)
{
	ts->tx_buf[0] = addr;
	ts->tx_buf[1] = ctrl;
	put_unaligned_be16(len, &ts->tx_buf[2]);
}

int ft3683_write(struct ft3683 *ts, u8 addr, const void *data, size_t len)
{
	size_t xlen = FT3683_HDR_LEN + (len ? FT3683_DUMMY_LEN + len : 0);
	int i, error = -EIO;

	if (len > FT3683_MAX_PAYLOAD)
		return -EINVAL;

	guard(mutex)(&ts->bus_lock);

	memset(ts->tx_buf, 0, xlen);
	ft3683_put_header(ts, addr, FT3683_CTRL_WRITE, len);
	memcpy(&ts->tx_buf[FT3683_DATA_OFF], data, len);

	for (i = 0; i < FT3683_RETRIES; i++) {
		error = ft3683_xfer(ts, xlen);
		if (error)
			continue;
		if (ts->rx_buf[3] & FT3683_STATUS_ERR) {
			error = -EIO;
			continue;
		}
		return 0;
	}

	return error;
}

int ft3683_read(struct ft3683 *ts, u8 addr, void *data, size_t len)
{
	size_t xlen = FT3683_DATA_OFF + len + 2;
	const u8 *payload = &ts->rx_buf[FT3683_DATA_OFF];
	int i, error = -EIO;

	if (!len || len > FT3683_MAX_PAYLOAD)
		return -EINVAL;

	guard(mutex)(&ts->bus_lock);

	memset(ts->tx_buf, 0, xlen);
	ft3683_put_header(ts, addr, FT3683_CTRL_READ, len);

	for (i = 0; i < FT3683_RETRIES; i++) {
		error = ft3683_xfer(ts, xlen);
		if (error)
			continue;
		if (ts->rx_buf[3] & FT3683_STATUS_ERR) {
			error = -EIO;
			continue;
		}
		if (crc_ccitt(0xffff, payload, len) !=
		    get_unaligned_le16(payload + len)) {
			error = -EBADMSG;
			continue;
		}
		memcpy(data, payload, len);
		return 0;
	}

	return error;
}

int ft3683_read_reg(struct ft3683 *ts, u8 reg, u8 *val)
{
	return ft3683_read(ts, reg, val, 1);
}

int ft3683_write_reg(struct ft3683 *ts, u8 reg, u8 val)
{
	return ft3683_write(ts, reg, &val, 1);
}

/* Unframed full-duplex transfer, used by the flash recovery sequence. */
int ft3683_raw_xfer(struct ft3683 *ts, const u8 *tx, u8 *rx, size_t len)
{
	int error;

	if (len > FT3683_XFER_MAX)
		return -EINVAL;

	guard(mutex)(&ts->bus_lock);

	memcpy(ts->tx_buf, tx, len);
	error = ft3683_xfer(ts, len);
	if (!error && rx)
		memcpy(rx, ts->rx_buf, len);

	return error;
}
