// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

/* GDMA solution */

#ifndef BEIF_PLAT_H
#define BEIF_PLAT_H

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/spinlock_types.h>
#include <uapi/linux/sched/types.h>

#define EMI_READ32(addr) (readl(addr))
#define EMI_WRITE32(addr, data) (writel(data, addr))


void beif_get_local_time(u64 *sec, unsigned long *nsec);
#endif

