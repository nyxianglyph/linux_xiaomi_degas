/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MTK_DVFSRC_MT6897_H
#define __SOC_MTK_DVFSRC_MT6897_H

#include <linux/errno.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_MTK_DVFSRC_MT6897)
int mtk_dvfsrc_mt6897_display_active(bool active);
#else
static inline int mtk_dvfsrc_mt6897_display_active(bool active) { return 0; }
#endif

#endif
