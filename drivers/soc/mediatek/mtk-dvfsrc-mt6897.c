// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6897 DVFSRC start-up and DRAM floor.
 *
 * Unlike the older SoCs, the MT6897 DVFSRC stays idle until the secure
 * world is asked to initialise it and switch it to free run: requests in
 * SW_REQ are ignored and DRAM stays at the lowest OPP. That level cannot
 * feed the display while the GPU is busy; the OVL underflows and DSI locks
 * up. Stock does INIT from the DVFSRC driver and START from a separate
 * module, both through the VCOREFS SiP call.
 *
 * Until bandwidth requests are wired to the interconnect framework, this
 * holds a DRAM floor while the display is on and drops it while it is off.
 * Both levels can be changed at run time.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-dvfsrc-mt6897.h>

#define MTK_SIP_VCOREFS_CONTROL		0xc2000506
#define VCOREFS_CMD_INIT		0
#define VCOREFS_CMD_START		1

#define DVFSRC_SW_REQ			0x18
#define DVFSRC_SW_REQ_DRAM_LEVEL	GENMASK(15, 12)
#define DVFSRC_LEVEL			0x5f0

static void __iomem *dvfsrc_base;
static DEFINE_SPINLOCK(dvfsrc_lock);

/* 0 lets DRAM scale down to its lowest OPP; 15 asks for the highest. */
static unsigned int dram_floor = 15;	/* display on */
static unsigned int dram_idle;		/* display off */
static bool display_active = true;	/* LK hands over a lit panel */

static void dvfsrc_apply_floor(void)
{
	unsigned int level = display_active ? dram_floor : dram_idle;
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&dvfsrc_lock, flags);
	val = readl(dvfsrc_base + DVFSRC_SW_REQ);
	val &= ~DVFSRC_SW_REQ_DRAM_LEVEL;
	val |= FIELD_PREP(DVFSRC_SW_REQ_DRAM_LEVEL, level);
	writel(val, dvfsrc_base + DVFSRC_SW_REQ);
	spin_unlock_irqrestore(&dvfsrc_lock, flags);
}

static int dram_level_set(const char *val, const struct kernel_param *kp)
{
	unsigned int v;
	int ret;

	ret = kstrtouint(val, 0, &v);
	if (ret)
		return ret;
	if (v > FIELD_MAX(DVFSRC_SW_REQ_DRAM_LEVEL))
		return -EINVAL;

	*(unsigned int *)kp->arg = v;
	if (dvfsrc_base)
		dvfsrc_apply_floor();
	return 0;
}

static const struct kernel_param_ops dram_level_ops = {
	.set = dram_level_set,
	.get = param_get_uint,
};
module_param_cb(dram_floor, &dram_level_ops, &dram_floor, 0644);
MODULE_PARM_DESC(dram_floor, "DRAM level while the display is on (0-15)");
module_param_cb(dram_idle, &dram_level_ops, &dram_idle, 0644);
MODULE_PARM_DESC(dram_idle, "DRAM level while the display is off (0-15)");

/**
 * mtk_dvfsrc_mt6897_display_active() - follow the display power state
 * @active: the display is about to scan out / has stopped
 *
 * When the display comes on, wait until DVFSRC has reached the requested
 * level: the first frame must not be fetched at the idle DRAM OPP.
 */
int mtk_dvfsrc_mt6897_display_active(bool active)
{
	u32 val;

	display_active = active;
	if (!dvfsrc_base)
		return 0;

	dvfsrc_apply_floor();
	if (!active || dram_floor != FIELD_MAX(DVFSRC_SW_REQ_DRAM_LEVEL))
		return 0;

	/* LEVEL counts down; 0 is the highest OPP. */
	return readl_poll_timeout(dvfsrc_base + DVFSRC_LEVEL, val, !val,
				  50, 20000);
}
EXPORT_SYMBOL_GPL(mtk_dvfsrc_mt6897_display_active);

static int dvfsrc_sip(unsigned long cmd, unsigned long a2, unsigned long a3)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_VCOREFS_CONTROL, cmd, a2, a3, 0, 0, 0, 0, &res);
	return (long)res.a0 ? -EIO : 0;
}

static int mt6897_dvfsrc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 flag = 0, vmode = 0;
	int ret;

	dvfsrc_base = devm_platform_ioremap_resource_byname(pdev, "dvfsrc");
	if (IS_ERR(dvfsrc_base))
		return PTR_ERR(dvfsrc_base);

	/* Same optional knobs as the stock driver; degas has neither. */
	of_property_read_u32(dev->of_node, "mediatek,dvfsrc-flag", &flag);
	of_property_read_u32(dev->of_node, "mediatek,dvfsrc-vmode", &vmode);

	ret = dvfsrc_sip(VCOREFS_CMD_INIT, flag, vmode);
	if (ret)
		return dev_err_probe(dev, ret, "DVFSRC init call failed\n");
	ret = dvfsrc_sip(VCOREFS_CMD_START, 0, 0);
	if (ret)
		return dev_err_probe(dev, ret, "DVFSRC start call failed\n");

	dvfsrc_apply_floor();
	dev_info(dev, "running, DRAM floor %u, level 0x%x\n", dram_floor,
		 readl(dvfsrc_base + DVFSRC_LEVEL));
	return 0;
}

static const struct of_device_id mt6897_dvfsrc_of_match[] = {
	{ .compatible = "mediatek,mt6897-dvfsrc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6897_dvfsrc_of_match);

static struct platform_driver mt6897_dvfsrc_driver = {
	.probe = mt6897_dvfsrc_probe,
	.driver = {
		.name = "mtk-dvfsrc-mt6897",
		.of_match_table = mt6897_dvfsrc_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mt6897_dvfsrc_driver);

MODULE_DESCRIPTION("MediaTek MT6897 DVFSRC start-up and DRAM floor");
MODULE_LICENSE("GPL");
