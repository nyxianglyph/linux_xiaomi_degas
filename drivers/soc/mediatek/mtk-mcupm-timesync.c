// SPDX-License-Identifier: GPL-2.0-only
/*
 * Gives the MCUPM of the MT6897 the time.
 *
 * The MCUPM powers idle CPUs down and up again. It refuses to do so until
 * the kernel has told it the architected counter and the matching time.
 * Based on mcupm_timesync.c by MediaTek.
 */
#include <clocksource/arm_arch_timer.h>
#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/sched/clock.h>

#define MBOX_STRIDE		0xa0
#define MBOX_MCDI		(3 * MBOX_STRIDE)
#define MBOX_SUSPEND		(4 * MBOX_STRIDE)

#define MCDI_STATE		(MBOX_MCDI + 0x20)
#define MCDI_READY		(MBOX_MCDI + 0x40)
#define MCDI_READY_MAGIC	0xa5a55a5a

#define TICK_H			(MBOX_SUSPEND + 0x30)
#define TICK_L			(MBOX_SUSPEND + 0x34)
#define TIME_H			(MBOX_SUSPEND + 0x38)
#define TIME_L			(MBOX_SUSPEND + 0x3c)
#define HEADER_FREEZE		BIT(31)
#define HEADER_VERSION		GENMASK(30, 28)
#define HEADER_VALUE		GENMASK(27, 0)

struct mcupm_timesync {
	void __iomem *mbox;
	void __iomem *send;
};

static ssize_t mcdi_ready_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mcupm_timesync *ts = dev_get_drvdata(dev);
	u32 state = readl(ts->mbox + MCDI_STATE);

	return sysfs_emit(buf, "%u\n", (state == 2 || state == 3) &&
			  readl(ts->mbox + MCDI_READY) == MCDI_READY_MAGIC);
}
static DEVICE_ATTR_RO(mcdi_ready);

static struct attribute *mcupm_timesync_attrs[] = {
	&dev_attr_mcdi_ready.attr,
	NULL
};
ATTRIBUTE_GROUPS(mcupm_timesync);

static int mcupm_timesync_write(struct mcupm_timesync *ts, bool freeze)
{
	unsigned long flags;
	u32 header, time_h;
	u64 tick, ns;

	if (readl(ts->send) & BIT(4))
		return -EBUSY;

	/* The reader takes the values once both headers have the new version */
	header = readl(ts->mbox + TIME_H);
	header = FIELD_PREP(HEADER_VERSION, FIELD_GET(HEADER_VERSION, header) + 1);
	if (freeze)
		header |= HEADER_FREEZE;

	local_irq_save(flags);
	tick = arch_timer_read_counter();
	ns = sched_clock();
	time_h = header | (upper_32_bits(ns) & HEADER_VALUE);
	writel(header | (upper_32_bits(tick) & HEADER_VALUE), ts->mbox + TICK_H);
	mb(); /* the old version is invalid before its values change */
	writel(lower_32_bits(tick), ts->mbox + TICK_L);
	writel(lower_32_bits(ns), ts->mbox + TIME_L);
	mb(); /* the values are complete before the version is */
	writel(time_h, ts->mbox + TIME_H);
	mb(); /* the write has arrived before it is read back */
	local_irq_restore(flags);

	return readl(ts->mbox + TIME_H) == time_h ? 0 : -EIO;
}

static int mcupm_timesync_suspend(struct device *dev)
{
	return mcupm_timesync_write(dev_get_drvdata(dev), true);
}

static int mcupm_timesync_resume(struct device *dev)
{
	return mcupm_timesync_write(dev_get_drvdata(dev), false);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mcupm_timesync_pm, mcupm_timesync_suspend,
				mcupm_timesync_resume);

static int mcupm_timesync_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mcupm_timesync *ts;
	u32 state;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(ts->mbox))
		return PTR_ERR(ts->mbox);
	ts->send = devm_platform_ioremap_resource_byname(pdev, "send");
	if (IS_ERR(ts->send))
		return PTR_ERR(ts->send);

	state = readl(ts->mbox + MCDI_STATE);
	if (state < 1 || state > 3)
		return dev_err_probe(dev, -ENODEV, "unexpected MCDI state %#x\n", state);

	platform_set_drvdata(pdev, ts);
	ret = mcupm_timesync_write(ts, false);
	if (ret)
		return dev_err_probe(dev, ret, "MCUPM did not take the time\n");

	return 0;
}

static const struct of_device_id mcupm_timesync_of_match[] = {
	{ .compatible = "mediatek,mt6897-mcupm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mcupm_timesync_of_match);

static struct platform_driver mcupm_timesync_driver = {
	.driver = {
		.name = "mtk-mcupm-timesync",
		.of_match_table = mcupm_timesync_of_match,
		.dev_groups = mcupm_timesync_groups,
		.pm = pm_sleep_ptr(&mcupm_timesync_pm),
	},
	.probe = mcupm_timesync_probe,
};
module_platform_driver(mcupm_timesync_driver);

MODULE_DESCRIPTION("MediaTek MT6897 MCUPM time synchronisation");
MODULE_LICENSE("GPL");
