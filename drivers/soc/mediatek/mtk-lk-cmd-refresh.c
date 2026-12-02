// SPDX-License-Identifier: GPL-2.0-only
/*
 * Keep a bootloader-initialised DSI command mode panel showing a
 * simple-framebuffer until a real display driver exists.
 *
 * LK leaves the whole pipe configured: both OVLs scan its framebuffer, DSC and
 * DSI are set up and the panel is lit. A command mode panel only refreshes its
 * own RAM when the host sends a frame, so this re-arms the display mutexes and
 * starts DSI periodically. Nothing else is reprogrammed, except that the OVLs
 * are reduced to their first layer without pixel alpha, which is what
 * simplefb draws into.
 */
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#define DSI_START		0x00
#define DSI_INTSTA		0x0c
#define DSI_BUSY		BIT(31)

#define MUTEX_EN0		0x20

#define OVL_SRC_CON		0x2c
#define OVL_L0_EN		BIT(0)
#define OVL_L0_CON		0x30
#define OVL_CON_ALPHA_EN	BIT(8)

/* A frame still in flight is skipped. 16 ms froze degas hard during boot; 33 ms is stable. */
static unsigned int period_ms = 33;
module_param(period_ms, uint, 0644);
MODULE_PARM_DESC(period_ms, "refresh period in ms (min 8)");

static const char * const mutex_names[] = {
	"mutex-disp0", "mutex-disp1", "mutex-ovl0", "mutex-ovl1",
};

static const char * const ovl_names[] = { "ovl0", "ovl1" };

struct lk_refresh {
	void __iomem *dsi;
	void __iomem *mutex[ARRAY_SIZE(mutex_names)];
	struct delayed_work work;
};

static void lk_refresh_work(struct work_struct *work)
{
	struct lk_refresh *lr = container_of(to_delayed_work(work),
					     struct lk_refresh, work);
	int i;

	if (!(readl(lr->dsi + DSI_INTSTA) & DSI_BUSY)) {
		writel(0, lr->dsi + DSI_INTSTA);
		for (i = 0; i < ARRAY_SIZE(lr->mutex); i++)
			writel(1, lr->mutex[i] + MUTEX_EN0);
		writel(0, lr->dsi + DSI_START);
		writel(1, lr->dsi + DSI_START);
	}

	schedule_delayed_work(&lr->work, msecs_to_jiffies(max(READ_ONCE(period_ms), 8U)));
}

static int lk_refresh_probe(struct platform_device *pdev)
{
	struct lk_refresh *lr;
	void __iomem *ovl;
	int i;

	lr = devm_kzalloc(&pdev->dev, sizeof(*lr), GFP_KERNEL);
	if (!lr)
		return -ENOMEM;

	lr->dsi = devm_platform_ioremap_resource_byname(pdev, "dsi");
	if (IS_ERR(lr->dsi))
		return PTR_ERR(lr->dsi);

	for (i = 0; i < ARRAY_SIZE(mutex_names); i++) {
		lr->mutex[i] = devm_platform_ioremap_resource_byname(pdev, mutex_names[i]);
		if (IS_ERR(lr->mutex[i]))
			return PTR_ERR(lr->mutex[i]);
	}

	for (i = 0; i < ARRAY_SIZE(ovl_names); i++) {
		ovl = devm_platform_ioremap_resource_byname(pdev, ovl_names[i]);
		if (IS_ERR(ovl))
			return PTR_ERR(ovl);
		writel(OVL_L0_EN, ovl + OVL_SRC_CON);
		writel(readl(ovl + OVL_L0_CON) & ~OVL_CON_ALPHA_EN, ovl + OVL_L0_CON);
	}

	INIT_DELAYED_WORK(&lr->work, lk_refresh_work);
	platform_set_drvdata(pdev, lr);
	schedule_delayed_work(&lr->work, 0);
	dev_info(&pdev->dev, "refreshing the bootloader display every %d ms\n",
		 period_ms);

	return 0;
}

static void lk_refresh_remove(struct platform_device *pdev)
{
	struct lk_refresh *lr = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&lr->work);
}

static const struct of_device_id lk_refresh_of_match[] = {
	{ .compatible = "mediatek,mt6897-lk-cmd-refresh" },
	{ }
};
MODULE_DEVICE_TABLE(of, lk_refresh_of_match);

static struct platform_driver lk_refresh_driver = {
	.probe = lk_refresh_probe,
	.remove = lk_refresh_remove,
	.driver = {
		.name = "mtk-lk-cmd-refresh",
		.of_match_table = lk_refresh_of_match,
	},
};
module_platform_driver(lk_refresh_driver);

MODULE_DESCRIPTION("Refresh a bootloader-configured MediaTek DSI command mode display");
MODULE_LICENSE("GPL");
