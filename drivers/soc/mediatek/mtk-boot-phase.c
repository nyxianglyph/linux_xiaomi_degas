// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tells the MediaTek preloader that the system came up.
 *
 * A PMIC register keeps how far the current boot got (bits 3:0) and how far
 * the previous one got (bits 7:4). The preloader treats a previous boot that
 * never reported the last phase as failed and saves its log.
 */
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define BOOT_PHASE_CURRENT	GENMASK(3, 0)
#define BOOT_PHASE_SYSTEM_UP	4

static int mtk_boot_phase_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regmap *regmap;
	u32 reg;
	int ret;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return -ENODEV;

	ret = device_property_read_u32(dev, "reg", &reg);
	if (ret)
		return ret;

	return regmap_update_bits(regmap, reg, BOOT_PHASE_CURRENT,
				  BOOT_PHASE_SYSTEM_UP);
}

static const struct of_device_id mtk_boot_phase_of_match[] = {
	{ .compatible = "mediatek,mt6363-boot-phase" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_boot_phase_of_match);

static struct platform_driver mtk_boot_phase_driver = {
	.driver = {
		.name = "mtk-boot-phase",
		.of_match_table = mtk_boot_phase_of_match,
	},
	.probe = mtk_boot_phase_probe,
};
module_platform_driver(mtk_boot_phase_driver);

MODULE_DESCRIPTION("MediaTek boot phase report for LK");
MODULE_LICENSE("GPL");
