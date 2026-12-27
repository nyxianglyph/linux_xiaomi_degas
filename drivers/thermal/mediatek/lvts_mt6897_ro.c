// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU and SoC temperatures of the MediaTek MT6897, read only.
 *
 * The preloader starts the LVTS controllers and arms their reset at 119 C.
 * lvts_thermal.c resets and programs the controllers, which would remove that
 * protection, so this driver reads the results and writes nothing.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/thermal.h>

#define LVTS_CTRL(n)		(0x100 * (n))
#define LVTS_MSR(n)		(0x090 + 4 * (n))
#define LVTS_MSR_RAW		GENMASK(15, 0)
/* The preloader sets these bits when it is done; Linux finds 0x777 */
#define LVTS_SPARE0		0x0f0
#define LVTS_SPARE0_READY	0x555

/* Sensors 0-15 are on MCU controllers 0-3, 16-23 on AP controllers 0-1 */
#define LVTS_SENSORS_PER_CTRL	4
#define LVTS_NUM_MCU_SENSORS	16
#define LVTS_NUM_SENSORS	24

/* One word for all sensors, then two sensors per word, the even one on top */
#define LVTS_CALIB_WORDS	(1 + LVTS_NUM_SENSORS / 2)
#define LVTS_CALIB_HT		BIT(31)
#define LVTS_CALIB_GOLDEN_HT	GENMASK(15, 8)
#define LVTS_CALIB_GOLDEN	GENMASK(7, 0)
#define LVTS_CALIB_EVEN		GENMASK(31, 16)
#define LVTS_CALIB_ODD		GENMASK(15, 0)

struct lvts_ro_sensor {
	void __iomem *msr;
	int coeff;
	int offset;
};

struct lvts_ro_zone {
	struct lvts_ro_sensor *sensors;
	unsigned long mask;
};

/* By thermal sensor ID; sensors 8, 11, 14 and 15 belong to the DSU */
static const u32 lvts_ro_zone_masks[] = {
	GENMASK(5, 4) | GENMASK(10, 9),		/* cpu0-3 */
	GENMASK(3, 0) | GENMASK(7, 6),		/* cpu4-6 */
	GENMASK(13, 12),			/* cpu7 */
	GENMASK(23, 16),			/* SoC */
};

static int lvts_ro_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct lvts_ro_zone *zone = thermal_zone_device_priv(tz);
	int max = THERMAL_TEMP_INVALID;
	unsigned int i;

	for_each_set_bit(i, &zone->mask, LVTS_NUM_SENSORS) {
		const struct lvts_ro_sensor *sensor = &zone->sensors[i];
		u32 raw = FIELD_GET(LVTS_MSR_RAW, readl(sensor->msr));

		if (raw)
			max = max_t(int, max, sensor->offset +
				    div_s64((s64)sensor->coeff << 14, raw));
	}

	if (max == THERMAL_TEMP_INVALID)
		return -ENODATA;

	*temp = max;

	return 0;
}

static const struct thermal_zone_device_ops lvts_ro_ops = {
	.get_temp = lvts_ro_get_temp,
};

static int lvts_ro_calibrate(struct device *dev, struct lvts_ro_sensor *sensors)
{
	struct nvmem_cell *cell;
	unsigned int i;
	size_t len;

	cell = devm_nvmem_cell_get(dev, "calibration");
	if (IS_ERR(cell))
		return dev_err_probe(dev, PTR_ERR(cell), "no calibration cell\n");

	u32 *calib __free(kfree) = nvmem_cell_read(cell, &len);
	if (IS_ERR(calib))
		return dev_err_probe(dev, PTR_ERR(calib), "failed to read the calibration\n");
	if (len < LVTS_CALIB_WORDS * sizeof(*calib))
		return dev_err_probe(dev, -EINVAL, "calibration too short\n");

	for (i = 0; i < LVTS_NUM_SENSORS; i++) {
		/* The CPU sensors of some chips are calibrated hot */
		bool ht = i < LVTS_NUM_MCU_SENSORS && (calib[0] & LVTS_CALIB_HT);
		u32 golden = ht ? FIELD_GET(LVTS_CALIB_GOLDEN_HT, calib[0]) :
				  FIELD_GET(LVTS_CALIB_GOLDEN, calib[0]);
		u32 word = calib[1 + i / 2];
		u32 count = i % 2 ? FIELD_GET(LVTS_CALIB_ODD, word) :
				    FIELD_GET(LVTS_CALIB_EVEN, word);

		if (!golden || !count)
			return dev_err_probe(dev, -EINVAL, "sensor %u is not calibrated\n", i);

		if (ht)
			sensors[i].coeff = 109280 + div_u64(170000ULL * count, 18302);
		else
			sensors[i].coeff = -55720 + (int)div_u64(280000ULL * count, 14698);
		sensors[i].offset = golden * 500 - sensors[i].coeff;
	}

	return 0;
}

static int lvts_ro_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	struct lvts_ro_sensor *sensors;
	struct lvts_ro_zone *zones;
	void __iomem *ap, *mcu;
	unsigned int i;
	int ret;

	ap = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ap))
		return PTR_ERR(ap);

	mcu = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(mcu))
		return PTR_ERR(mcu);

	sensors = devm_kcalloc(dev, LVTS_NUM_SENSORS, sizeof(*sensors), GFP_KERNEL);
	zones = devm_kcalloc(dev, ARRAY_SIZE(lvts_ro_zone_masks), sizeof(*zones), GFP_KERNEL);
	if (!sensors || !zones)
		return -ENOMEM;

	ret = lvts_ro_calibrate(dev, sensors);
	if (ret)
		return ret;

	for (i = 0; i < LVTS_NUM_SENSORS; i++) {
		void __iomem *ctrl = i < LVTS_NUM_MCU_SENSORS ?
			mcu + LVTS_CTRL(i / LVTS_SENSORS_PER_CTRL) :
			ap + LVTS_CTRL((i - LVTS_NUM_MCU_SENSORS) / LVTS_SENSORS_PER_CTRL);

		if (~readl(ctrl + LVTS_SPARE0) & LVTS_SPARE0_READY)
			return dev_err_probe(dev, -ENODEV,
					     "the preloader did not start sensor %u\n", i);

		sensors[i].msr = ctrl + LVTS_MSR(i % LVTS_SENSORS_PER_CTRL);
	}

	for (i = 0; i < ARRAY_SIZE(lvts_ro_zone_masks); i++) {
		zones[i].sensors = sensors;
		zones[i].mask = lvts_ro_zone_masks[i];

		tz = devm_thermal_of_zone_register(dev, i, &zones[i], &lvts_ro_ops);
		if (IS_ERR(tz))
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register zone %u\n", i);
	}

	return 0;
}

static const struct of_device_id lvts_ro_of_match[] = {
	{ .compatible = "mediatek,mt6897-lvts" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lvts_ro_of_match);

static struct platform_driver lvts_ro_driver = {
	.probe = lvts_ro_probe,
	.driver = {
		.name = "lvts-mt6897-ro",
		.of_match_table = lvts_ro_of_match,
	},
};
module_platform_driver(lvts_ro_driver);

MODULE_DESCRIPTION("Read-only LVTS temperature driver for MediaTek MT6897");
MODULE_LICENSE("GPL");
