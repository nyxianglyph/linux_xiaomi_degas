// SPDX-License-Identifier: GPL-2.0-only
/*
 * SouthChip SC8541 2:1 charge-pump driver (mainline port, monitor only)
 *
 * Register map, init sequence and ADC scaling are reconstructed from the
 * GPL-2.0 SouthChip vendor module (sc8541_charger.ko, Xiaomi 14T "degas").
 * This stage probes the part, applies the protection setup of the stock
 * sc8541_init_device(), keeps the pump disabled (CHG_EN = 0) and exposes the
 * ADC through a read-only power_supply.  No IRQ, no charger_class ops.
 *
 * Device tree (all u32, optional; values are raw register field codes,
 * exactly what the stock driver writes; an absent property leaves the
 * post-reset default).  Each property is looked up as "southchip,<name>"
 * first and as the stock "sc,sc8541,<name>" second:
 *
 *   vbat-ovp-dis vbat-ovp vbat-ovp-alm-dis vbat-ovp-alm
 *   ibat-ocp-dis ibat-ocp ibat-ocp-alm-dis ibat-ocp-alm
 *   ibus-ucp-dis vbus-in-range-dis vbus-pd-en vbus-ovp
 *   vbus-ovp-alm-dis vbus-ovp-alm ibus-ocp-dis ibus-ocp
 *   tshut-dis tsbus-flt-dis tsbat-flt-dis tdie-alm tsbus-flt tsbat-flt
 *   vac1-ovp vac2-ovp vac1-pd-en vac2-pd-en fsw-set
 *   wd-timeout wd-timeout-dis ibat-sns-r ss-timeout ibus-ucp-fall-dg
 *   vout-ovp-dis vout-ovp pmid2out-uvp pmid2out-ovp
 *
 * Original driver: South Chip <Aiden-yu@HUAQIN.com>
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

#define SC8541_DEVICE_ID	0x41

/* 16-bit big-endian ADC result registers (0x25 + 2 * channel) */
#define SC8541_REG_IBUS_ADC	0x25
#define SC8541_REG_VBUS_ADC	0x27
#define SC8541_REG_VBAT_ADC	0x2f
#define SC8541_REG_TDIE_ADC	0x37

enum sc8541_role {
	SC8541_ROLE_MASTER = 1,		/* stock sc8541_mode_data[1] */
	SC8541_ROLE_SLAVE = 2,		/* stock sc8541_mode_data[2] */
};

/* Field indices match the stock sc8541_reg_fields[] order. */
enum sc8541_fields {
	F_VBAT_OVP_DIS, F_VBAT_OVP, F_VBAT_OVP_ALM_DIS, F_VBAT_OVP_ALM,
	F_IBAT_OCP_DIS, F_IBAT_OCP, F_IBAT_OCP_ALM_DIS, F_IBAT_OCP_ALM,
	F_IBUS_UCP_DIS, F_VBUS_IN_RANGE_DIS, F_VBUS_PD_EN, F_VBUS_OVP,
	F_VBUS_OVP_ALM_DIS, F_VBUS_OVP_ALM, F_IBUS_OCP_DIS, F_IBUS_OCP,
	F_TSHUT_DIS, F_TSBUS_FLT_DIS, F_TSBAT_FLT_DIS, F_TDIE_ALM,
	F_TSBUS_FLT, F_TSBAT_FLT, F_VAC1_OVP, F_VAC2_OVP,
	F_VAC1_PD_EN, F_VAC2_PD_EN,
	F_REG_RST, F_REG0F_B5, F_CHG_EN, F_OP_MODE, F_REG0F_B1, F_REG0F_B0,
	F_FSW_SET, F_WD_TIMEOUT, F_WD_TIMEOUT_DIS,
	F_IBAT_SNS_R, F_SS_TIMEOUT, F_IBUS_UCP_FALL_DG,
	F_VOUT_OVP_DIS, F_VOUT_OVP, F_REG12_B1_0,
	F_CP_SWITCHING, F_REG17_B4, F_REG17_B3,
	F_DEVICE_ID, F_ADC_EN, F_REG23_B6,
	F_ACDRV_MANUAL_EN, F_ACDRV1_EN, F_ACDRV2_EN,
	F_PMID2OUT_UVP, F_PMID2OUT_OVP, F_REG42_B1, F_REG42_B0,
	F_MAX_FIELDS,
};

static const struct reg_field sc8541_reg_fields[F_MAX_FIELDS] = {
	[F_VBAT_OVP_DIS]	= REG_FIELD(0x00, 7, 7),
	[F_VBAT_OVP]		= REG_FIELD(0x00, 0, 6),
	[F_VBAT_OVP_ALM_DIS]	= REG_FIELD(0x01, 7, 7),
	[F_VBAT_OVP_ALM]	= REG_FIELD(0x01, 0, 6),
	[F_IBAT_OCP_DIS]	= REG_FIELD(0x02, 7, 7),
	[F_IBAT_OCP]		= REG_FIELD(0x02, 0, 6),
	[F_IBAT_OCP_ALM_DIS]	= REG_FIELD(0x03, 7, 7),
	[F_IBAT_OCP_ALM]	= REG_FIELD(0x03, 0, 6),
	[F_IBUS_UCP_DIS]	= REG_FIELD(0x05, 7, 7),
	[F_VBUS_IN_RANGE_DIS]	= REG_FIELD(0x05, 2, 2),
	[F_VBUS_PD_EN]		= REG_FIELD(0x06, 7, 7),
	[F_VBUS_OVP]		= REG_FIELD(0x06, 0, 6),
	[F_VBUS_OVP_ALM_DIS]	= REG_FIELD(0x07, 7, 7),
	[F_VBUS_OVP_ALM]	= REG_FIELD(0x07, 0, 6),
	[F_IBUS_OCP_DIS]	= REG_FIELD(0x08, 7, 7),
	[F_IBUS_OCP]		= REG_FIELD(0x08, 0, 4),
	[F_TSHUT_DIS]		= REG_FIELD(0x0a, 7, 7),
	[F_TSBUS_FLT_DIS]	= REG_FIELD(0x0a, 3, 3),
	[F_TSBAT_FLT_DIS]	= REG_FIELD(0x0a, 2, 2),
	[F_TDIE_ALM]		= REG_FIELD(0x0b, 0, 7),
	[F_TSBUS_FLT]		= REG_FIELD(0x0c, 0, 7),
	[F_TSBAT_FLT]		= REG_FIELD(0x0d, 0, 7),
	[F_VAC1_OVP]		= REG_FIELD(0x0e, 5, 7),
	[F_VAC2_OVP]		= REG_FIELD(0x0e, 2, 4),
	[F_VAC1_PD_EN]		= REG_FIELD(0x0e, 1, 1),
	[F_VAC2_PD_EN]		= REG_FIELD(0x0e, 0, 0),
	[F_REG_RST]		= REG_FIELD(0x0f, 7, 7),
	[F_REG0F_B5]		= REG_FIELD(0x0f, 5, 5),
	[F_CHG_EN]		= REG_FIELD(0x0f, 4, 4),
	[F_OP_MODE]		= REG_FIELD(0x0f, 3, 3),
	[F_REG0F_B1]		= REG_FIELD(0x0f, 1, 1),
	[F_REG0F_B0]		= REG_FIELD(0x0f, 0, 0),
	[F_FSW_SET]		= REG_FIELD(0x10, 5, 7),
	[F_WD_TIMEOUT]		= REG_FIELD(0x10, 3, 4),
	[F_WD_TIMEOUT_DIS]	= REG_FIELD(0x10, 2, 2),
	[F_IBAT_SNS_R]		= REG_FIELD(0x11, 7, 7),
	[F_SS_TIMEOUT]		= REG_FIELD(0x11, 4, 6),
	[F_IBUS_UCP_FALL_DG]	= REG_FIELD(0x11, 2, 3),
	[F_VOUT_OVP_DIS]	= REG_FIELD(0x12, 7, 7),
	[F_VOUT_OVP]		= REG_FIELD(0x12, 5, 6),
	[F_REG12_B1_0]		= REG_FIELD(0x12, 0, 1),
	[F_CP_SWITCHING]	= REG_FIELD(0x17, 6, 6),
	[F_REG17_B4]		= REG_FIELD(0x17, 4, 4),
	[F_REG17_B3]		= REG_FIELD(0x17, 3, 3),
	[F_DEVICE_ID]		= REG_FIELD(0x22, 0, 7),
	[F_ADC_EN]		= REG_FIELD(0x23, 7, 7),
	[F_REG23_B6]		= REG_FIELD(0x23, 6, 6),
	[F_ACDRV_MANUAL_EN]	= REG_FIELD(0x40, 6, 6),
	[F_ACDRV1_EN]		= REG_FIELD(0x40, 5, 5),
	[F_ACDRV2_EN]		= REG_FIELD(0x40, 4, 4),
	[F_PMID2OUT_UVP]	= REG_FIELD(0x42, 5, 7),
	[F_PMID2OUT_OVP]	= REG_FIELD(0x42, 2, 4),
	[F_REG42_B1]		= REG_FIELD(0x42, 1, 1),
	[F_REG42_B0]		= REG_FIELD(0x42, 0, 0),
};

/* DT-configured fields, in the order the stock sc8541_init_device() writes. */
static const struct {
	enum sc8541_fields field;
	const char *name;
} sc8541_dt_fields[] = {
	{ F_VBAT_OVP_DIS, "vbat-ovp-dis" },
	{ F_VBAT_OVP, "vbat-ovp" },
	{ F_VBAT_OVP_ALM_DIS, "vbat-ovp-alm-dis" },
	{ F_VBAT_OVP_ALM, "vbat-ovp-alm" },
	{ F_IBAT_OCP_DIS, "ibat-ocp-dis" },
	{ F_IBAT_OCP, "ibat-ocp" },
	{ F_IBAT_OCP_ALM_DIS, "ibat-ocp-alm-dis" },
	{ F_IBAT_OCP_ALM, "ibat-ocp-alm" },
	{ F_IBUS_UCP_DIS, "ibus-ucp-dis" },
	{ F_VBUS_IN_RANGE_DIS, "vbus-in-range-dis" },
	{ F_VBUS_PD_EN, "vbus-pd-en" },
	{ F_VBUS_OVP, "vbus-ovp" },
	{ F_VBUS_OVP_ALM_DIS, "vbus-ovp-alm-dis" },
	{ F_VBUS_OVP_ALM, "vbus-ovp-alm" },
	{ F_IBUS_OCP_DIS, "ibus-ocp-dis" },
	{ F_IBUS_OCP, "ibus-ocp" },
	{ F_TSHUT_DIS, "tshut-dis" },
	{ F_TSBUS_FLT_DIS, "tsbus-flt-dis" },
	{ F_TSBAT_FLT_DIS, "tsbat-flt-dis" },
	{ F_TDIE_ALM, "tdie-alm" },
	{ F_TSBUS_FLT, "tsbus-flt" },
	{ F_TSBAT_FLT, "tsbat-flt" },
	{ F_VAC1_OVP, "vac1-ovp" },
	{ F_VAC2_OVP, "vac2-ovp" },
	{ F_VAC1_PD_EN, "vac1-pd-en" },
	{ F_VAC2_PD_EN, "vac2-pd-en" },
	{ F_FSW_SET, "fsw-set" },
	{ F_WD_TIMEOUT, "wd-timeout" },
	{ F_WD_TIMEOUT_DIS, "wd-timeout-dis" },
	{ F_IBAT_SNS_R, "ibat-sns-r" },
	{ F_SS_TIMEOUT, "ss-timeout" },
	{ F_IBUS_UCP_FALL_DG, "ibus-ucp-fall-dg" },
	{ F_VOUT_OVP_DIS, "vout-ovp-dis" },
	{ F_VOUT_OVP, "vout-ovp" },
	{ F_PMID2OUT_UVP, "pmid2out-uvp" },
	{ F_PMID2OUT_OVP, "pmid2out-ovp" },
};

struct sc8541_dt_value {
	bool present;
	u32 code;
};

struct sc8541_chip {
	struct device *dev;
	struct regmap *regmap;
	struct regmap_field *fields[F_MAX_FIELDS];
	enum sc8541_role role;
	struct power_supply *psy;
	struct power_supply_desc psy_desc;
};

static const struct regmap_config sc8541_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x42,
};

static int sc8541_read_adc(struct sc8541_chip *chip, unsigned int reg,
			   unsigned int *raw)
{
	__be16 data;
	int ret;

	ret = regmap_bulk_read(chip->regmap, reg, &data, sizeof(data));
	if (ret)
		return ret;

	*raw = be16_to_cpu(data);
	return 0;
}

static int sc8541_parse_dt(struct sc8541_chip *chip,
			   struct sc8541_dt_value *values)
{
	char stock[48], prop[48];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sc8541_dt_fields); i++) {
		const char *name = sc8541_dt_fields[i].name;
		const struct reg_field *rf =
			&sc8541_reg_fields[sc8541_dt_fields[i].field];
		u32 max = GENMASK(rf->msb - rf->lsb, 0);
		u32 code;

		snprintf(prop, sizeof(prop), "southchip,%s", name);
		snprintf(stock, sizeof(stock), "sc,sc8541,%s", name);
		if (device_property_read_u32(chip->dev, prop, &code) &&
		    device_property_read_u32(chip->dev, stock, &code))
			continue;

		if (code > max)
			return dev_err_probe(chip->dev, -EINVAL,
					     "%s = %u exceeds field max %u\n",
					     name, code, max);

		values[i].present = true;
		values[i].code = code;
	}

	return 0;
}

/* Mirrors the stock sc8541_init_device(), minus the register dump. */
static int sc8541_init_device(struct sc8541_chip *chip,
			      const struct sc8541_dt_value *values)
{
	unsigned int i;
	int ret;

	ret = regmap_field_write(chip->fields[F_REG_RST], 1);
	if (ret)
		return dev_err_probe(chip->dev, ret, "register reset failed\n");
	fsleep(10 * USEC_PER_MSEC);

	for (i = 0; i < ARRAY_SIZE(sc8541_dt_fields); i++) {
		if (!values[i].present)
			continue;
		ret = regmap_field_write(chip->fields[sc8541_dt_fields[i].field],
					 values[i].code);
		if (ret)
			return dev_err_probe(chip->dev, ret, "failed to set %s\n",
					     sc8541_dt_fields[i].name);
	}

	if (chip->role == SC8541_ROLE_SLAVE) {
		ret = regmap_field_write(chip->fields[F_VBUS_IN_RANGE_DIS], 1);
		if (ret)
			return dev_err_probe(chip->dev, ret,
					     "failed to disable vbus in-range\n");
	}

	ret = regmap_field_write(chip->fields[F_CHG_EN], 0);
	if (ret)
		return dev_err_probe(chip->dev, ret, "failed to clear CHG_EN\n");

	/* Stock: ACDRV automatic mode, then sc8541_set_acdrv_enable(1). */
	ret = regmap_field_write(chip->fields[F_ACDRV_MANUAL_EN], 0);
	if (!ret)
		ret = regmap_field_write(chip->fields[F_ACDRV1_EN], 1);
	if (!ret)
		ret = regmap_field_write(chip->fields[F_ACDRV2_EN], 1);
	if (ret)
		return dev_err_probe(chip->dev, ret, "failed to set ACDRV\n");

	ret = regmap_field_write(chip->fields[F_ADC_EN], 1);
	if (ret)
		return dev_err_probe(chip->dev, ret, "failed to enable ADC\n");

	return 0;
}

static enum power_supply_property sc8541_psy_props[] = {
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
};

static int sc8541_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sc8541_chip *chip = power_supply_get_drvdata(psy);
	unsigned int raw;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		/* VBUS: 3.75 mV/LSB (stock: raw * 375 / 100 mV) */
		ret = sc8541_read_adc(chip, SC8541_REG_VBUS_ADC, &raw);
		val->intval = raw * 3750;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* IBUS: 2.5 mA/LSB (stock: raw * 25 / 10 mA) */
		ret = sc8541_read_adc(chip, SC8541_REG_IBUS_ADC, &raw);
		val->intval = raw * 2500;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		/* TDIE: 0.5 degC/LSB (stock: raw >> 1 degC) */
		ret = sc8541_read_adc(chip, SC8541_REG_TDIE_ADC, &raw);
		val->intval = raw * 5;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

/* VBAT: 1.25 mV/LSB (stock: raw * 125 / 100 mV), reported in uV. */
static ssize_t vbat_now_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct sc8541_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int raw;
	int ret;

	ret = sc8541_read_adc(chip, SC8541_REG_VBAT_ADC, &raw);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%u\n", raw * 1250);
}
static DEVICE_ATTR_RO(vbat_now);

static struct attribute *sc8541_psy_attrs[] = {
	&dev_attr_vbat_now.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sc8541_psy);

static void sc8541_quiesce(struct sc8541_chip *chip)
{
	regmap_field_write(chip->fields[F_CHG_EN], 0);
	regmap_field_write(chip->fields[F_ADC_EN], 0);
}

static void sc8541_quiesce_action(void *data)
{
	sc8541_quiesce(data);
}

static int sc8541_probe(struct i2c_client *client)
{
	struct sc8541_dt_value values[ARRAY_SIZE(sc8541_dt_fields)] = {};
	struct power_supply_config psy_cfg = {};
	struct sc8541_chip *chip;
	unsigned int id;
	int ret;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &client->dev;
	chip->role = (uintptr_t)i2c_get_match_data(client);
	i2c_set_clientdata(client, chip);

	chip->regmap = devm_regmap_init_i2c(client, &sc8541_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(chip->dev, PTR_ERR(chip->regmap),
				     "failed to init regmap\n");

	ret = devm_regmap_field_bulk_alloc(chip->dev, chip->regmap, chip->fields,
					   sc8541_reg_fields, F_MAX_FIELDS);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "failed to allocate fields\n");

	ret = regmap_field_read(chip->fields[F_DEVICE_ID], &id);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "failed to read device id\n");
	if (id != SC8541_DEVICE_ID)
		return dev_err_probe(chip->dev, -ENODEV,
				     "unexpected device id %#x\n", id);

	ret = sc8541_parse_dt(chip, values);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(chip->dev, sc8541_quiesce_action, chip);
	if (ret)
		return ret;

	ret = sc8541_init_device(chip, values);
	if (ret)
		return ret;

	chip->psy_desc.name = chip->role == SC8541_ROLE_MASTER ?
			      "sc8541-master" : "sc8541-slave";
	chip->psy_desc.type = POWER_SUPPLY_TYPE_USB;
	chip->psy_desc.properties = sc8541_psy_props;
	chip->psy_desc.num_properties = ARRAY_SIZE(sc8541_psy_props);
	chip->psy_desc.get_property = sc8541_get_property;
	psy_cfg.drv_data = chip;
	psy_cfg.attr_grp = sc8541_psy_groups;
	chip->psy = devm_power_supply_register(chip->dev, &chip->psy_desc,
					       &psy_cfg);
	if (IS_ERR(chip->psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->psy),
				     "failed to register power supply\n");

	dev_info(chip->dev, "SC8541 %s probed (device id %#x), pump disabled\n",
		 chip->role == SC8541_ROLE_MASTER ? "master" : "slave", id);

	return 0;
}

static void sc8541_shutdown(struct i2c_client *client)
{
	sc8541_quiesce(i2c_get_clientdata(client));
}

static const struct i2c_device_id sc8541_i2c_ids[] = {
	{ "sc8541-master", SC8541_ROLE_MASTER },
	{ "sc8541-slave", SC8541_ROLE_SLAVE },
	{}
};
MODULE_DEVICE_TABLE(i2c, sc8541_i2c_ids);

static const struct of_device_id sc8541_of_match[] = {
	{ .compatible = "southchip,sc8541-master",
	  .data = (void *)SC8541_ROLE_MASTER },
	{ .compatible = "southchip,sc8541-slave",
	  .data = (void *)SC8541_ROLE_SLAVE },
	{}
};
MODULE_DEVICE_TABLE(of, sc8541_of_match);

static struct i2c_driver sc8541_driver = {
	.driver = {
		.name = "sc8541",
		.of_match_table = sc8541_of_match,
	},
	.probe = sc8541_probe,
	.shutdown = sc8541_shutdown,
	.id_table = sc8541_i2c_ids,
};
module_i2c_driver(sc8541_driver);

MODULE_AUTHOR("South Chip <Aiden-yu@HUAQIN.com>");
MODULE_DESCRIPTION("SouthChip SC8541 charge-pump driver");
MODULE_LICENSE("GPL");
