/* SPDX-License-Identifier: GPL-2.0-only */
/* Included by mt6375-charger.c after the field and USB switch helpers. */

/*
 * Battery temperature limits of the stock charger node (max-charge-temp,
 * min-charge-temp, jeita_fcc_cfg), in 0.1 degC; the second one of a pair ends
 * the step. From 0 to 10 degC stock allows 2.3 A, which is above our ichg.
 */
#define TEMP_HOT_STOP		600
#define TEMP_HOT_RESUME		580
#define TEMP_COLD_STOP		(-100)
#define TEMP_COLD_RESUME	(-90)
#define TEMP_WARM_START		471
#define TEMP_WARM_END		450
#define TEMP_WARM_CV_MV		4100
#define TEMP_COOL_START		0
#define TEMP_COOL_END		10
#define TEMP_COOL_ICHG_MA	700
#define TEMP_POLL_MS		10000
#define TEMP_MAX_ERRORS		3

/* The board's input voltage limit applies above this battery voltage. */
#define MIVR_FLOOR_VBAT_UV	4200000

/* power_lock must be held across each sink/source transition. */
static int mt6375_tcpm_quiesce(struct mt6375_chg_data *ddata)
{
	static const enum mt6375_chg_reg_field off[] = {
		F_CHG_EN, F_BUCK_EN, F_BC12_EN, F_DP_LDO_EN, F_DM_LDO_EN,
		F_DP_PULL_REN, F_DM_PULL_REN, F_DP_PULL_IEN, F_DM_PULL_IEN,
		F_DP_DET_EN, F_DM_DET_EN, F_DPDM_SW_VCP_EN, F_MANUAL_MODE,
		F_BLEED_DIS_EN,
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(off); i++) {
		ret = mt6375_chg_field_set(ddata, off[i], 0);
		if (ret)
			return ret;
	}
	ret = mt6375_chg_set_usbsw(ddata, USBSW_USB);
	if (!ret)
		atomic_set(&ddata->attach, 0);
	return ret;
}

static int mt6375_tcpm_source_enable(struct regulator_dev *rdev)
{
	struct mt6375_chg_data *ddata = rdev->reg_data;
	int ret, cleanup, vbus;

	mutex_lock(&ddata->power_lock);
	if (ddata->power_fault) {
		ret = -EIO;
		goto out;
	}
	if (ddata->sink_requested) {
		ret = -EBUSY;
		goto out;
	}
	if (ddata->source_enabled) {
		ret = 0;
		goto out;
	}
	ret = mt6375_tcpm_quiesce(ddata);
	if (ret)
		goto fault;

	/* Fresh ADC conversion: do not boost into an externally powered bus. */
	ret = mt6375_chg_iio_read(ddata, ADC_CHAN_CHGVINDIV5, &vbus);
	if (ret)
		goto out;
	if (vbus < 0 || vbus >= 800000) {
		ret = -EBUSY;
		goto out;
	}
	ret = regulator_is_enabled_regmap(rdev);
	if (ret) {
		if (ret > 0)
			ret = -EBUSY;
		goto fault;
	}
	ret = mt6375_set_boost_param(ddata, true);
	if (ret)
		goto fault;
	ret = regulator_enable_regmap(rdev);
	if (!ret) {
		ret = regulator_is_enabled_regmap(rdev);
		if (ret == 1) {
			ddata->source_enabled = true;
			ret = 0;
			goto out;
		}
		if (!ret)
			ret = -EIO;
	}
	/* An I2C error may follow a completed write: explicitly try to turn off. */
	cleanup = regulator_disable_regmap(rdev);
	if (!cleanup)
		cleanup = regulator_is_enabled_regmap(rdev);
	ddata->source_enabled = cleanup != 0;
	if (!cleanup)
		mt6375_set_boost_param(ddata, false);
fault:
	/* No automatic re-enable after a partially completed power transition. */
	ddata->power_fault = true;
out:
	mutex_unlock(&ddata->power_lock);
	return ret;
}

static int mt6375_tcpm_source_disable(struct regulator_dev *rdev)
{
	struct mt6375_chg_data *ddata = rdev->reg_data;
	int ret;

	mutex_lock(&ddata->power_lock);
	/* Stop boost before restoring buck parameters; never re-enable on error. */
	ret = regulator_disable_regmap(rdev);
	if (ret)
		goto fault;
	ret = regulator_is_enabled_regmap(rdev);
	if (ret) {
		if (ret > 0)
			ret = -EIO;
		goto fault;
	}
	ddata->source_enabled = false;
	ret = mt6375_set_boost_param(ddata, false);
	if (ret)
		goto fault;
	goto out;
fault:
	ddata->power_fault = true;
out:
	mutex_unlock(&ddata->power_lock);
	return ret;
}

static int mt6375_tcpm_stop_sink(struct mt6375_chg_data *ddata)
{
	int ret, buck_ret;

	/* Attempt both switches even if the first write fails. */
	ret = mt6375_chg_field_set(ddata, F_CHG_EN, 0);
	buck_ret = mt6375_chg_field_set(ddata, F_BUCK_EN, 0);
	if (!ret)
		ret = buck_ret;
	if (ret)
		ddata->power_fault = true;
	else
		atomic_set(&ddata->attach, 0);
	return ret;
}

static int mt6375_tcpm_apply_sink(struct mt6375_chg_data *ddata)
{
	int ret;
	bool enable = ddata->sink_requested && ddata->sink_limit_ua >= 100000;

	if (!enable)
		return mt6375_tcpm_stop_sink(ddata);
	if (ddata->power_fault || ddata->source_enabled)
		return -EBUSY;
	ret = regulator_is_enabled_regmap(ddata->rdev);
	if (ret) {
		if (ret > 0)
			ret = -EBUSY;
		goto fault;
	}

	/* This managed interface uses power_supply's microamp units. */
	ret = mt6375_chg_field_set(ddata, F_IAICR, ddata->sink_limit_ua / 1000);
	if (ret)
		goto fault;
	ret = mt6375_chg_field_set(ddata, F_BUCK_EN, 1);
	if (!ret)
		ret = mt6375_chg_field_set(ddata, F_CHG_EN, !ddata->temp_stop);
	if (ret)
		goto fault;
	atomic_set(&ddata->attach, 1);
	if (ddata->temp_watch)
		queue_delayed_work(system_freezable_wq, &ddata->temp_work, 0);
	return 0;
fault:
	/* A failed lower limit must not leave the previous high-current sink on. */
	mt6375_tcpm_stop_sink(ddata);
	ddata->power_fault = true;
	return ret;
}

/*
 * TCPM asks for 4.4 V on a 5 V source. The chip drops the input when VBUS comes
 * close to the battery and retries every 128 ms, which drained a 4.35 V battery
 * on a weak port (2026-12-27). Stock keeps 200 mV between the two as well.
 */
static int mt6375_tcpm_set_mivr(struct mt6375_chg_data *ddata)
{
	struct mt6375_chg_platform_data *pdata = dev_get_platdata(ddata->dev);
	u32 mivr = ddata->sink_mivr;
	int vbat;

	if (mt6375_chg_iio_read(ddata, ADC_CHAN_VBAT, &vbat) < 0 ||
	    vbat >= MIVR_FLOOR_VBAT_UV)
		mivr = max(mivr, pdata->mivr);
	return mt6375_chg_field_set(ddata, F_VMIVR, mivr);
}

static int mt6375_tcpm_read_temp(struct mt6375_chg_data *ddata, int *temp)
{
	union power_supply_propval val;
	struct power_supply *gauge;
	int ret;

	/* Looked up each time: the gauge may probe later or be rebound. */
	gauge = power_supply_get_by_reference(dev_fwnode(ddata->dev),
					      "mediatek,battery-gauge");
	if (IS_ERR_OR_NULL(gauge))
		return gauge ? PTR_ERR(gauge) : -ENODEV;
	ret = power_supply_get_property(gauge, POWER_SUPPLY_PROP_TEMP, &val);
	power_supply_put(gauge);
	if (!ret)
		*temp = val.intval;
	return ret;
}

/* Runs while a source is attached. Only F_CHG_EN stops: the buck feeds the system. */
static void mt6375_tcpm_temp_work(struct work_struct *work)
{
	struct mt6375_chg_data *ddata = container_of(to_delayed_work(work),
						     struct mt6375_chg_data,
						     temp_work);
	struct mt6375_chg_platform_data *pdata = dev_get_platdata(ddata->dev);
	bool stop, changed;
	int ret, temp = 0;

	ret = mt6375_tcpm_read_temp(ddata, &temp);
	if (!ret) {
		ddata->temp_errors = 0;
		if (temp >= TEMP_WARM_START)
			ddata->temp_warm = true;
		else if (temp <= TEMP_WARM_END)
			ddata->temp_warm = false;
		if (temp <= TEMP_COOL_START)
			ddata->temp_cool = true;
		else if (temp >= TEMP_COOL_END)
			ddata->temp_cool = false;
	} else {
		ddata->temp_errors++;
	}

	mutex_lock(&ddata->power_lock);
	/* Everything is written on every pass, so a failed transfer is repeated. */
	mt6375_chg_set_cv(ddata, ddata->temp_warm ?
			  min_t(u32, pdata->cv, TEMP_WARM_CV_MV) : pdata->cv);
	mt6375_chg_field_set(ddata, F_CC, ddata->temp_cool ?
			     min_t(u32, pdata->ichg, TEMP_COOL_ICHG_MA) :
			     pdata->ichg);

	stop = ddata->temp_stop;
	if (ret)
		stop |= ddata->temp_errors >= TEMP_MAX_ERRORS;
	else if (temp >= TEMP_HOT_STOP || temp <= TEMP_COLD_STOP)
		stop = true;
	else if (temp < TEMP_HOT_RESUME && temp > TEMP_COLD_RESUME)
		stop = false;

	if (atomic_read(&ddata->attach)) {
		if (stop)
			mt6375_chg_field_set(ddata, F_CHG_EN, 0);
		else if (ddata->temp_stop && !ddata->power_fault &&
			 mt6375_chg_field_set(ddata, F_CHG_EN, 1))
			stop = true;
		mt6375_tcpm_set_mivr(ddata);
		queue_delayed_work(system_freezable_wq, &ddata->temp_work,
				   msecs_to_jiffies(TEMP_POLL_MS));
	}
	changed = stop != ddata->temp_stop;
	ddata->temp_stop = stop;
	mutex_unlock(&ddata->power_lock);
	if (changed) {
		dev_notice(ddata->dev,
			   "charging %s, battery at %d x 0.1 C, read error %d\n",
			   stop ? "stopped" : "allowed", temp, ret);
		power_supply_changed(ddata->psy);
	}
}

static int mt6375_tcpm_set_property(struct mt6375_chg_data *ddata,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	int ret;

	mutex_lock(&ddata->power_lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		if (val->intval != 0 && val->intval != 1) {
			ret = -EINVAL;
			break;
		}
		ddata->sink_requested = val->intval;
		if (!ddata->sink_requested)
			ddata->sink_limit_ua = 0;
		ret = mt6375_tcpm_apply_sink(ddata);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (val->intval < 0 || val->intval > 3225000) {
			ret = -EINVAL;
			break;
		}
		ddata->sink_limit_ua = val->intval;
		ret = mt6375_tcpm_apply_sink(ddata);
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		if (val->intval < 3900 || val->intval > 13400) {
			ret = -EINVAL;
			break;
		}
		ddata->sink_mivr = val->intval;
		ret = mt6375_tcpm_set_mivr(ddata);
		break;
	default:
		/* Legacy direct charging, DP/DM, and fast-charge knobs are excluded. */
		ret = -EOPNOTSUPP;
		break;
	}
	mutex_unlock(&ddata->power_lock);
	if (!ret)
		power_supply_changed(ddata->psy);
	return ret;
}
