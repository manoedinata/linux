// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5713 switching charger
 *
 * Register layout from Samsung's downstream sm5713_charger driver.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/units.h>
#include <linux/workqueue.h>

#define SM5713_REG_STATUS1 0x0d
#define SM5713_STATUS1_VBUSPOK BIT(0)
#define SM5713_STATUS1_VBUSOVP BIT(2)
#define SM5713_REG_STATUS2 0x0e
#define SM5713_STATUS2_NOBAT BIT(2)
#define SM5713_STATUS2_CHGON BIT(3)
#define SM5713_STATUS2_TOPOFF BIT(5)
#define SM5713_STATUS2_DONE BIT(6)
#define SM5713_STATUS2_WDTMROFF BIT(7)
#define SM5713_REG_CNTL1 0x13
#define SM5713_CNTL1_ENQ4FET BIT(3)
#define SM5713_CNTL1_AICLEN_VBUS BIT(6)
#define SM5713_REG_CNTL2 0x14
#define SM5713_CNTL2_OP_MODE GENMASK(3, 0)
#define SM5713_OP_MODE_CHG_ON_VBUS 0x5
#define SM5713_REG_VBUSCNTL 0x15
#define SM5713_VBUSCNTL_LIMIT GENMASK(6, 0)
#define SM5713_REG_CHGCNTL2 0x18
#define SM5713_CHGCNTL2_FASTCHG GENMASK(6, 0)
#define SM5713_REG_CHGCNTL4 0x1a
#define SM5713_CHGCNTL4_BATREG GENMASK(5, 0)
#define SM5713_CHGCNTL4_AUTOSTOP BIT(6)
#define SM5713_REG_CHGCNTL5 0x1b
#define SM5713_CHGCNTL5_TOPOFF GENMASK(4, 0)
#define SM5713_REG_CHGCNTL6 0x1c
#define SM5713_CHGCNTL6_AICL_TH GENMASK(7, 6)
#define SM5713_AICL_TH_4_5V 0x2
#define SM5713_REG_CHGCNTL7 0x1d
#define SM5713_CHGCNTL7_TOPOFF_TIMER GENMASK(4, 3)
#define SM5713_TOPOFF_TIMER_45MIN 0x3
#define SM5713_REG_WDTCNTL 0x22
#define SM5713_WDTCNTL_EN BIT(0)
#define SM5713_WDTCNTL_TIME GENMASK(2, 1)
#define SM5713_WDT_90S 0x2
#define SM5713_WDTCNTL_KICK BIT(3)
#define SM5713_WDTCNTL_CLEAR BIT(6)
#define SM5713_REG_MAX 0x50

#define SM5713_INPUT_MIN_UA 100000
#define SM5713_INPUT_STEP_UA 25000
#define SM5713_INPUT_MAX_UA 3275000
#define SM5713_FASTCHG_MIN_UA 100000
#define SM5713_FASTCHG_STEP_UA 50000
#define SM5713_FASTCHG_MAX_UA 3500000
#define SM5713_TOPOFF_MIN_UA 100000
#define SM5713_TOPOFF_STEP_UA 25000
#define SM5713_TOPOFF_MAX_UA 600000
/* Selectors below 6 cover 3.7 V to 4.0 V in uneven steps, not needed here */
#define SM5713_BATREG_MIN_SEL 6
#define SM5713_BATREG_MIN_UV 4050000
#define SM5713_BATREG_STEP_UV 10000
#define SM5713_BATREG_MAX_UV 4620000

/* What any USB port has to supply, until something detects the port type */
#define SM5713_INPUT_DEFAULT_UA 500000

/* A dedicated charger found by BC1.2 detection */
#define SM5713_INPUT_BC12_UA 1500000
/* Downstream's most for a 5 V charger */
#define SM5713_INPUT_LIMIT_UA 1800000

/* Downstream limits for a hot charger, and for a cool or warm battery */
#define SM5713_CHIP_HOT 50000
#define SM5713_INPUT_REDUCED_UA 1000000
#define SM5713_FASTCHG_REDUCED_UA 900000
#define SM5713_TEMP_HYST 2000

#define SM5713_MUIC_ADDR 0x25
#define SM5713_MUIC_REG_DEVICETYPE1 0x07
/* QC2.0, AFC, CDP and DCP */
#define SM5713_DEVICETYPE1_CHARGERS (GENMASK(6, 5) | GENMASK(3, 2))

#define SM5713_POLL_INTERVAL (10 * HZ)

struct sm5713_charger {
	struct device *dev;
	struct regmap *regmap;
	struct i2c_client *muic;
	struct power_supply *psy;
	struct iio_channel *batt_temp;
	struct iio_channel *chip_temp;
	struct delayed_work poll_work;
	unsigned int status1;
	unsigned int status2;

	int ichg_max;
	int temp_min;
	int temp_max;
	int temp_alert_min;
	int temp_alert_max;
	bool too_cold;
	bool too_hot;
	bool cool;
	bool warm;
	bool chip_hot;
	bool stopped;
};

static const struct regmap_config sm5713_charger_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SM5713_REG_MAX,
};

static int sm5713_charger_set_input_limit(struct sm5713_charger *chg, int ua)
{
	ua = clamp(ua, SM5713_INPUT_MIN_UA, SM5713_INPUT_MAX_UA);

	return regmap_update_bits(
		chg->regmap, SM5713_REG_VBUSCNTL, SM5713_VBUSCNTL_LIMIT,
		(ua - SM5713_INPUT_MIN_UA) / SM5713_INPUT_STEP_UA);
}

static int sm5713_charger_set_charge_current(struct sm5713_charger *chg, int ua)
{
	ua = clamp(ua, SM5713_FASTCHG_MIN_UA, SM5713_FASTCHG_MAX_UA);

	return regmap_update_bits(
		chg->regmap, SM5713_REG_CHGCNTL2, SM5713_CHGCNTL2_FASTCHG,
		(ua - SM5713_FASTCHG_MIN_UA) / SM5713_FASTCHG_STEP_UA);
}

static int sm5713_charger_get_status(struct sm5713_charger *chg, int *val)
{
	unsigned int status1, status2;
	int ret;

	ret = regmap_read(chg->regmap, SM5713_REG_STATUS1, &status1);
	if (ret)
		return ret;
	ret = regmap_read(chg->regmap, SM5713_REG_STATUS2, &status2);
	if (ret)
		return ret;

	if (!(status1 & SM5713_STATUS1_VBUSPOK))
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (chg->stopped)
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else if (status2 & (SM5713_STATUS2_TOPOFF | SM5713_STATUS2_DONE))
		*val = POWER_SUPPLY_STATUS_FULL;
	else if (status2 & SM5713_STATUS2_CHGON)
		*val = POWER_SUPPLY_STATUS_CHARGING;
	else
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;

	return 0;
}

static int sm5713_charger_get_health(struct sm5713_charger *chg, int *val)
{
	unsigned int status1, status2;
	int ret;

	ret = regmap_read(chg->regmap, SM5713_REG_STATUS1, &status1);
	if (ret)
		return ret;
	ret = regmap_read(chg->regmap, SM5713_REG_STATUS2, &status2);
	if (ret)
		return ret;

	if (status1 & SM5713_STATUS1_VBUSOVP)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (status2 & SM5713_STATUS2_WDTMROFF)
		*val = POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE;
	else if (status2 & SM5713_STATUS2_NOBAT)
		*val = POWER_SUPPLY_HEALTH_NO_BATTERY;
	else if (chg->too_hot)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (chg->too_cold)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (chg->warm)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else if (chg->cool)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int sm5713_charger_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct sm5713_charger *chg = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = regmap_read(chg->regmap, SM5713_REG_STATUS1, &reg);
		if (ret)
			return ret;
		val->intval = !!(reg & SM5713_STATUS1_VBUSPOK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		return sm5713_charger_get_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return sm5713_charger_get_health(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(chg->regmap, SM5713_REG_VBUSCNTL, &reg);
		if (ret)
			return ret;
		val->intval = SM5713_INPUT_MIN_UA +
			      FIELD_GET(SM5713_VBUSCNTL_LIMIT, reg) *
				      SM5713_INPUT_STEP_UA;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = regmap_read(chg->regmap, SM5713_REG_CHGCNTL2, &reg);
		if (ret)
			return ret;
		val->intval =
			min(SM5713_FASTCHG_MIN_UA +
				    FIELD_GET(SM5713_CHGCNTL2_FASTCHG, reg) *
					    SM5713_FASTCHG_STEP_UA,
			    SM5713_FASTCHG_MAX_UA);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(chg->regmap, SM5713_REG_CHGCNTL4, &reg);
		if (ret)
			return ret;
		reg = FIELD_GET(SM5713_CHGCNTL4_BATREG, reg);
		if (reg < SM5713_BATREG_MIN_SEL)
			return -ENODATA;
		val->intval =
			SM5713_BATREG_MIN_UV +
			(reg - SM5713_BATREG_MIN_SEL) * SM5713_BATREG_STEP_UV;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property sm5713_charger_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
};

static const struct power_supply_desc sm5713_charger_desc = {
	.name = "sm5713-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm5713_charger_properties,
	.num_properties = ARRAY_SIZE(sm5713_charger_properties),
	.get_property = sm5713_charger_get_property,
};

/* The clear and kick bits need a write even if they already read as set */
static int sm5713_charger_start_watchdog(struct sm5713_charger *chg)
{
	int ret;

	ret = regmap_write_bits(chg->regmap, SM5713_REG_WDTCNTL,
				SM5713_WDTCNTL_CLEAR, SM5713_WDTCNTL_CLEAR);
	if (ret)
		return ret;
	ret = regmap_update_bits(chg->regmap, SM5713_REG_WDTCNTL,
				 SM5713_WDTCNTL_TIME | SM5713_WDTCNTL_EN,
				 FIELD_PREP(SM5713_WDTCNTL_TIME,
					    SM5713_WDT_90S) |
					 SM5713_WDTCNTL_EN);
	if (ret)
		return ret;

	return regmap_write_bits(chg->regmap, SM5713_REG_WDTCNTL,
				 SM5713_WDTCNTL_KICK, SM5713_WDTCNTL_KICK);
}

/* What the USB port can supply, from BC1.2 detection and the Type-C CC pins */
static int sm5713_charger_port_limit(struct sm5713_charger *chg)
{
	union power_supply_propval val;
	int limit = SM5713_INPUT_DEFAULT_UA;
	int type;

	type = i2c_smbus_read_byte_data(chg->muic, SM5713_MUIC_REG_DEVICETYPE1);
	if (type >= 0 && type & SM5713_DEVICETYPE1_CHARGERS)
		limit = SM5713_INPUT_BC12_UA;

	if (!power_supply_get_property_from_supplier(
		    chg->psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val))
		limit = max(limit, val.intval);

	return min(limit, SM5713_INPUT_LIMIT_UA);
}

/* Trip points with hysteresis, temperatures in millidegrees Celsius */
static bool sm5713_above(bool was, int temp, int trip)
{
	return temp >= (was ? trip - SM5713_TEMP_HYST : trip);
}

static bool sm5713_below(bool was, int temp, int trip)
{
	return temp < (was ? trip + SM5713_TEMP_HYST : trip);
}

/* Pick input and charge current; a charge current of 0 stops charging */
static void sm5713_charger_limits(struct sm5713_charger *chg, int *input,
				  int *ichg)
{
	int batt, chip;

	*ichg = chg->ichg_max;

	/* Without a temperature the battery must not be charged */
	if (iio_read_channel_processed(chg->batt_temp, &batt) < 0 ||
	    iio_read_channel_processed(chg->chip_temp, &chip) < 0) {
		dev_err_ratelimited(chg->dev, "no temperature, not charging\n");
		*ichg = 0;
		return;
	}

	chg->too_hot = sm5713_above(chg->too_hot, batt, chg->temp_max);
	chg->too_cold = sm5713_below(chg->too_cold, batt, chg->temp_min);
	chg->warm = sm5713_above(chg->warm, batt, chg->temp_alert_max);
	chg->cool = sm5713_below(chg->cool, batt, chg->temp_alert_min);
	chg->chip_hot = sm5713_above(chg->chip_hot, chip, SM5713_CHIP_HOT);

	if (chg->warm || chg->cool)
		*ichg = min(*ichg, SM5713_FASTCHG_REDUCED_UA);
	if (chg->chip_hot)
		*input = min(*input, SM5713_INPUT_REDUCED_UA);
	if (chg->too_hot || chg->too_cold)
		*ichg = 0;
}

static int sm5713_charger_apply_limits(struct sm5713_charger *chg, bool vbus)
{
	int input, ichg, ret;

	input = vbus ? sm5713_charger_port_limit(chg) : SM5713_INPUT_DEFAULT_UA;
	sm5713_charger_limits(chg, &input, &ichg);

	ret = sm5713_charger_set_input_limit(chg, input);
	if (ret)
		return ret;

	if (ichg) {
		ret = sm5713_charger_set_charge_current(chg, ichg);
		if (ret)
			return ret;
	}

	chg->stopped = !ichg;

	return regmap_update_bits(chg->regmap, SM5713_REG_CNTL1,
				  SM5713_CNTL1_ENQ4FET,
				  ichg ? SM5713_CNTL1_ENQ4FET : 0);
}

static int sm5713_charger_poll(struct sm5713_charger *chg)
{
	unsigned int status1, status2;
	int ret;

	ret = regmap_read(chg->regmap, SM5713_REG_STATUS1, &status1);
	if (ret)
		return ret;
	ret = regmap_read(chg->regmap, SM5713_REG_STATUS2, &status2);
	if (ret)
		return ret;

	/* A finished charge cycle only restarts after toggling the FET */
	if (status2 & SM5713_STATUS2_DONE) {
		ret = regmap_clear_bits(chg->regmap, SM5713_REG_CNTL1,
					SM5713_CNTL1_ENQ4FET);
		if (ret)
			return ret;
		msleep(20);
	}

	ret = sm5713_charger_apply_limits(chg,
					  status1 & SM5713_STATUS1_VBUSPOK);
	if (ret)
		return ret;

	if (status2 & SM5713_STATUS2_WDTMROFF) {
		dev_warn(chg->dev, "charger watchdog expired, restarting it\n");
		ret = sm5713_charger_start_watchdog(chg);
	} else {
		ret = regmap_write_bits(chg->regmap, SM5713_REG_WDTCNTL,
					SM5713_WDTCNTL_KICK,
					SM5713_WDTCNTL_KICK);
	}
	if (ret)
		return ret;

	if (status1 != chg->status1 || status2 != chg->status2) {
		chg->status1 = status1;
		chg->status2 = status2;
		power_supply_changed(chg->psy);
	}

	return 0;
}

static void sm5713_charger_poll_work(struct work_struct *work)
{
	struct sm5713_charger *chg =
		container_of(work, struct sm5713_charger, poll_work.work);
	int ret;

	ret = sm5713_charger_poll(chg);
	if (ret)
		dev_err_ratelimited(chg->dev, "poll failed: %d\n", ret);

	schedule_delayed_work(&chg->poll_work, SM5713_POLL_INTERVAL);
}

static int sm5713_charger_hw_init(struct sm5713_charger *chg,
				  const struct power_supply_battery_info *info)
{
	int ichg = info->constant_charge_current_max_ua;
	int vreg = info->constant_charge_voltage_max_uv;
	int term = info->charge_term_current_ua;
	int ret;

	if (ichg < SM5713_FASTCHG_MIN_UA || vreg < SM5713_BATREG_MIN_UV ||
	    vreg > SM5713_BATREG_MAX_UV || term < SM5713_TOPOFF_MIN_UA)
		return dev_err_probe(chg->dev, -EINVAL,
				     "missing or unsupported battery limits\n");

	term = min(term, SM5713_TOPOFF_MAX_UA);

	/* The defaults without a range are INT_MIN and INT_MAX */
	if (info->temp_min == INT_MIN || info->temp_max == INT_MAX ||
	    info->temp_alert_min == INT_MIN || info->temp_alert_max == INT_MAX)
		return dev_err_probe(chg->dev, -EINVAL,
				     "missing battery temperature limits\n");

	chg->ichg_max = ichg;
	chg->temp_min = info->temp_min * MILLI;
	chg->temp_max = info->temp_max * MILLI;
	chg->temp_alert_min = info->temp_alert_min * MILLI;
	chg->temp_alert_max = info->temp_alert_max * MILLI;

	ret = regmap_update_bits(
		chg->regmap, SM5713_REG_CHGCNTL4,
		SM5713_CHGCNTL4_BATREG | SM5713_CHGCNTL4_AUTOSTOP,
		(SM5713_BATREG_MIN_SEL +
		 (vreg - SM5713_BATREG_MIN_UV) / SM5713_BATREG_STEP_UV) |
			SM5713_CHGCNTL4_AUTOSTOP);
	if (ret)
		return ret;
	ret = regmap_update_bits(
		chg->regmap, SM5713_REG_CHGCNTL5, SM5713_CHGCNTL5_TOPOFF,
		(term - SM5713_TOPOFF_MIN_UA) / SM5713_TOPOFF_STEP_UA);
	if (ret)
		return ret;
	ret = regmap_update_bits(chg->regmap, SM5713_REG_CHGCNTL7,
				 SM5713_CHGCNTL7_TOPOFF_TIMER,
				 FIELD_PREP(SM5713_CHGCNTL7_TOPOFF_TIMER,
					    SM5713_TOPOFF_TIMER_45MIN));
	if (ret)
		return ret;

	/* Reduce the input current by itself when VBUS sags to 4.5 V */
	ret = regmap_update_bits(
		chg->regmap, SM5713_REG_CHGCNTL6, SM5713_CHGCNTL6_AICL_TH,
		FIELD_PREP(SM5713_CHGCNTL6_AICL_TH, SM5713_AICL_TH_4_5V));
	if (ret)
		return ret;

	ret = sm5713_charger_start_watchdog(chg);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, SM5713_REG_CNTL2,
				 SM5713_CNTL2_OP_MODE,
				 SM5713_OP_MODE_CHG_ON_VBUS);
	if (ret)
		return ret;

	/* The poll work enables charging once it knows the temperature */
	return regmap_set_bits(chg->regmap, SM5713_REG_CNTL1,
			       SM5713_CNTL1_AICLEN_VBUS);
}

/* Nobody watches the temperature any more, e.g. when a thermistor goes away */
static void sm5713_charger_stop(void *data)
{
	struct sm5713_charger *chg = data;

	regmap_clear_bits(chg->regmap, SM5713_REG_CNTL1, SM5713_CNTL1_ENQ4FET);
}

static int sm5713_charger_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct power_supply_battery_info *info;
	struct device *dev = &client->dev;
	struct sm5713_charger *chg;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	i2c_set_clientdata(client, chg);

	chg->regmap =
		devm_regmap_init_i2c(client, &sm5713_charger_regmap_config);
	if (IS_ERR(chg->regmap))
		return dev_err_probe(dev, PTR_ERR(chg->regmap),
				     "failed to initialize regmap\n");

	chg->muic = devm_i2c_new_dummy_device(dev, client->adapter,
					      SM5713_MUIC_ADDR);
	if (IS_ERR(chg->muic))
		return dev_err_probe(dev, PTR_ERR(chg->muic),
				     "failed to get the MUIC address\n");

	chg->batt_temp = devm_iio_channel_get(dev, "battery");
	if (IS_ERR(chg->batt_temp))
		return dev_err_probe(dev, PTR_ERR(chg->batt_temp),
				     "failed to get the battery thermistor\n");
	chg->chip_temp = devm_iio_channel_get(dev, "charger");
	if (IS_ERR(chg->chip_temp))
		return dev_err_probe(dev, PTR_ERR(chg->chip_temp),
				     "failed to get the charger thermistor\n");

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(dev);
	chg->psy =
		devm_power_supply_register(dev, &sm5713_charger_desc, &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	/* Also undoes the bootloader's charging if the setup below fails */
	ret = devm_add_action_or_reset(dev, sm5713_charger_stop, chg);
	if (ret)
		return ret;

	ret = power_supply_get_battery_info(chg->psy, &info);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get battery info\n");
	ret = sm5713_charger_hw_init(chg, info);
	power_supply_put_battery_info(chg->psy, info);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to set up the charger\n");

	ret = devm_delayed_work_autocancel(dev, &chg->poll_work,
					   sm5713_charger_poll_work);
	if (ret)
		return ret;
	schedule_delayed_work(&chg->poll_work, 0);

	return 0;
}

static const struct of_device_id sm5713_charger_of_match[] = {
	{ .compatible = "siliconmitus,sm5713-charger" },
	{}
};
MODULE_DEVICE_TABLE(of, sm5713_charger_of_match);

static struct i2c_driver sm5713_charger_driver = {
	.probe = sm5713_charger_probe,
	.driver = {
		.name = "sm5713-charger",
		.of_match_table = sm5713_charger_of_match,
	},
};
module_i2c_driver(sm5713_charger_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5713 charger driver");
MODULE_LICENSE("GPL");
