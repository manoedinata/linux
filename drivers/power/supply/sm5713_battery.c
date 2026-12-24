// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5713 fuel gauge
 *
 * Register layout from Samsung's downstream sm5713_fuelgauge driver. The
 * battery model is loaded by the bootloader and kept across reboots; this
 * driver only reads the results.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/units.h>

#define SM5713_FG_REG_SOC 0x05
#define SM5713_FG_SOC_PERCENT GENMASK(14, 8)
#define SM5713_FG_REG_OCV 0x06
#define SM5713_FG_OCV_MASK GENMASK(14, 0)
#define SM5713_FG_REG_VBAT 0x07
#define SM5713_FG_REG_CURRENT 0x08
#define SM5713_FG_VI_MASK GENMASK(13, 0)
#define SM5713_FG_SIGN BIT(15)
#define SM5713_FG_REG_SOC_CYCLE 0x0a
#define SM5713_FG_CYCLE_MASK GENMASK(9, 0)

/* Voltages and currents are in units of 1/2048 V and A, sign and magnitude */
#define SM5713_FG_SHIFT 11

static const struct regmap_config sm5713_battery_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_LITTLE,
	.max_register = 0xff,
};

struct sm5713_battery {
	struct regmap *regmap;
	struct iio_channel *temp;
};

static int sm5713_battery_read(struct regmap *regmap, unsigned int reg,
			       unsigned int mask, int *val)
{
	unsigned int raw;
	int ret;

	ret = regmap_read(regmap, reg, &raw);
	if (ret)
		return ret;

	*val = ((u64)(raw & mask) * MICRO) >> SM5713_FG_SHIFT;
	if (raw & SM5713_FG_SIGN)
		*val = -*val;

	return 0;
}

static int sm5713_battery_get_capacity(struct regmap *regmap, int *val)
{
	unsigned int raw;
	int ret;

	ret = regmap_read(regmap, SM5713_FG_REG_SOC, &raw);
	if (ret)
		return ret;

	*val = raw & SM5713_FG_SIGN ?
		       0 :
		       min_t(int, FIELD_GET(SM5713_FG_SOC_PERCENT, raw), 100);

	return 0;
}

static int sm5713_battery_get_status(struct regmap *regmap, int *val)
{
	int capacity, current_ua, ret;

	ret = sm5713_battery_read(regmap, SM5713_FG_REG_CURRENT,
				  SM5713_FG_VI_MASK, &current_ua);
	if (ret)
		return ret;
	ret = sm5713_battery_get_capacity(regmap, &capacity);
	if (ret)
		return ret;

	if (current_ua < 0)
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (capacity == 100)
		*val = POWER_SUPPLY_STATUS_FULL;
	else if (current_ua > 0)
		*val = POWER_SUPPLY_STATUS_CHARGING;
	else
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;

	return 0;
}

static int sm5713_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct sm5713_battery *batt = power_supply_get_drvdata(psy);
	struct regmap *regmap = batt->regmap;
	unsigned int raw;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return sm5713_battery_get_status(regmap, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		return sm5713_battery_get_capacity(regmap, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return sm5713_battery_read(regmap, SM5713_FG_REG_VBAT,
					   SM5713_FG_VI_MASK, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		return sm5713_battery_read(regmap, SM5713_FG_REG_OCV,
					   SM5713_FG_OCV_MASK, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return sm5713_battery_read(regmap, SM5713_FG_REG_CURRENT,
					   SM5713_FG_VI_MASK, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		ret = iio_read_channel_processed(batt->temp, &val->intval);
		if (ret < 0)
			return ret;
		/* millidegrees to tenths of a degree */
		val->intval /= 100;
		return 0;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = regmap_read(regmap, SM5713_FG_REG_SOC_CYCLE, &raw);
		if (ret)
			return ret;
		val->intval = raw & SM5713_FG_CYCLE_MASK;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property sm5713_battery_properties[] = {
	POWER_SUPPLY_PROP_TEMP,	       POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,    POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV, POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static const struct power_supply_desc sm5713_battery_desc = {
	.name = "sm5713-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm5713_battery_properties,
	.num_properties = ARRAY_SIZE(sm5713_battery_properties),
	.get_property = sm5713_battery_get_property,
	.external_power_changed = power_supply_changed,
};

static int sm5713_battery_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct sm5713_battery *batt;
	struct power_supply *psy;

	batt = devm_kzalloc(dev, sizeof(*batt), GFP_KERNEL);
	if (!batt)
		return -ENOMEM;

	batt->regmap =
		devm_regmap_init_i2c(client, &sm5713_battery_regmap_config);
	if (IS_ERR(batt->regmap))
		return dev_err_probe(dev, PTR_ERR(batt->regmap),
				     "failed to initialize regmap\n");

	batt->temp = devm_iio_channel_get(dev, "temp");
	if (IS_ERR(batt->temp))
		return dev_err_probe(dev, PTR_ERR(batt->temp),
				     "failed to get the thermistor\n");

	psy_cfg.drv_data = batt;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy = devm_power_supply_register(dev, &sm5713_battery_desc, &psy_cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "failed to register power supply\n");

	return 0;
}

static const struct of_device_id sm5713_battery_of_match[] = {
	{ .compatible = "siliconmitus,sm5713-fuel-gauge" },
	{}
};
MODULE_DEVICE_TABLE(of, sm5713_battery_of_match);

static struct i2c_driver sm5713_battery_driver = {
	.probe = sm5713_battery_probe,
	.driver = {
		.name = "sm5713-battery",
		.of_match_table = sm5713_battery_of_match,
	},
};
module_i2c_driver(sm5713_battery_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5713 fuel gauge driver");
MODULE_LICENSE("GPL");
