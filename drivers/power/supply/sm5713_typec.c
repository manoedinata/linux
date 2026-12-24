// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5713 USB Type-C controller
 *
 * Only reports the current the attached source advertises on CC, as a power
 * supply for the charger. No USB PD and no role switching: the controller
 * keeps the sink role the bootloader left it in.
 *
 * Register layout from Samsung's downstream sm5713_typec driver.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define SM5713_REG_CC_STATUS 0x28
#define SM5713_CC_ATTACH_TYPE GENMASK(2, 0)
#define SM5713_CC_ATTACH_SOURCE 0x1
#define SM5713_CC_ADV_CURR GENMASK(4, 3)
#define SM5713_CC_ADV_CURR_DEFAULT 0x0
#define SM5713_CC_ADV_CURR_1_5A 0x1

static const struct regmap_config sm5713_typec_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int sm5713_typec_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct regmap *regmap = power_supply_get_drvdata(psy);
	unsigned int status;
	bool attached;
	int ret;

	ret = regmap_read(regmap, SM5713_REG_CC_STATUS, &status);
	if (ret)
		return ret;

	attached = FIELD_GET(SM5713_CC_ATTACH_TYPE, status) ==
		   SM5713_CC_ATTACH_SOURCE;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = attached;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		if (!attached) {
			val->intval = 0;
			return 0;
		}

		switch (FIELD_GET(SM5713_CC_ADV_CURR, status)) {
		case SM5713_CC_ADV_CURR_DEFAULT:
			val->intval = 500000;
			break;
		case SM5713_CC_ADV_CURR_1_5A:
			val->intval = 1500000;
			break;
		default:
			val->intval = 3000000;
			break;
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property sm5713_typec_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc sm5713_typec_desc = {
	.name = "sm5713-typec",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm5713_typec_properties,
	.num_properties = ARRAY_SIZE(sm5713_typec_properties),
	.get_property = sm5713_typec_get_property,
};

static int sm5713_typec_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct power_supply *psy;
	struct regmap *regmap;

	regmap = devm_regmap_init_i2c(client, &sm5713_typec_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "failed to initialize regmap\n");

	psy_cfg.drv_data = regmap;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy = devm_power_supply_register(dev, &sm5713_typec_desc, &psy_cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "failed to register power supply\n");

	return 0;
}

static const struct of_device_id sm5713_typec_of_match[] = {
	{ .compatible = "siliconmitus,sm5713-typec" },
	{}
};
MODULE_DEVICE_TABLE(of, sm5713_typec_of_match);

static struct i2c_driver sm5713_typec_driver = {
	.probe = sm5713_typec_probe,
	.driver = {
		.name = "sm5713-typec",
		.of_match_table = sm5713_typec_of_match,
	},
};
module_i2c_driver(sm5713_typec_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5713 USB Type-C current reader");
MODULE_LICENSE("GPL");
