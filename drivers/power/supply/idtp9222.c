// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include "idtp9222.h"

#define P9222_VOUT		0x3c
#define P9222_CHGSTAT		0x3e
#define P9222_EPT		0x3f
#define P9222_VRECT_LO		0x40
#define P9222_VRECT_HI		0x41
#define P9222_OPMODE		0x4c
#define P9222_COMMAND		0x4e
#define P9222_FOD		0x70
#define P9222_FOD_SIZE		12
#define P9222_MAX_REG		0xcf
#define P9222_MIDPOWER		BIT(4)
#define P9222_WPC		BIT(5)
#define P9222_SEND_EPT		BIT(3)
#define P9222_SEND_CHGSTAT	BIT(4)
#define P9222_EPT_OVERTEMP	3
#define P9222_VOUT_STEP_UV	100000
#define P9222_BPP_UV		6000000
#define P9222_EPP_UV		9000000
#define P9222_REVERSE_VRECT_MV	2900
#define P9222_RESTART_MS	20

struct idtp9222 {
	struct regmap *regmap;
	struct gpio_desc *disable;
	struct gpio_desc *detect;
	int detect_irq;
	u8 bpp_fod[P9222_FOD_SIZE];
	u8 epp_fod[P9222_FOD_SIZE];
	bool disabled;
	bool wpc;
};

static struct i2c_driver idtp9222_driver;

struct idtp9222 *devm_idtp9222_get(struct device *dev, const char *property)
{
	struct device_node *node __free(device_node) =
		of_parse_phandle(dev->of_node, property, 0);
	struct i2c_client *client;
	struct idtp9222 *rx;

	if (!node)
		return ERR_PTR(-EINVAL);

	client = of_find_i2c_device_by_node(node);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	device_lock(&client->dev);
	if (!device_is_bound(&client->dev))
		rx = ERR_PTR(-EPROBE_DEFER);
	else if (client->dev.driver != &idtp9222_driver.driver)
		rx = ERR_PTR(-EINVAL);
	else if (!device_link_add(dev, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		rx = ERR_PTR(-ENOMEM);
	else
		rx = i2c_get_clientdata(client);
	device_unlock(&client->dev);

	put_device(&client->dev);
	return rx;
}
EXPORT_SYMBOL_NS_GPL(devm_idtp9222_get, "IDTP9222");

int idtp9222_detect_irq(struct idtp9222 *rx)
{
	return rx->detect_irq;
}
EXPORT_SYMBOL_NS_GPL(idtp9222_detect_irq, "IDTP9222");

bool idtp9222_detected(struct idtp9222 *rx)
{
	return gpiod_get_value_cansleep(rx->detect) > 0;
}
EXPORT_SYMBOL_NS_GPL(idtp9222_detected, "IDTP9222");

int idtp9222_set_disabled(struct idtp9222 *rx, bool disabled)
{
	int ret;

	if (rx->disabled == disabled)
		return 0;

	ret = gpiod_set_value_cansleep(rx->disable, disabled);
	if (!ret)
		rx->disabled = disabled;
	return ret;
}
EXPORT_SYMBOL_NS_GPL(idtp9222_set_disabled, "IDTP9222");

int idtp9222_configure(struct idtp9222 *rx, struct idtp9222_profile *limits)
{
	unsigned int mode, vout;
	const u8 *fod;
	bool extended;
	int i, ret;

	ret = regmap_read(rx->regmap, P9222_OPMODE, &mode);
	if (ret)
		return ret;
	ret = regmap_read(rx->regmap, P9222_VOUT, &vout);
	if (ret)
		return ret;
	rx->wpc = mode & P9222_WPC;

	/* The receiver firmware negotiates EPP. Its mode bit alone is insufficient. */
	extended = rx->wpc && (mode & P9222_MIDPOWER) &&
		   vout >= P9222_EPP_UV / P9222_VOUT_STEP_UV;
	limits->voltage_uv = extended ? P9222_EPP_UV : P9222_BPP_UV;
	limits->current_ua = extended ? 800000 : 750000;
	ret = regmap_write(rx->regmap, P9222_VOUT,
			   limits->voltage_uv / P9222_VOUT_STEP_UV);
	if (ret)
		return ret;

	fod = extended ? rx->epp_fod : rx->bpp_fod;
	for (i = 0; i < P9222_FOD_SIZE; i++) {
		ret = regmap_write(rx->regmap, P9222_FOD + i, fod[i]);
		if (ret)
			return ret;
	}

	return 0;
}
EXPORT_SYMBOL_NS_GPL(idtp9222_configure, "IDTP9222");

int idtp9222_report_full(struct idtp9222 *rx)
{
	int ret;

	if (!rx->wpc)
		return 0;

	ret = regmap_write(rx->regmap, P9222_CHGSTAT, 100);
	if (ret)
		return ret;

	return regmap_write(rx->regmap, P9222_COMMAND, P9222_SEND_CHGSTAT);
}
EXPORT_SYMBOL_NS_GPL(idtp9222_report_full, "IDTP9222");

int idtp9222_end_overheat(struct idtp9222 *rx)
{
	int ret;

	ret = regmap_write(rx->regmap, P9222_EPT, P9222_EPT_OVERTEMP);
	if (ret)
		return ret;

	return regmap_write(rx->regmap, P9222_COMMAND, P9222_SEND_EPT);
}
EXPORT_SYMBOL_NS_GPL(idtp9222_end_overheat, "IDTP9222");

int idtp9222_restart(struct idtp9222 *rx)
{
	int ret;

	ret = idtp9222_set_disabled(rx, true);
	if (ret)
		return ret;

	msleep(P9222_RESTART_MS);
	return idtp9222_set_disabled(rx, false);
}
EXPORT_SYMBOL_NS_GPL(idtp9222_restart, "IDTP9222");

bool idtp9222_reverse_voltage(struct idtp9222 *rx)
{
	unsigned int hi, lo;

	if (regmap_read(rx->regmap, P9222_VRECT_HI, &hi) ||
	    regmap_read(rx->regmap, P9222_VRECT_LO, &lo))
		return false;

	return ((hi << 8) | lo) < P9222_REVERSE_VRECT_MV;
}
EXPORT_SYMBOL_NS_GPL(idtp9222_reverse_voltage, "IDTP9222");

static int idtp9222_probe(struct i2c_client *client)
{
	static const struct regmap_config config = {
		.reg_bits = 16,
		.val_bits = 8,
		.reg_format_endian = REGMAP_ENDIAN_BIG,
		.max_register = P9222_MAX_REG,
	};
	struct device *dev = &client->dev;
	struct idtp9222 *rx;
	int ret;

	rx = devm_kzalloc(dev, sizeof(*rx), GFP_KERNEL);
	if (!rx)
		return -ENOMEM;

	ret = device_property_read_u8_array(dev, "idt,bpp-fod", rx->bpp_fod,
					    sizeof(rx->bpp_fod));
	if (ret)
		return dev_err_probe(dev, ret, "Missing BPP foreign object calibration\n");
	ret = device_property_read_u8_array(dev, "idt,epp-fod", rx->epp_fod,
					    sizeof(rx->epp_fod));
	if (ret)
		return dev_err_probe(dev, ret, "Missing EPP foreign object calibration\n");

	rx->regmap = devm_regmap_init_i2c(client, &config);
	if (IS_ERR(rx->regmap))
		return PTR_ERR(rx->regmap);
	rx->disable = devm_gpiod_get(dev, "disable", GPIOD_OUT_LOW);
	if (IS_ERR(rx->disable))
		return dev_err_probe(dev, PTR_ERR(rx->disable), "Missing disable GPIO\n");
	rx->detect = devm_gpiod_get(dev, "detect", GPIOD_IN);
	if (IS_ERR(rx->detect))
		return dev_err_probe(dev, PTR_ERR(rx->detect), "Missing detection GPIO\n");
	rx->detect_irq = gpiod_to_irq(rx->detect);
	if (rx->detect_irq < 0)
		return dev_err_probe(dev, rx->detect_irq, "Cannot map detection IRQ\n");

	/* The receiver's I2C interface is powered by the wireless field. */
	i2c_set_clientdata(client, rx);
	return 0;
}

static const struct of_device_id idtp9222_of_match[] = {
	{ .compatible = "idt,p9222" },
	{}
};
MODULE_DEVICE_TABLE(of, idtp9222_of_match);

static struct i2c_driver idtp9222_driver = {
	.driver = {
		.name = "idtp9222",
		.of_match_table = idtp9222_of_match,
	},
	.probe = idtp9222_probe,
};
module_i2c_driver(idtp9222_driver);

MODULE_DESCRIPTION("IDT P9222 Qi wireless power receiver");
MODULE_LICENSE("GPL");
