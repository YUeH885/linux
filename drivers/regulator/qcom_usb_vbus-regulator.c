// SPDX-License-Identifier: GPL-2.0-only
//
// Qualcomm PMIC VBUS output regulator driver
//
// Copyright (c) 2020, The Linux Foundation. All rights reserved.

#include <linux/module.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/regmap.h>

#define CMD_OTG				0x40
#define OTG_EN				BIT(0)
#define FAST_ROLE_SWAP_CMD		BIT(1)
#define FSW_SEL				0x50
#define FSW_OTG_800_KHZ			0x0b
#define OTG_CURRENT_LIMIT_CFG		0x52
#define OTG_CURRENT_LIMIT_MASK		GENMASK(2, 0)
#define OTG_CFG				0x53
#define OTG_EN_SRC_CFG			BIT(1)
#define OTG_FAULT_CONDITION_CFG		0x56
#define USBIN_MID_COMP_FAULT_EN		BIT(5)
#define USBIN_COLLAPSE_FAULT_EN		BIT(4)
#define USBIN_OTG_FAULTS		(USBIN_MID_COMP_FAULT_EN | \
					 USBIN_COLLAPSE_FAULT_EN)

#define PM4125_VBOOST_EN		0x50
#define PM4125_VBOOST_SEL		0x52
#define PM4125_VBOOST_CFG_MASK		GENMASK(1, 0)
#define PM4125_VBOOST_CFG		0x56
#define PM4125_VBOOST_EN_SRC_CFG	BIT(0)

struct qcom_usb_vbus_reg_data {
	u16 cmd_otg;
	u16 otg_cfg;
	u8  otg_en_src_cfg;
	u16 csel_reg;
	u8 csel_mask;
	const unsigned int *curr_table;
	unsigned int n_current_limits;
	u16 vsel_reg;
	u8 vsel_mask;
	const unsigned int *volt_table;
	unsigned int n_voltages;
	const struct regulator_ops *ops;
};

static const unsigned int curr_table[] = {
	500000, 1000000, 1500000, 2000000, 2500000, 3000000,
};

static const unsigned int pm4125_vboost_table[] = {
	4250000, 4500000, 4750000, 5000000,
};

static const struct regulator_ops qcom_usb_vbus_reg_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
};

static int alphaplus_vbus_configure_faults(struct regmap *regmap,
					  unsigned int base, bool sourcing)
{
	/* USBIN faults describe the input path and are suppressed during OTG. */
	return regmap_assign_bits(regmap, base + OTG_FAULT_CONDITION_CFG,
				  USBIN_OTG_FAULTS, !sourcing);
}

static int alphaplus_vbus_set(struct regulator_dev *rdev, bool enable)
{
	struct regmap *regmap = rdev_get_regmap(rdev);
	unsigned int cmd_otg = rdev->desc->enable_reg;
	unsigned int base = cmd_otg - CMD_OTG;
	int ret;

	if (enable) {
		ret = regmap_write(regmap, base + FSW_SEL, FSW_OTG_800_KHZ);
		if (ret)
			return ret;
		ret = alphaplus_vbus_configure_faults(regmap, base, true);
		if (ret)
			return ret;
	}

	/* LG uses the fast role swap slew rate when sourcing VBUS. */
	ret = regmap_assign_bits(regmap, cmd_otg, OTG_EN | FAST_ROLE_SWAP_CMD,
				 enable);
	if (ret) {
		if (enable)
			alphaplus_vbus_configure_faults(regmap, base, false);
		return ret;
	}

	ret = regmap_assign_bits(regmap, base + OTG_CFG, OTG_EN_SRC_CFG, enable);
	if (ret)
		dev_warn(rdev_get_dev(rdev), "Failed to set OTG enable source: %d\n", ret);
	if (!enable) {
		ret = alphaplus_vbus_configure_faults(regmap, base, false);
		if (ret)
			dev_warn(rdev_get_dev(rdev),
				 "Failed to restore OTG fault detection: %d\n", ret);
	}

	return 0;
}

static int alphaplus_vbus_enable(struct regulator_dev *rdev)
{
	return alphaplus_vbus_set(rdev, true);
}

static int alphaplus_vbus_disable(struct regulator_dev *rdev)
{
	return alphaplus_vbus_set(rdev, false);
}

static const struct regulator_ops alphaplus_vbus_ops = {
	.enable = alphaplus_vbus_enable,
	.disable = alphaplus_vbus_disable,
	.is_enabled = regulator_is_enabled_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
};

static int alphaplus_vbus_init(struct regmap *regmap, unsigned int base)
{
	unsigned int cmd;
	int ret;

	ret = regmap_read(regmap, base + CMD_OTG, &cmd);
	if (ret)
		return ret;
	ret = alphaplus_vbus_configure_faults(regmap, base, cmd & OTG_EN);
	if (ret || (cmd & OTG_EN))
		return ret;

	ret = regmap_clear_bits(regmap, base + CMD_OTG, FAST_ROLE_SWAP_CMD);
	if (ret)
		return ret;
	return regmap_clear_bits(regmap, base + OTG_CFG, OTG_EN_SRC_CFG);
}

static const struct qcom_usb_vbus_reg_data pm8150b_data = {
	.cmd_otg = CMD_OTG,
	.otg_cfg = OTG_CFG,
	.otg_en_src_cfg = OTG_EN_SRC_CFG,
	.csel_reg = OTG_CURRENT_LIMIT_CFG,
	.csel_mask = OTG_CURRENT_LIMIT_MASK,
	.curr_table = curr_table,
	.n_current_limits = ARRAY_SIZE(curr_table),
	.ops = &qcom_usb_vbus_reg_ops,
};

static const struct regulator_ops qcom_usb_vbus_pm4125_reg_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.list_voltage = regulator_list_voltage_table,
};

static const struct qcom_usb_vbus_reg_data pm4125_data = {
	.cmd_otg = PM4125_VBOOST_EN,
	.otg_cfg = PM4125_VBOOST_CFG,
	.otg_en_src_cfg = PM4125_VBOOST_EN_SRC_CFG,
	.vsel_reg = PM4125_VBOOST_SEL,
	.vsel_mask = PM4125_VBOOST_CFG_MASK,
	.volt_table = pm4125_vboost_table,
	.n_voltages = ARRAY_SIZE(pm4125_vboost_table),
	.ops = &qcom_usb_vbus_pm4125_reg_ops,
};

static int qcom_usb_vbus_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct qcom_usb_vbus_reg_data *data;
	struct regulator_dev *rdev;
	struct regulator_desc *rdesc;
	struct regmap *regmap;
	struct regulator_config config = { };
	struct regulator_init_data *init_data;
	int ret;
	u32 base;

	ret = of_property_read_u32(dev->of_node, "reg", &base);
	if (ret < 0) {
		dev_err(dev, "no base address found\n");
		return ret;
	}

	data = of_device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap) {
		dev_err(dev, "Failed to get regmap\n");
		return -ENOENT;
	}

	rdesc = devm_kzalloc(dev, sizeof(*rdesc), GFP_KERNEL);
	if (!rdesc)
		return -ENOMEM;

	rdesc->name = "usb_vbus";
	rdesc->ops = data->ops;
	rdesc->owner = THIS_MODULE;
	rdesc->type = REGULATOR_VOLTAGE;
	rdesc->enable_reg = base + data->cmd_otg;
	rdesc->enable_mask = OTG_EN;
	if (data == &pm8150b_data && of_machine_is_compatible("lg,alphaplus")) {
		ret = alphaplus_vbus_init(regmap, base);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to initialize OTG\n");
		rdesc->ops = &alphaplus_vbus_ops;
	} else {
		/* Disable HW logic for VBUS enable. */
		regmap_clear_bits(regmap, base + data->otg_cfg, data->otg_en_src_cfg);
	}

	if (data->curr_table) {
		rdesc->curr_table = data->curr_table;
		rdesc->n_current_limits = data->n_current_limits;
		rdesc->csel_reg = base + data->csel_reg;
		rdesc->csel_mask = data->csel_mask;
	}

	if (data->volt_table) {
		rdesc->volt_table = data->volt_table;
		rdesc->n_voltages = data->n_voltages;
		rdesc->vsel_reg = base + data->vsel_reg;
		rdesc->vsel_mask = data->vsel_mask;
	}

	init_data = of_get_regulator_init_data(dev, dev->of_node, rdesc);
	if (!init_data)
		return -ENOMEM;

	config.dev = dev;
	config.init_data = init_data;
	config.of_node = dev->of_node;
	config.regmap = regmap;

	rdev = devm_regulator_register(dev, rdesc, &config);
	if (IS_ERR(rdev)) {
		ret = PTR_ERR(rdev);
		dev_err(dev, "not able to register vbus reg %d\n", ret);
		return ret;
	}

	return 0;
}

static const struct of_device_id qcom_usb_vbus_regulator_match[] = {
	{ .compatible = "qcom,pm8150b-vbus-reg", .data = &pm8150b_data },
	{ .compatible = "qcom,pm4125-vbus-reg",  .data = &pm4125_data },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_usb_vbus_regulator_match);

static struct platform_driver qcom_usb_vbus_regulator_driver = {
	.driver		= {
		.name	= "qcom-usb-vbus-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = qcom_usb_vbus_regulator_match,
	},
	.probe		= qcom_usb_vbus_regulator_probe,
};
module_platform_driver(qcom_usb_vbus_regulator_driver);

MODULE_DESCRIPTION("Qualcomm USB vbus regulator driver");
MODULE_LICENSE("GPL v2");
