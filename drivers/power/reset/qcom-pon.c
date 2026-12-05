// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-18 Linaro Limited

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/reboot-mode.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#define PON_KPDPWR_RESIN_S1_TIMER	0x48
#define PON_S1_TIMER_MASK		GENMASK(3, 0)
#define PON_KPDPWR_RESIN_S2_CTL2	0x4b
#define PON_S2_RESET_ENABLE		BIT(7)
#define PON_S3_SRC			0x74
#define PON_S3_SRC_MASK			GENMASK(1, 0)
#define PON_S3_DBC_CTL			0x75
#define PON_S3_DBC_MASK			GENMASK(2, 0)
#define PON_S3_DBC_MAX_SECS		128
#define PON_SOFT_RB_SPARE		0x8f
#define PON_SEC_ACCESS			0xd0
#define PON_SEC_UNLOCK			0xa5

#define GEN1_REASON_SHIFT		2
#define GEN2_REASON_SHIFT		1

#define NO_REASON_SHIFT			0

struct qcom_pon_data {
	long reason_shift;
	bool has_s3;
	bool has_combo_s1;
};

struct qcom_pon {
	struct device *dev;
	struct regmap *regmap;
	struct reboot_mode_driver reboot_mode;
	long reason_shift;
};

static int qcom_pon_configure_s1(struct qcom_pon *pon)
{
	static const unsigned int delays_ms[] = {
		0, 32, 56, 80, 138, 184, 272, 408,
		608, 904, 1352, 2048, 3072, 4480, 6720, 10256,
	};
	struct device_node *node = pon->dev->of_node;
	unsigned int s1 = PON_KPDPWR_RESIN_S1_TIMER;
	unsigned int s2 = PON_KPDPWR_RESIN_S2_CTL2;
	unsigned int delay, value, index;
	int ret, enable_ret;
	bool enabled;

	if (!of_property_present(node, "qcom,kpdpwr-resin-s1-ms"))
		return 0;
	ret = of_property_read_u32(node, "qcom,kpdpwr-resin-s1-ms", &delay);
	if (ret)
		return ret;

	for (index = 0; index < ARRAY_SIZE(delays_ms); index++) {
		if (delay <= delays_ms[index])
			break;
	}
	if (index == ARRAY_SIZE(delays_ms))
		return -EINVAL;

	ret = regmap_read(pon->regmap, s1, &value);
	if (ret || (value & PON_S1_TIMER_MASK) == index)
		return ret;
	ret = regmap_read(pon->regmap, s2, &value);
	if (ret)
		return ret;
	enabled = value & PON_S2_RESET_ENABLE;
	if (enabled) {
		ret = regmap_clear_bits(pon->regmap, s2, PON_S2_RESET_ENABLE);
		if (ret)
			return ret;
		/* The reset sequencer needs time to stop before changing its timer. */
		usleep_range(100, 120);
	}

	ret = regmap_update_bits(pon->regmap, s1, PON_S1_TIMER_MASK, index);
	if (!enabled)
		return ret;
	enable_ret = regmap_set_bits(pon->regmap, s2, PON_S2_RESET_ENABLE);
	return ret ?: enable_ret;
}

static int qcom_pon_configure_s3(struct qcom_pon *pon)
{
	static const char * const sources[] = {
		"kpdpwr", "resin", "kpdpwr-and-resin", "kpdpwr-or-resin",
	};
	struct device_node *node = pon->dev->of_node;
	unsigned int reg, value, debounce, encoded;
	const char *source;
	int ret, index;

	if (of_property_present(node, "qcom,s3-debounce")) {
		ret = of_property_read_u32(node, "qcom,s3-debounce", &debounce);
		if (ret)
			return ret;
		if (debounce == 0)
			encoded = 0;
		else if (debounce >= 2 && is_power_of_2(debounce) &&
			 debounce <= PON_S3_DBC_MAX_SECS)
			encoded = ilog2(debounce);
		else
			return -EINVAL;

		reg = PON_S3_DBC_CTL;
		ret = regmap_read(pon->regmap, reg, &value);
		if (ret)
			return ret;
		if ((value & PON_S3_DBC_MASK) != encoded) {
			ret = regmap_write(pon->regmap, PON_SEC_ACCESS,
					   PON_SEC_UNLOCK);
			if (!ret)
				ret = regmap_write(pon->regmap, reg,
						   (value & ~PON_S3_DBC_MASK) |
						   encoded);
			/* The SPMI arbiter may restrict the peripheral to another EE. */
			if (ret && ret != -EPERM)
				return ret;
			if (ret == -EPERM) {
				unsigned int actual = value & PON_S3_DBC_MASK;

				dev_warn(pon->dev,
					 "S3 debounce remains %us, requested %us\n",
					 actual ? (1U << actual) : 0U, debounce);
			}
		}
	}

	if (!of_property_present(node, "qcom,s3-src"))
		return 0;
	ret = of_property_read_string(node, "qcom,s3-src", &source);
	if (ret)
		return ret;
	index = match_string(sources, ARRAY_SIZE(sources), source);
	if (index < 0)
		return index;

	/* The bootloader may already have programmed this write-once field. */
	reg = PON_S3_SRC;
	ret = regmap_update_bits(pon->regmap, reg, PON_S3_SRC_MASK, index);
	/* The SPMI arbiter may also restrict the peripheral to another EE. */
	if (ret && ret != -EPERM)
		return ret;
	ret = regmap_read(pon->regmap, reg, &value);
	if (ret)
		return ret;
	value &= PON_S3_SRC_MASK;
	if (value != (unsigned int)index)
		dev_warn(pon->dev, "S3 reset source remains %s, requested %s\n",
			 sources[value], source);

	return 0;
}

static int qcom_pon_reboot_mode_write(struct reboot_mode_driver *reboot,
				    unsigned int magic)
{
	struct qcom_pon *pon = container_of
			(reboot, struct qcom_pon, reboot_mode);
	int ret;

	ret = regmap_update_bits(pon->regmap,
				 PON_SOFT_RB_SPARE,
				 GENMASK(7, pon->reason_shift),
				 magic << pon->reason_shift);
	if (ret < 0)
		dev_err(pon->dev, "update reboot mode bits failed\n");

	return ret;
}

static int qcom_pon_probe(struct platform_device *pdev)
{
	struct regmap_config qcom_pon_regmap_config = {
		.reg_bits = 16,
		.val_bits = 8,
		.max_register = 0xff,
		.fast_io = true,
	};
	struct device *dev = &pdev->dev;
	struct spmi_subdevice *sub_sdev;
	struct spmi_device *sparent;
	const struct qcom_pon_data *data;
	struct qcom_pon *pon;
	int error;

	pon = devm_kzalloc_obj(&pdev->dev, *pon);
	if (!pon)
		return -ENOMEM;

	pon->dev = &pdev->dev;

	sparent = spmi_get_parent_spmi_device(dev);
	if (!sparent)
		return -ENODEV;

	sub_sdev = devm_spmi_subdevice_alloc_and_add(dev, sparent);
	if (IS_ERR(sub_sdev))
		return PTR_ERR(sub_sdev);

	error = device_property_read_u32(dev, "reg", &qcom_pon_regmap_config.reg_base);
	if (error)
		return error;

	pon->regmap = devm_regmap_init_spmi_ext(&sub_sdev->sdev, &qcom_pon_regmap_config);
	if (IS_ERR(pon->regmap))
		return PTR_ERR(pon->regmap);

	data = of_device_get_match_data(&pdev->dev);

	if (data->has_s3) {
		error = qcom_pon_configure_s3(pon);
		if (error)
			return dev_err_probe(&pdev->dev, error,
					     "Failed to configure S3 reset\n");
	}

	if (data->has_combo_s1) {
		error = qcom_pon_configure_s1(pon);
		if (error)
			return dev_err_probe(&pdev->dev, error,
					     "Failed to configure S1 timer\n");
	}

	if (data->reason_shift != NO_REASON_SHIFT) {
		pon->reboot_mode.dev = &pdev->dev;
		pon->reason_shift = data->reason_shift;
		pon->reboot_mode.write = qcom_pon_reboot_mode_write;
		error = devm_reboot_mode_register(&pdev->dev, &pon->reboot_mode);
		if (error) {
			dev_err(&pdev->dev, "can't register reboot mode\n");
			return error;
		}
	}

	platform_set_drvdata(pdev, pon);

	return devm_of_platform_populate(&pdev->dev);
}

static const struct qcom_pon_data pm8916_pon_data = {
	.reason_shift = GEN1_REASON_SHIFT,
};

static const struct qcom_pon_data pm8941_pon_data = {
	.reason_shift = NO_REASON_SHIFT,
};

static const struct qcom_pon_data pm8998_pon_data = {
	.reason_shift = GEN2_REASON_SHIFT,
	.has_s3 = true,
	.has_combo_s1 = true,
};

static const struct qcom_pon_data pm8150b_pon_data = {
	.reason_shift = NO_REASON_SHIFT,
	.has_s3 = true,
};

static const struct qcom_pon_data pmk8350_pon_data = {
	.reason_shift = GEN2_REASON_SHIFT,
};

static const struct of_device_id qcom_pon_id_table[] = {
	{ .compatible = "qcom,pm8916-pon", .data = &pm8916_pon_data },
	{ .compatible = "qcom,pm8941-pon", .data = &pm8941_pon_data },
	{ .compatible = "qcom,pms405-pon", .data = &pm8916_pon_data },
	{ .compatible = "qcom,pm8998-pon", .data = &pm8998_pon_data },
	{ .compatible = "qcom,pm8150b-pon", .data = &pm8150b_pon_data },
	{ .compatible = "qcom,pmk8350-pon", .data = &pmk8350_pon_data },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_pon_id_table);

static struct platform_driver qcom_pon_driver = {
	.probe = qcom_pon_probe,
	.driver = {
		.name = "qcom-pon",
		.of_match_table = qcom_pon_id_table,
	},
};
module_platform_driver(qcom_pon_driver);

MODULE_DESCRIPTION("Qualcomm Power On driver");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("SPMI");
