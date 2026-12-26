// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/thermal.h>

#define BCL_STATUS		0x08
#define BCL_MONITOR_EN		0x46
#define BCL_MONITOR_EN_BIT	BIT(7)
#define BCL_IBAT_HIGH		0x4b
#define BCL_IBAT_SCALE_UA	78127
#define BCL_IBAT_MIN_UA		39064
#define BCL_IBAT_MAX_UA		5000127
#define BCL_NUM_LEVELS		3
#define BCL_CXSD_BLOCK_LATENCY_US	100

struct qcom_bcl {
	struct regmap *regmap;
	struct mutex lock;
	struct pm_qos_request pm_qos;
	unsigned int status_reg;
};

struct qcom_bcl_level {
	struct qcom_bcl *bcl;
	unsigned int mask;
};

static void qcom_bcl_remove_qos(void *data)
{
	cpu_latency_qos_remove_request(data);
}

static void qcom_bcl_disable_irq_wake(void *data)
{
	disable_irq_wake((unsigned long)data);
}

static int qcom_bcl_get_temp(struct thermal_zone_device *zone, int *temp)
{
	struct qcom_bcl_level *level = thermal_zone_device_priv(zone);
	struct qcom_bcl *bcl = level->bcl;
	unsigned int status;
	int ret;

	mutex_lock(&bcl->lock);
	/* Prevent cluster CXSD while issuing SPMI transactions to PM8150B. */
	cpu_latency_qos_update_request(&bcl->pm_qos, BCL_CXSD_BLOCK_LATENCY_US);
	ret = regmap_read(bcl->regmap, bcl->status_reg, &status);
	cpu_latency_qos_update_request(&bcl->pm_qos, PM_QOS_DEFAULT_VALUE);
	mutex_unlock(&bcl->lock);
	if (ret)
		return ret;

	*temp = !!(status & level->mask);
	return 0;
}

static const struct thermal_zone_device_ops qcom_bcl_ops = {
	.get_temp = qcom_bcl_get_temp,
};

static irqreturn_t qcom_bcl_irq(int irq, void *data)
{
	struct thermal_zone_device *zone = data;

	thermal_zone_device_update(zone, THERMAL_TRIP_VIOLATED);
	return IRQ_HANDLED;
}

static int qcom_bcl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *zone;
	struct qcom_bcl_level *levels;
	struct qcom_bcl *bcl;
	struct regmap *regmap;
	u32 ibat_limits[2];
	u8 ibat_thresholds[2];
	u32 base;
	int ret, irq, i;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return -ENODEV;

	ret = device_property_read_u32(dev, "reg", &base);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read register base\n");
	ret = device_property_read_u32_array(dev, "qcom,ibat-limits-microamp",
					     ibat_limits, ARRAY_SIZE(ibat_limits));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read battery current limits\n");
	if (ibat_limits[0] < BCL_IBAT_MIN_UA || ibat_limits[0] > BCL_IBAT_MAX_UA ||
	    ibat_limits[1] < BCL_IBAT_MIN_UA || ibat_limits[1] > BCL_IBAT_MAX_UA ||
	    ibat_limits[0] > ibat_limits[1])
		return dev_err_probe(dev, -EINVAL, "Invalid battery current limits\n");

	bcl = devm_kzalloc(dev, sizeof(*bcl), GFP_KERNEL);
	if (!bcl)
		return -ENOMEM;
	bcl->regmap = regmap;
	bcl->status_reg = base + BCL_STATUS;
	mutex_init(&bcl->lock);
	cpu_latency_qos_add_request(&bcl->pm_qos, PM_QOS_DEFAULT_VALUE);
	ret = devm_add_action_or_reset(dev, qcom_bcl_remove_qos, &bcl->pm_qos);
	if (ret)
		return ret;

	levels = devm_kcalloc(dev, BCL_NUM_LEVELS, sizeof(*levels), GFP_KERNEL);
	if (!levels)
		return -ENOMEM;

	/* The threshold registers use half of the battery current ADC step. */
	for (i = 0; i < ARRAY_SIZE(ibat_thresholds); i++)
		ibat_thresholds[i] = 2 * ibat_limits[i] / BCL_IBAT_SCALE_UA;
	ret = regmap_bulk_write(regmap, base + BCL_IBAT_HIGH, ibat_thresholds,
				sizeof(ibat_thresholds));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set battery current limits\n");

	ret = regmap_set_bits(regmap, base + BCL_MONITOR_EN, BCL_MONITOR_EN_BIT);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable BCL monitoring\n");

	for (i = 0; i < BCL_NUM_LEVELS; i++) {
		irq = platform_get_irq(pdev, i);
		if (irq < 0)
			return irq;
		levels[i].bcl = bcl;
		levels[i].mask = BIT(i);
		zone = devm_thermal_of_zone_register(dev, i, &levels[i], &qcom_bcl_ops);
		if (IS_ERR(zone))
			return dev_err_probe(dev, PTR_ERR(zone),
					     "Failed to register BCL level %d\n", i);

		ret = devm_request_threaded_irq(dev, irq, NULL, qcom_bcl_irq, IRQF_ONESHOT,
						thermal_zone_device_type(zone), zone);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to request BCL level %d IRQ\n", i);

		if (!enable_irq_wake(irq)) {
			ret = devm_add_action_or_reset(dev, qcom_bcl_disable_irq_wake,
						       (void *)(unsigned long)irq);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static const struct of_device_id qcom_bcl_of_match[] = {
	{ .compatible = "qcom,pm8150b-bcl" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_bcl_of_match);

static struct platform_driver qcom_bcl_driver = {
	.probe = qcom_bcl_probe,
	.driver = {
		.name = "qcom-spmi-bcl",
		.of_match_table = qcom_bcl_of_match,
	},
};
module_platform_driver(qcom_bcl_driver);

MODULE_DESCRIPTION("Qualcomm SPMI PMIC Battery Current Limiting driver");
MODULE_LICENSE("GPL");
