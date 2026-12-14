// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SMP2P sleep state notifier for remote subsystems (e.g. SLPI SEE).
 */

#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/qcom/smem_state.h>
#include <linux/suspend.h>

struct smp2p_sleepstate {
	struct device *dev;
	struct qcom_smem_state *state;
	struct notifier_block pm_nb;
	u32 awake_bit;
};

static int smp2p_sleepstate_pm_notifier(struct notifier_block *nb,
					unsigned long event, void *unused)
{
	struct smp2p_sleepstate *ss = container_of(nb, struct smp2p_sleepstate, pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		qcom_smem_state_update_bits(ss->state, ss->awake_bit, 0);
		break;
	case PM_POST_SUSPEND:
		qcom_smem_state_update_bits(ss->state, ss->awake_bit, ss->awake_bit);
		break;
	}

	return NOTIFY_DONE;
}

static void smp2p_sleepstate_unregister_pm(void *data)
{
	struct smp2p_sleepstate *ss = data;

	unregister_pm_notifier(&ss->pm_nb);
}

static irqreturn_t smp2p_sleepstate_irq(int irq, void *data)
{
	struct smp2p_sleepstate *ss = data;

	pm_wakeup_event(ss->dev, 200);
	return IRQ_HANDLED;
}

static int smp2p_sleepstate_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct smp2p_sleepstate *ss;
	unsigned int bit;
	int irq, ret;

	ss = devm_kzalloc(dev, sizeof(*ss), GFP_KERNEL);
	if (!ss)
		return -ENOMEM;

	ss->dev = dev;
	ss->state = devm_qcom_smem_state_get(dev, NULL, &bit);
	if (IS_ERR(ss->state))
		return PTR_ERR(ss->state);

	if (bit >= 32)
		return -EINVAL;
	ss->awake_bit = BIT(bit);

	/* Inform the remote subsystem that APPS is awake so it avoids wake kicks. */
	ret = qcom_smem_state_update_bits(ss->state, ss->awake_bit, ss->awake_bit);
	if (ret)
		return ret;

	ss->pm_nb.notifier_call = smp2p_sleepstate_pm_notifier;
	ss->pm_nb.priority = INT_MAX;
	ret = register_pm_notifier(&ss->pm_nb);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, smp2p_sleepstate_unregister_pm, ss);
	if (ret)
		return ret;

	irq = platform_get_irq_byname(pdev, "smp2p-sleepstate-in");
	if (irq < 0)
		return irq;

	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, irq, NULL, smp2p_sleepstate_irq,
					 IRQF_ONESHOT, "smp2p-sleepstate", ss);
}

static const struct of_device_id smp2p_sleepstate_of_match[] = {
	{ .compatible = "qcom,smp2p-sleepstate" },
	{}
};
MODULE_DEVICE_TABLE(of, smp2p_sleepstate_of_match);

static struct platform_driver smp2p_sleepstate_driver = {
	.probe = smp2p_sleepstate_probe,
	.driver = {
		.name = "qcom-smp2p-sleepstate",
		.of_match_table = smp2p_sleepstate_of_match,
	},
};
module_platform_driver(smp2p_sleepstate_driver);

MODULE_DESCRIPTION("Qualcomm SMP2P sleep state notifier");
MODULE_LICENSE("GPL");
