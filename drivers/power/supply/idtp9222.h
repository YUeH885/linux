/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IDTP9222_H
#define _IDTP9222_H

#include <linux/err.h>
#include <linux/kconfig.h>

struct device;
struct idtp9222;

struct idtp9222_profile {
	int voltage_uv;
	int current_ua;
};

#if IS_REACHABLE(CONFIG_CHARGER_IDTP9222)
struct idtp9222 *devm_idtp9222_get(struct device *dev, const char *property);
int idtp9222_detect_irq(struct idtp9222 *rx);
bool idtp9222_detected(struct idtp9222 *rx);
int idtp9222_set_disabled(struct idtp9222 *rx, bool disabled);
int idtp9222_configure(struct idtp9222 *rx, struct idtp9222_profile *limits);
int idtp9222_report_full(struct idtp9222 *rx);
int idtp9222_end_overheat(struct idtp9222 *rx);
int idtp9222_restart(struct idtp9222 *rx);
bool idtp9222_reverse_voltage(struct idtp9222 *rx);
#else
static inline struct idtp9222 *
devm_idtp9222_get(struct device *dev, const char *property)
{
	return ERR_PTR(-ENODEV);
}

static inline int idtp9222_detect_irq(struct idtp9222 *rx)
{
	return -ENODEV;
}

static inline bool idtp9222_detected(struct idtp9222 *rx)
{
	return false;
}

static inline int idtp9222_set_disabled(struct idtp9222 *rx, bool disabled)
{
	return -ENODEV;
}

static inline int idtp9222_configure(struct idtp9222 *rx,
				     struct idtp9222_profile *limits)
{
	return -ENODEV;
}

static inline int idtp9222_report_full(struct idtp9222 *rx)
{
	return -ENODEV;
}

static inline int idtp9222_end_overheat(struct idtp9222 *rx)
{
	return -ENODEV;
}

static inline int idtp9222_restart(struct idtp9222 *rx)
{
	return -ENODEV;
}

static inline bool idtp9222_reverse_voltage(struct idtp9222 *rx)
{
	return false;
}
#endif

#endif
