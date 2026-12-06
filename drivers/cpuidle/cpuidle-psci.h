/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __CPUIDLE_PSCI_H
#define __CPUIDLE_PSCI_H

struct device_node;
struct generic_pm_domain;

void psci_set_domain_state(struct generic_pm_domain *pd, unsigned int state_idx,
			   u32 state, int epoch);
#ifdef CONFIG_ARM_PSCI_CPUIDLE_DOMAIN
int psci_get_domain_epoch(void);
#else
static inline int psci_get_domain_epoch(void) { return 0; }
#endif
int psci_dt_parse_state_node(struct device_node *np, u32 *state);

#endif /* __CPUIDLE_PSCI_H */
