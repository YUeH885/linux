/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __Q6CORE_H__
#define __Q6CORE_H__

#include <linux/types.h>

struct q6core_svc_api_info {
	uint32_t service_id;
	uint32_t api_version;
	uint32_t api_branch_version;
};

struct firmware;

enum q6core_cal_kind {
	Q6CAL_KIND_ADM_TX = 1,
	Q6CAL_KIND_CVP_DEVCFG = 2,
	Q6CAL_KIND_CVP_PARAM = 3,
};

struct q6core_cal_blob {
	u32 topology_id;
	u32 aux_id;
	const u8 *data;
	size_t size;
	const struct firmware *fw;
};

int q6core_register_topology(u32 topology_id);
int q6core_cal_get(enum q6core_cal_kind kind, u32 profile_id,
		   struct q6core_cal_blob *out);
void q6core_cal_put(struct q6core_cal_blob *blob);
bool q6core_is_adsp_ready(void);
int q6core_get_svc_api_info(int svc_id, struct q6core_svc_api_info *ainfo);

#endif /* __Q6CORE_H__ */
