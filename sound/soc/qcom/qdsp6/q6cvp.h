/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

struct q6voice_session;

#define Q6CVP_TOPOLOGY_TX_SM_ECNS	0x00010F71
#define Q6CVP_TOPOLOGY_RX_DEFAULT	0x00010F77

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topology_id,
					     u32 rx_topology_id);
int q6cvp_set_dev_channels(struct q6voice_session *cvp, u16 tx_channels,
			   u16 rx_channels);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_register_dev_cfg(struct q6voice_session *cvp, u32 mem_handle,
			   phys_addr_t dsp_addr, size_t size);
int q6cvp_deregister_dev_cfg(struct q6voice_session *cvp);
int q6cvp_set_params(struct q6voice_session *cvp, u32 mem_handle,
		     phys_addr_t dsp_addr, size_t size);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

#endif /*_Q6_CVP_H */
