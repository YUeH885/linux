/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef __IRIS_HFI_GEN1_H__
#define __IRIS_HFI_GEN1_H__

#include "iris_hfi_gen1_defines.h"
#include "iris_instance.h"

struct iris_core;

#define to_iris_inst_hfi_gen1(ptr) \
	container_of(ptr, struct iris_inst_hfi_gen1, inst)

struct iris_inst_hfi_gen1 {
	struct iris_inst inst;
	struct hfi_buffer_requirements buffer_requirements[HFI_BUFFER_INTERNAL_RECON + 1];
	struct completion initial_src_change;
	bool output_stopping;
	bool primary_output;
	u8 *initial_hdr;
	size_t initial_hdr_size;
	void *merged_input_kvaddr;
	dma_addr_t merged_input_dma;
	size_t merged_input_alloc_size;
	u32 merged_input_tag;
	bool merged_input_active;
};

void iris_hfi_gen1_free_merged_input(struct iris_inst *inst);

int iris_hfi_gen1_parse_caps(struct iris_core *core,
			     const struct hfi_msg_sys_init_done_pkt *pkt);

void iris_hfi_gen1_init_inst_caps(struct iris_inst *inst);

u32 iris_hfi_gen1_get_buffer_size(struct iris_inst *inst, enum iris_buffer_type type);
u32 iris_hfi_gen1_get_buffer_count(struct iris_inst *inst, enum iris_buffer_type type);
void iris_hfi_gen1_sys_ops_init(struct iris_core *core);
void iris_hfi_gen1_response_handler(struct iris_core *core);

#endif
