// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/dma-mapping.h>
#include <linux/hash.h>
#include <linux/sizes.h>
#include <linux/soc/qcom/llcc-qcom.h>
#include <media/v4l2-mem2mem.h>

#include "iris_buffer.h"
#include "iris_hfi_gen1.h"
#include "iris_hfi_gen1_defines.h"
#include "iris_instance.h"
#include "iris_vpu_buffer.h"

static unsigned int fw_debug = BIT(3) | BIT(4);
module_param(fw_debug, uint, 0444);
MODULE_PARM_DESC(fw_debug, "HFI Gen1 firmware debug message mask");

static u32 iris_hfi_gen1_buf_type_from_driver(enum iris_buffer_type buffer_type)
{
	switch (buffer_type) {
	case BUF_INPUT:
		return HFI_BUFFER_INPUT;
	case BUF_OUTPUT:
		return HFI_BUFFER_OUTPUT;
	case BUF_PERSIST:
		return HFI_BUFFER_INTERNAL_PERSIST_1;
	case BUF_BIN:
		return HFI_BUFFER_INTERNAL_SCRATCH;
	case BUF_SCRATCH_1:
		return HFI_BUFFER_INTERNAL_SCRATCH_1;
	case BUF_SCRATCH_2:
		return HFI_BUFFER_INTERNAL_SCRATCH_2;
	case BUF_ARP:
		return HFI_BUFFER_INTERNAL_PERSIST;
	default:
		return -EINVAL;
	}
}

u32 iris_hfi_gen1_get_buffer_size(struct iris_inst *inst, enum iris_buffer_type type)
{
	struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);
	u32 hfi_type, size;

	hfi_type = type == BUF_DPB ? HFI_BUFFER_OUTPUT : iris_hfi_gen1_buf_type_from_driver(type);
	if (hfi_type > HFI_BUFFER_INTERNAL_RECON)
		return 0;

	size = inst_hfi->buffer_requirements[hfi_type].size;
	if (type == BUF_DPB)
		return max_t(u32, size, iris_get_buffer_size(inst, type));

	return size;
}

u32 iris_hfi_gen1_get_buffer_count(struct iris_inst *inst, enum iris_buffer_type type)
{
	struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);
	struct hfi_buffer_requirements *req;
	u32 hfi_type, count;

	if (type == BUF_DPB && inst_hfi->primary_output)
		return 0;

	hfi_type = type == BUF_DPB ? HFI_BUFFER_OUTPUT : iris_hfi_gen1_buf_type_from_driver(type);
	if (hfi_type > HFI_BUFFER_INTERNAL_RECON)
		return 0;

	req = &inst_hfi->buffer_requirements[hfi_type];
	/* HFI 4XX leaves the host-minimum word uninitialized for encoder scratch. */
	count = req->count_actual;
	if (type == BUF_DPB)
		return max_t(u32, max(count, req->hold_count), iris_vpu_buf_count(inst, type));

	return count;
}

static int iris_hfi_gen1_session_get_buffer_requirements(struct iris_inst *inst)
{
	struct hfi_session_get_property_pkt pkt = {
		.shdr.hdr.size = sizeof(pkt),
		.shdr.hdr.pkt_type = HFI_CMD_SESSION_GET_PROPERTY,
		.shdr.session_id = inst->session_id,
		.num_properties = 1,
		.data = HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS,
	};
	int ret;

	if (!inst->core->iris_firmware_data->hfi_4xx)
		return 0;

	reinit_completion(&inst->completion);
	ret = iris_hfi_queue_cmd_write(inst->core, &pkt, sizeof(pkt));
	if (ret)
		return ret;

	return iris_wait_for_session_response(inst, false);
}

static int iris_hfi_gen1_sys_init(struct iris_core *core)
{
	struct hfi_sys_init_pkt sys_init_pkt;
	struct {
		struct hfi_pkt_hdr hdr;
		u32 num_properties;
		u32 property;
		u32 mask;
		u32 mode;
	} debug_pkt = {
		.hdr.size = sizeof(debug_pkt),
		.hdr.pkt_type = HFI_CMD_SYS_SET_PROPERTY,
		.num_properties = 1,
		.property = HFI_PROPERTY_SYS_DEBUG_CONFIG,
		.mask = fw_debug,
		.mode = 1,
	};
	int ret;

	sys_init_pkt.hdr.size = sizeof(sys_init_pkt);
	sys_init_pkt.hdr.pkt_type = HFI_CMD_SYS_INIT;
	sys_init_pkt.arch_type = HFI_VIDEO_ARCH_OX;

	ret = iris_hfi_queue_cmd_write_locked(core, &sys_init_pkt, sys_init_pkt.hdr.size);
	if (ret)
		return ret;

	return iris_hfi_queue_cmd_write_locked(core, &debug_pkt, sizeof(debug_pkt));
}

static int iris_hfi_gen1_sys_image_version(struct iris_core *core)
{
	struct hfi_sys_get_property_pkt packet;

	packet.hdr.size = sizeof(packet);
	packet.hdr.pkt_type = HFI_CMD_SYS_GET_PROPERTY;
	packet.num_properties = 1;
	packet.data = HFI_PROPERTY_SYS_IMAGE_VERSION;

	return iris_hfi_queue_cmd_write_locked(core, &packet, packet.hdr.size);
}

static int iris_hfi_gen1_sys_interframe_powercollapse(struct iris_core *core)
{
	struct hfi_sys_set_property_pkt *pkt;
	struct hfi_enable *hfi;
	u32 packet_size;
	int ret;

	packet_size = struct_size(pkt, data, 1) + sizeof(*hfi);
	pkt = kzalloc(packet_size, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	hfi = (struct hfi_enable *)&pkt->data[1];

	pkt->hdr.size = packet_size;
	pkt->hdr.pkt_type = HFI_CMD_SYS_SET_PROPERTY;
	pkt->num_properties = 1;
	pkt->data[0] = HFI_PROPERTY_SYS_CODEC_POWER_PLANE_CTRL;
	hfi->enable = true;

	ret = iris_hfi_queue_cmd_write_locked(core, pkt, pkt->hdr.size);
	kfree(pkt);

	return ret;
}

static int iris_hfi_gen1_sys_set_subcaches(struct iris_core *core)
{
	struct hfi_resource_syscache_info_type *sc_info;
	struct hfi_sys_set_resource_pkt *pkt;
	u32 pkt_size;
	u32 i;
	int ret;

	if (!core->llcc_activated || !core->llcc_count)
		return 0;

	pkt_size = sizeof(*pkt) + sizeof(*sc_info) +
		   core->llcc_count * sizeof(sc_info->rg_subcache_entries[0]);
	pkt = kzalloc(pkt_size, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	pkt->hdr.size = pkt_size;
	pkt->hdr.pkt_type = HFI_CMD_SYS_SET_RESOURCE;
	pkt->resource_handle = hash32_ptr(core->llcc_slices);
	pkt->resource_type = HFI_RESOURCE_SYSCACHE;

	sc_info = (struct hfi_resource_syscache_info_type *)pkt->resource_data;
	sc_info->num_entries = core->llcc_count;
	for (i = 0; i < core->llcc_count; i++) {
		sc_info->rg_subcache_entries[i].sc_id = llcc_get_slice_id(core->llcc_slices[i]);
		sc_info->rg_subcache_entries[i].size = llcc_get_slice_size(core->llcc_slices[i]);
	}

	ret = iris_hfi_queue_cmd_write_locked(core, pkt, pkt->hdr.size);
	kfree(pkt);

	return ret;
}

static int iris_hfi_gen1_sys_pc_prep(struct iris_core *core)
{
	struct hfi_sys_pc_prep_pkt pkt;

	pkt.hdr.size = sizeof(struct hfi_sys_pc_prep_pkt);
	pkt.hdr.pkt_type = HFI_CMD_SYS_PC_PREP;

	return iris_hfi_queue_cmd_write_locked(core, &pkt, pkt.hdr.size);
}

static int iris_hfi_gen1_session_open(struct iris_inst *inst)
{
	struct hfi_session_open_pkt packet;
	u32 codec = 0;
	int ret;

	if (inst->state != IRIS_INST_DEINIT)
		return -EALREADY;

	switch (inst->codec) {
	case V4L2_PIX_FMT_H264:
		codec = HFI_VIDEO_CODEC_H264;
		break;
	case V4L2_PIX_FMT_HEVC:
		codec = HFI_VIDEO_CODEC_HEVC;
		break;
	case V4L2_PIX_FMT_VP9:
		codec = HFI_VIDEO_CODEC_VP9;
		break;
	}

	packet.shdr.hdr.size = sizeof(struct hfi_session_open_pkt);
	packet.shdr.hdr.pkt_type = HFI_CMD_SYS_SESSION_INIT;
	packet.shdr.session_id = inst->session_id;

	if (inst->domain == DECODER)
		packet.session_domain = HFI_SESSION_TYPE_DEC;
	else
		packet.session_domain = HFI_SESSION_TYPE_ENC;

	packet.session_codec = codec;

	reinit_completion(&inst->completion);

	ret = iris_hfi_queue_cmd_write(inst->core, &packet, packet.shdr.hdr.size);
	if (ret)
		return ret;

	return iris_wait_for_session_response(inst, false);
}

static void iris_hfi_gen1_packet_session_cmd(struct iris_inst *inst,
					     struct hfi_session_pkt *packet,
					     u32 ptype)
{
	packet->shdr.hdr.size = sizeof(*packet);
	packet->shdr.hdr.pkt_type = ptype;
	packet->shdr.session_id = inst->session_id;
}

static void iris_hfi_gen1_free_initial_hdr(struct iris_inst *inst)
{
	struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);

	kfree(inst_hfi->initial_hdr);
	inst_hfi->initial_hdr = NULL;
	inst_hfi->initial_hdr_size = 0;
}

void iris_hfi_gen1_free_merged_input(struct iris_inst *inst)
{
	struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);

	if (!inst_hfi->merged_input_active)
		return;

	dma_free_coherent(inst->core->dev, inst_hfi->merged_input_alloc_size,
			  inst_hfi->merged_input_kvaddr, inst_hfi->merged_input_dma);
	inst_hfi->merged_input_kvaddr = NULL;
	inst_hfi->merged_input_dma = 0;
	inst_hfi->merged_input_alloc_size = 0;
	inst_hfi->merged_input_tag = U32_MAX;
	inst_hfi->merged_input_active = false;
}

static int iris_hfi_gen1_session_close(struct iris_inst *inst)
{
	struct hfi_session_pkt packet;
	int ret;

	iris_hfi_gen1_packet_session_cmd(inst, &packet, HFI_CMD_SYS_SESSION_END);

	ret = iris_hfi_queue_cmd_write(inst->core, &packet, packet.shdr.hdr.size);
	iris_hfi_gen1_free_initial_hdr(inst);
	iris_hfi_gen1_free_merged_input(inst);
	return ret;
}

static int iris_hfi_gen1_session_start(struct iris_inst *inst, u32 plane)
{
	struct iris_core *core = inst->core;
	struct hfi_session_pkt packet;
	int ret;

	if (inst->domain == ENCODER && core->iris_firmware_data->hfi_4xx) {
		if ((V4L2_TYPE_IS_OUTPUT(plane) && inst->state != IRIS_INST_OUTPUT_STREAMING) ||
		    (V4L2_TYPE_IS_CAPTURE(plane) && inst->state != IRIS_INST_INPUT_STREAMING))
			return 0;
	} else if (!V4L2_TYPE_IS_OUTPUT(plane)) {
		return 0;
	}

	if (inst->sub_state & IRIS_INST_SUB_LOAD_RESOURCES)
		return 0;

	reinit_completion(&inst->completion);
	iris_hfi_gen1_packet_session_cmd(inst, &packet, HFI_CMD_SESSION_LOAD_RESOURCES);

	ret = iris_hfi_queue_cmd_write(core, &packet, packet.shdr.hdr.size);
	if (ret)
		return ret;

	ret = iris_wait_for_session_response(inst, false);
	if (ret)
		return ret;

	/* Keep resource ownership visible if the following START command fails. */
	ret = iris_inst_change_sub_state(inst, 0, IRIS_INST_SUB_LOAD_RESOURCES);
	if (ret)
		return ret;

	reinit_completion(&inst->completion);
	iris_hfi_gen1_packet_session_cmd(inst, &packet, HFI_CMD_SESSION_START);

	ret = iris_hfi_queue_cmd_write(core, &packet, packet.shdr.hdr.size);
	if (ret)
		return ret;

	return iris_wait_for_session_response(inst, false);
}

static void iris_hfi_gen1_clear_capture_refs(struct iris_inst *inst)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
	unsigned int index;

	for (index = 0; index < q->max_num_buffers; index++) {
		struct vb2_buffer *vb = vb2_get_buffer(q, index);
		struct iris_buffer *buf;

		if (!vb)
			continue;

		buf = to_iris_buffer(to_vb2_v4l2_buffer(vb));
		buf->attr &= ~BUF_ATTR_READ_ONLY;
	}
}

static int iris_hfi_gen1_session_stop(struct iris_inst *inst, u32 plane)
{
	struct iris_inst_hfi_gen1 *inst_hfi_gen1 = to_iris_inst_hfi_gen1(inst);
	struct hfi_session_flush_pkt flush_pkt;
	struct iris_core *core = inst->core;
	struct hfi_session_pkt pkt;
	u32 flush_type = 0;
	int ret = 0;

	if (inst->domain == DECODER) {
		if (inst->state == IRIS_INST_STREAMING) {
			/*
			 * During DRC the firmware has already paused input, so
			 * HFI_FLUSH_OUTPUT preserves queued post-DRC input buffers.
			 * Otherwise flush all ports to avoid dynamic-mode output
			 * flush assertions while input is still active.
			 */
			if (V4L2_TYPE_IS_OUTPUT(plane) ||
			    !(inst->sub_state & IRIS_INST_SUB_DRC))
				flush_type = HFI_FLUSH_ALL;
			else
				flush_type = HFI_FLUSH_OUTPUT;

			reinit_completion(&inst->flush_completion);

			flush_pkt.shdr.hdr.size = sizeof(struct hfi_session_flush_pkt);
			flush_pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_FLUSH;
			flush_pkt.shdr.session_id = inst->session_id;
			flush_pkt.flush_type = flush_type;

			ret = iris_hfi_queue_cmd_write(core, &flush_pkt, flush_pkt.shdr.hdr.size);
			if (!ret) {
				inst->flush_responses_pending++;
				/* Wait drops inst->lock while capture buffers return. */
				inst_hfi_gen1->output_stopping = true;
				ret = iris_wait_for_session_response(inst, true);
				inst_hfi_gen1->output_stopping = false;
			}
		} else if (inst->sub_state & IRIS_INST_SUB_LOAD_RESOURCES) {
			reinit_completion(&inst->completion);
			iris_hfi_gen1_packet_session_cmd(inst, &pkt, HFI_CMD_SESSION_STOP);
			ret = iris_hfi_queue_cmd_write(core, &pkt, pkt.shdr.hdr.size);
			if (!ret)
				ret = iris_wait_for_session_response(inst, false);

			reinit_completion(&inst->completion);
			iris_hfi_gen1_packet_session_cmd(inst, &pkt,
							 HFI_CMD_SESSION_RELEASE_RESOURCES);
			ret = iris_hfi_queue_cmd_write(core, &pkt, pkt.shdr.hdr.size);
			if (!ret)
				ret = iris_wait_for_session_response(inst, false);

			iris_inst_change_sub_state(inst, IRIS_INST_SUB_LOAD_RESOURCES, 0);

			iris_helper_buffers_done(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
						 VB2_BUF_STATE_ERROR);
			iris_helper_buffers_done(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
						 VB2_BUF_STATE_ERROR);
		}
	} else {
		if (inst->sub_state & IRIS_INST_SUB_LOAD_RESOURCES) {
			reinit_completion(&inst->completion);
			iris_hfi_gen1_packet_session_cmd(inst, &pkt, HFI_CMD_SESSION_STOP);
			ret = iris_hfi_queue_cmd_write(core, &pkt, pkt.shdr.hdr.size);
			if (!ret)
				ret = iris_wait_for_session_response(inst, false);

			reinit_completion(&inst->completion);
			iris_hfi_gen1_packet_session_cmd(inst, &pkt,
							 HFI_CMD_SESSION_RELEASE_RESOURCES);
			ret = iris_hfi_queue_cmd_write(core, &pkt, pkt.shdr.hdr.size);
			if (!ret)
				ret = iris_wait_for_session_response(inst, false);

			iris_inst_change_sub_state(inst, IRIS_INST_SUB_LOAD_RESOURCES, 0);
		}

		iris_helper_buffers_done(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
					 VB2_BUF_STATE_ERROR);
		iris_helper_buffers_done(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
					 VB2_BUF_STATE_ERROR);
	}

	if (inst_hfi_gen1->primary_output &&
	    (V4L2_TYPE_IS_CAPTURE(plane) || flush_type == HFI_FLUSH_ALL))
		iris_hfi_gen1_clear_capture_refs(inst);

	if (V4L2_TYPE_IS_OUTPUT(plane) || flush_type == HFI_FLUSH_ALL) {
		iris_hfi_gen1_free_initial_hdr(inst);
		iris_hfi_gen1_free_merged_input(inst);
	}

	return ret;
}

static int iris_hfi_gen1_session_continue(struct iris_inst *inst, u32 plane)
{
	struct hfi_session_pkt packet;
	int ret;

	if (inst->core->iris_firmware_data->hfi_4xx) {
		/* HFI 4xx resumes both output streams with one command. */
		if (V4L2_TYPE_IS_CAPTURE(plane) &&
		    (inst->sub_state & IRIS_INST_SUB_INPUT_PAUSE))
			return 0;

		if (inst->sub_state & (IRIS_INST_SUB_DRC_LAST | IRIS_INST_SUB_FIRST_IPSC)) {
			ret = iris_queue_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
			if (ret)
				return ret;

			ret = iris_queue_deferred_buffers(inst, BUF_OUTPUT);
			if (ret)
				return ret;
		}
	}

	iris_hfi_gen1_packet_session_cmd(inst, &packet, HFI_CMD_SESSION_CONTINUE);

	return iris_hfi_queue_cmd_write(inst->core, &packet, packet.shdr.hdr.size);
}

static bool iris_hfi_gen1_is_non_vcl_only(u32 codec, const u8 *data, size_t size)
{
	size_t i = 0;
	bool found_nal = false;

	while (i + 3 < size) {
		size_t sc_len = 0;

		if (i + 4 <= size && data[i] == 0 && data[i + 1] == 0 &&
		    data[i + 2] == 0 && data[i + 3] == 1)
			sc_len = 4;
		else if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1)
			sc_len = 3;

		if (sc_len && i + sc_len < size) {
			u8 hdr = data[i + sc_len];

			found_nal = true;
			if (codec == V4L2_PIX_FMT_H264) {
				u8 nal_type = hdr & 0x1f;

				if (nal_type >= 1 && nal_type <= 5)
					return false;
			} else if (codec == V4L2_PIX_FMT_HEVC) {
				u8 nal_type = (hdr >> 1) & 0x3f;

				if (nal_type < 32)
					return false;
			}
			i += sc_len + 1;
			continue;
		}
		i++;
	}

	return found_nal;
}

static int iris_hfi_gen1_write_dec_etb(struct iris_inst *inst, dma_addr_t addr,
				       u32 alloc_len, u32 filled_len, u32 offset,
				       u32 tag, u64 ts_ns)
{
	struct hfi_session_empty_buffer_compressed_pkt com_ip_pkt = {0};
	u64 timestamp = div_u64(ts_ns, NSEC_PER_USEC);

	com_ip_pkt.shdr.hdr.size = sizeof(com_ip_pkt);
	com_ip_pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_EMPTY_BUFFER;
	com_ip_pkt.shdr.session_id = inst->session_id;
	com_ip_pkt.time_stamp_hi = upper_32_bits(timestamp);
	com_ip_pkt.time_stamp_lo = lower_32_bits(timestamp);
	com_ip_pkt.offset = offset;
	com_ip_pkt.alloc_len = alloc_len;
	com_ip_pkt.filled_len = filled_len;
	com_ip_pkt.input_tag = tag;
	com_ip_pkt.packet_buffer = addr;

	return iris_hfi_queue_cmd_write(inst->core, &com_ip_pkt,
					com_ip_pkt.shdr.hdr.size);
}

static int iris_hfi_gen1_stage_initial_hdr(struct iris_inst *inst,
					   struct iris_buffer *buf,
					   const u8 *data, size_t size)
{
	struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);
	u8 *new_hdr;

	if (size > SZ_256K || inst_hfi->initial_hdr_size > SZ_256K - size)
		return -E2BIG;

	new_hdr = krealloc(inst_hfi->initial_hdr,
			   inst_hfi->initial_hdr_size + size, GFP_KERNEL);
	if (!new_hdr)
		return -ENOMEM;

	memcpy(new_hdr + inst_hfi->initial_hdr_size, data, size);
	inst_hfi->initial_hdr = new_hdr;
	inst_hfi->initial_hdr_size += size;

	buf->attr &= ~BUF_ATTR_DEFERRED;
	buf->attr |= BUF_ATTR_DEQUEUED | BUF_ATTR_BUFFER_DONE;
	iris_vb2_buffer_done(inst, buf);

	return 0;
}

static int iris_hfi_gen1_submit_merged_input(struct iris_inst *inst,
					     const u8 *tail, size_t tail_len,
					     u32 tag, u64 ts_ns)
{
	struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);
	size_t total_len = inst_hfi->initial_hdr_size + tail_len;
	size_t alloc_size = PAGE_ALIGN(total_len);
	dma_addr_t dma_addr;
	void *kvaddr;
	int ret;

	kvaddr = dma_alloc_coherent(inst->core->dev, alloc_size, &dma_addr, GFP_KERNEL);
	if (!kvaddr)
		return -ENOMEM;

	memcpy(kvaddr, inst_hfi->initial_hdr, inst_hfi->initial_hdr_size);
	if (tail && tail_len)
		memcpy(kvaddr + inst_hfi->initial_hdr_size, tail, tail_len);

	ret = iris_hfi_gen1_write_dec_etb(inst, dma_addr, alloc_size, total_len,
					  0, tag, ts_ns);
	if (ret) {
		dma_free_coherent(inst->core->dev, alloc_size, kvaddr, dma_addr);
		return ret;
	}

	iris_hfi_gen1_free_initial_hdr(inst);
	inst_hfi->merged_input_kvaddr = kvaddr;
	inst_hfi->merged_input_dma = dma_addr;
	inst_hfi->merged_input_alloc_size = alloc_size;
	inst_hfi->merged_input_tag = tag;
	inst_hfi->merged_input_active = true;

	return 0;
}

static int iris_hfi_gen1_queue_input_buffer(struct iris_inst *inst, struct iris_buffer *buf)
{
	struct hfi_session_empty_buffer_uncompressed_pkt uncom_ip_pkt = {0};
	struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);
	u64 timestamp = div_u64(buf->timestamp, NSEC_PER_USEC);

	if (inst->domain == DECODER) {
		/*
		 * HFI 4XX stalls initial sequence detection if leading config/SEI
		 * NALUs arrive without a coded slice. Stage them until the first
		 * slice arrives and submit one combined buffer.
		 */
		if (inst->core->iris_firmware_data->hfi_4xx && !inst->fw_min_count &&
		    !inst_hfi->merged_input_active && buf->data_size &&
		    (inst->codec == V4L2_PIX_FMT_H264 ||
		     inst->codec == V4L2_PIX_FMT_HEVC) && inst->m2m_ctx) {
			struct vb2_buffer *vb2 =
				vb2_get_buffer(v4l2_m2m_get_src_vq(inst->m2m_ctx),
					       buf->index);
			const u8 *vaddr = vb2 ? vb2_plane_vaddr(vb2, 0) : NULL;

			if (vaddr) {
				const u8 *payload = vaddr + buf->data_offset;

				if (iris_hfi_gen1_is_non_vcl_only(inst->codec, payload,
								  buf->data_size)) {
					int ret = iris_hfi_gen1_stage_initial_hdr(inst, buf,
										  payload,
										  buf->data_size);
					if (ret != -E2BIG)
						return ret;
				}
				if (inst_hfi->initial_hdr_size)
					return iris_hfi_gen1_submit_merged_input(inst, payload,
										 buf->data_size,
										 buf->index,
										 buf->timestamp);
			}
		}

		return iris_hfi_gen1_write_dec_etb(inst, buf->device_addr,
						  buf->buffer_size, buf->data_size,
						  buf->data_offset, buf->index,
						  buf->timestamp);
	} else {
		uncom_ip_pkt.shdr.hdr.size =
			sizeof(struct hfi_session_empty_buffer_uncompressed_pkt);
		uncom_ip_pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_EMPTY_BUFFER;
		uncom_ip_pkt.shdr.session_id = inst->session_id;
		uncom_ip_pkt.time_stamp_hi = upper_32_bits(timestamp);
		uncom_ip_pkt.time_stamp_lo = lower_32_bits(timestamp);
		uncom_ip_pkt.view_id = 0;
		uncom_ip_pkt.flags = 0;
		uncom_ip_pkt.mark_target = 0;
		uncom_ip_pkt.mark_data = 0;
		uncom_ip_pkt.offset = buf->data_offset;
		uncom_ip_pkt.alloc_len = buf->buffer_size;
		uncom_ip_pkt.filled_len = buf->data_size;
		uncom_ip_pkt.input_tag = buf->index;
		uncom_ip_pkt.packet_buffer = buf->device_addr;
		return iris_hfi_queue_cmd_write(inst->core, &uncom_ip_pkt,
						uncom_ip_pkt.shdr.hdr.size);
	}
}

static int iris_hfi_gen1_queue_output_buffer(struct iris_inst *inst, struct iris_buffer *buf)
{
	struct hfi_session_fill_buffer_pkt op_pkt;

	op_pkt.shdr.hdr.size = sizeof(struct hfi_session_fill_buffer_pkt);
	op_pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_FILL_BUFFER;
	op_pkt.shdr.session_id = inst->session_id;
	op_pkt.output_tag = buf->index;
	op_pkt.packet_buffer = buf->device_addr;
	op_pkt.extradata_buffer = 0;
	op_pkt.alloc_len = buf->buffer_size;
	op_pkt.filled_len = buf->data_size;
	op_pkt.offset = buf->data_offset;
	op_pkt.data = 0;

	if (inst->domain == DECODER && buf->type == BUF_OUTPUT &&
	    !to_iris_inst_hfi_gen1(inst)->primary_output)
		op_pkt.stream_id = 1;
	else
		op_pkt.stream_id = 0;

	return iris_hfi_queue_cmd_write(inst->core, &op_pkt, op_pkt.shdr.hdr.size);
}

static int iris_hfi_gen1_queue_internal_buffer(struct iris_inst *inst, struct iris_buffer *buf)
{
	struct hfi_session_set_buffers_pkt *int_pkt;
	u32 buffer_type, i;
	u32 packet_size;
	int ret;

	packet_size = struct_size(int_pkt, buffer_info, 1);
	int_pkt = kzalloc(packet_size, GFP_KERNEL);
	if (!int_pkt)
		return -ENOMEM;

	int_pkt->shdr.hdr.pkt_type = HFI_CMD_SESSION_SET_BUFFERS;
	int_pkt->shdr.session_id = inst->session_id;
	int_pkt->buffer_size = buf->buffer_size;
	int_pkt->min_buffer_size = buf->buffer_size;
	int_pkt->num_buffers = 1;
	int_pkt->extradata_size = 0;
	int_pkt->shdr.hdr.size = packet_size;
	for (i = 0; i < int_pkt->num_buffers; i++)
		int_pkt->buffer_info[i] = buf->device_addr;
	buffer_type = iris_hfi_gen1_buf_type_from_driver(buf->type);
	if (buffer_type == -EINVAL) {
		ret = -EINVAL;
		goto exit;
	}

	int_pkt->buffer_type = buffer_type;
	ret = iris_hfi_queue_cmd_write(inst->core, int_pkt, int_pkt->shdr.hdr.size);

exit:
	kfree(int_pkt);

	return ret;
}

static int iris_hfi_gen1_session_queue_buffer(struct iris_inst *inst, struct iris_buffer *buf)
{
	switch (buf->type) {
	case BUF_INPUT:
		return iris_hfi_gen1_queue_input_buffer(inst, buf);
	case BUF_OUTPUT:
	case BUF_DPB:
		return iris_hfi_gen1_queue_output_buffer(inst, buf);
	case BUF_PERSIST:
	case BUF_BIN:
	case BUF_SCRATCH_1:
	case BUF_SCRATCH_2:
	case BUF_ARP:
		return iris_hfi_gen1_queue_internal_buffer(inst, buf);
	default:
		return -EINVAL;
	}
}

static int iris_hfi_gen1_session_unset_buffers(struct iris_inst *inst, struct iris_buffer *buf)
{
	struct hfi_session_release_buffer_pkt *pkt;
	u32 packet_size, buffer_type, i;
	int ret;

	buffer_type = iris_hfi_gen1_buf_type_from_driver(buf->type);
	if (buffer_type == -EINVAL)
		return -EINVAL;

	if (buffer_type == HFI_BUFFER_INPUT)
		return 0;

	packet_size = sizeof(*pkt) + sizeof(struct hfi_buffer_info);
	pkt = kzalloc(packet_size, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	pkt->shdr.hdr.pkt_type = HFI_CMD_SESSION_RELEASE_BUFFERS;
	pkt->shdr.session_id = inst->session_id;
	pkt->buffer_size = buf->buffer_size;
	pkt->num_buffers = 1;

	if (buffer_type == HFI_BUFFER_OUTPUT ||
	    buffer_type == HFI_BUFFER_OUTPUT2) {
		struct hfi_buffer_info *bi;

		bi = (struct hfi_buffer_info *)pkt->buffer_info;
		for (i = 0; i < pkt->num_buffers; i++) {
			bi->buffer_addr = buf->device_addr;
			bi->extradata_addr = 0;
		}
		pkt->shdr.hdr.size = packet_size;
	} else {
		for (i = 0; i < pkt->num_buffers; i++)
			pkt->buffer_info[i] = buf->device_addr;
		pkt->extradata_size = 0;
		pkt->shdr.hdr.size =
				sizeof(struct hfi_session_set_buffers_pkt) +
				((pkt->num_buffers) * sizeof(u32));
	}

	pkt->response_req = true;
	pkt->buffer_type = buffer_type;

	reinit_completion(&inst->completion);
	ret = iris_hfi_queue_cmd_write(inst->core, pkt, pkt->shdr.hdr.size);
	if (ret)
		goto exit;

	ret = iris_wait_for_session_response(inst, false);
	if (!ret)
		iris_destroy_internal_buffer(inst, buf);

exit:
	kfree(pkt);

	return ret;
}

static int iris_hfi_gen1_session_drain(struct iris_inst *inst, u32 plane)
{
	if (inst->domain == DECODER) {
		struct iris_inst_hfi_gen1 *inst_hfi = to_iris_inst_hfi_gen1(inst);
		struct hfi_session_empty_buffer_compressed_pkt ip_pkt = {0};
		unsigned long completed, timeout = msecs_to_jiffies(HW_RESPONSE_TIMEOUT_VALUE);
		int ret;

		if (inst_hfi->initial_hdr_size && !inst_hfi->merged_input_active) {
			ret = iris_hfi_gen1_submit_merged_input(inst, NULL, 0,
								U32_MAX, 0);
			if (ret)
				return ret;
		}

		ip_pkt.shdr.hdr.size = sizeof(struct hfi_session_empty_buffer_compressed_pkt);
		ip_pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_EMPTY_BUFFER;
		ip_pkt.shdr.session_id = inst->session_id;
		ip_pkt.flags = HFI_BUFFERFLAG_EOS;
		ip_pkt.packet_buffer = 0xdeadb000;

		ret = iris_hfi_queue_cmd_write(inst->core, &ip_pkt, ip_pkt.shdr.hdr.size);
		if (ret || !inst->core->iris_firmware_data->hfi_4xx || inst->fw_min_count)
			return ret;

		/* EOS can remain pending if the initial header cannot be parsed. */
		mutex_unlock(&inst->lock);
		completed = wait_for_completion_timeout(&inst_hfi->initial_src_change, timeout);
		mutex_lock(&inst->lock);
		if (inst->state == IRIS_INST_ERROR)
			return -EIO;
		if (!completed) {
			dev_err(inst->core->dev, "drain timed out waiting for the initial sequence header\n");
			iris_inst_change_state(inst, IRIS_INST_ERROR);
			iris_vb2_queue_error(inst);
			return -ETIMEDOUT;
		}

		return 0;
	}

	if (inst->domain == ENCODER) {
		struct hfi_session_empty_buffer_uncompressed_pkt ip_pkt = {0};

		ip_pkt.shdr.hdr.size = sizeof(struct hfi_session_empty_buffer_uncompressed_pkt);
		ip_pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_EMPTY_BUFFER;
		ip_pkt.shdr.session_id = inst->session_id;
		ip_pkt.flags = HFI_BUFFERFLAG_EOS;
		ip_pkt.packet_buffer = 0xdeadb000;

		return iris_hfi_queue_cmd_write(inst->core, &ip_pkt, ip_pkt.shdr.hdr.size);
	}

	return -EINVAL;
}

static int
iris_hfi_gen1_packet_session_set_property(struct hfi_session_set_property_pkt *packet,
					  struct iris_inst *inst, u32 ptype, void *pdata)
{
	void *prop_data = &packet->data[1];

	packet->shdr.hdr.size = sizeof(*packet) + sizeof(ptype);
	packet->shdr.hdr.pkt_type = HFI_CMD_SESSION_SET_PROPERTY;
	packet->shdr.session_id = inst->session_id;
	packet->num_properties = 1;
	packet->data[0] = ptype;

	switch (ptype) {
	case HFI_PROPERTY_PARAM_FRAME_SIZE: {
		struct hfi_framesize *in = pdata, *fsize = prop_data;

		fsize->buffer_type = in->buffer_type;
		fsize->height = in->height;
		fsize->width = in->width;
		packet->shdr.hdr.size += sizeof(*fsize);
		break;
	}
	case HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE: {
		struct hfi_videocores_usage_type *in = pdata, *cu = prop_data;

		cu->video_core_enable_mask = in->video_core_enable_mask;
		packet->shdr.hdr.size += sizeof(*cu);
		break;
	}
	case HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT: {
		struct hfi_uncompressed_format_select *in = pdata;
		struct hfi_uncompressed_format_select *hfi = prop_data;

		hfi->buffer_type = in->buffer_type;
		hfi->format = in->format;
		packet->shdr.hdr.size += sizeof(*hfi);
		break;
	}
	case HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO: {
		struct hfi_uncompressed_plane_actual_constraints_info *in = pdata;
		struct hfi_uncompressed_plane_actual_constraints_info *info = prop_data;

		*info = *in;

		packet->shdr.hdr.size += sizeof(*info);
		break;
	}
	case HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL: {
		struct hfi_buffer_count_actual *in = pdata;
		struct hfi_buffer_count_actual *count = prop_data;

		count->type = in->type;
		count->count_actual = in->count_actual;
		count->count_min_host = in->count_min_host;
		packet->shdr.hdr.size += sizeof(*count);
		break;
	}
	case HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM: {
		struct hfi_multi_stream *in = pdata;
		struct hfi_multi_stream *multi = prop_data;

		multi->buffer_type = in->buffer_type;
		multi->enable = in->enable;
		packet->shdr.hdr.size += sizeof(*multi);
		break;
	}
	case HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL: {
		struct hfi_buffer_size_actual *in = pdata, *sz = prop_data;

		sz->size = in->size;
		sz->type = in->type;
		packet->shdr.hdr.size += sizeof(*sz);
		break;
	}
	case HFI_PROPERTY_PARAM_WORK_ROUTE: {
		struct hfi_video_work_route *wr = prop_data;
		u32 *in = pdata;

		wr->video_work_route = *in;
		packet->shdr.hdr.size += sizeof(*wr);
		break;
	}
	case HFI_PROPERTY_PARAM_WORK_MODE: {
		struct hfi_video_work_mode *wm = prop_data;
		u32 *in = pdata;

		wm->video_work_mode = *in;
		packet->shdr.hdr.size += sizeof(*wm);
		break;
	}
	case HFI_PROPERTY_PARAM_PROFILE_LEVEL_CURRENT: {
		struct hfi_profile_level *in = pdata, *pl = prop_data;
		static const u32 h264_profiles[] = {
			[V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE] = HFI_H264_PROFILE_BASELINE,
			[V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE] =
				HFI_H264_PROFILE_CONSTRAINED_BASE,
			[V4L2_MPEG_VIDEO_H264_PROFILE_MAIN] = HFI_H264_PROFILE_MAIN,
			[V4L2_MPEG_VIDEO_H264_PROFILE_HIGH] = HFI_H264_PROFILE_HIGH,
			[V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH] =
				HFI_H264_PROFILE_CONSTRAINED_HIGH,
			[V4L2_MPEG_VIDEO_H264_PROFILE_STEREO_HIGH] = HFI_H264_PROFILE_STEREO_HIGH,
			[V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH] =
				HFI_H264_PROFILE_MULTIVIEW_HIGH,
		};
		static const u32 hevc_profiles[] = {
			[V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN] = HFI_HEVC_PROFILE_MAIN,
			[V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE] =
				HFI_HEVC_PROFILE_MAIN_STILL_PIC,
			[V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10] = HFI_HEVC_PROFILE_MAIN10,
		};

		if (inst->codec == V4L2_PIX_FMT_H264) {
			if (in->profile >= ARRAY_SIZE(h264_profiles) ||
			    !h264_profiles[in->profile] ||
			    in->level > V4L2_MPEG_VIDEO_H264_LEVEL_5_1)
				return -EINVAL;
			pl->profile = h264_profiles[in->profile];
		} else {
			if (in->profile >= ARRAY_SIZE(hevc_profiles) ||
			    in->level > V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2)
				return -EINVAL;
			pl->profile = hevc_profiles[in->profile];
		}
		/* HFI levels are bit masks; V4L2 levels are consecutive menu indices. */
		if (inst->fw_caps[inst->codec == V4L2_PIX_FMT_H264 ? LEVEL_H264 :
				  LEVEL_HEVC].flags & CAP_FLAG_CLIENT_SET)
			pl->level = BIT(in->level);
		else
			pl->level = 0;

		packet->shdr.hdr.size += sizeof(*pl);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_SYNC_FRAME_SEQUENCE_HEADER: {
		struct hfi_enable *en = prop_data;
		u32 *in = pdata;

		en->enable = *in;
		packet->shdr.hdr.size += sizeof(*en);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_TARGET_BITRATE: {
		struct hfi_bitrate *in = pdata, *brate = prop_data;

		brate->bitrate = in->bitrate;
		brate->layer_id = in->layer_id;
		packet->shdr.hdr.size += sizeof(*brate);
		break;
	}
	case HFI_PROPERTY_PARAM_VENC_RATE_CONTROL: {
		u32 *in = pdata;

		switch (*in) {
		case HFI_RATE_CONTROL_OFF:
		case HFI_RATE_CONTROL_CBR_CFR:
		case HFI_RATE_CONTROL_CBR_VFR:
		case HFI_RATE_CONTROL_VBR_CFR:
		case HFI_RATE_CONTROL_VBR_VFR:
		case HFI_RATE_CONTROL_CQ:
			break;
		default:
			return -EINVAL;
		}

		packet->data[1] = *in;
		packet->shdr.hdr.size += sizeof(u32);
		break;
	}
	case HFI_PROPERTY_PARAM_VENC_H264_ENTROPY_CONTROL: {
		struct hfi_h264_entropy_control *entropy = prop_data;
		struct hfi_h264_entropy_control *in = pdata;

		*entropy = *in;
		packet->shdr.hdr.size += sizeof(*entropy);
		break;
	}
	case HFI_PROPERTY_PARAM_VENC_VUI_TIMING_INFO: {
		struct hfi_vui_timing_info *timing = prop_data;
		struct hfi_vui_timing_info *in = pdata;

		*timing = *in;
		packet->shdr.hdr.size += sizeof(*timing);
		break;
	}
	case HFI_PROPERTY_PARAM_VENC_SESSION_QP_RANGE_V2: {
		struct hfi_quantization_range_v2 *range = prop_data;
		struct hfi_quantization_range_v2 *in = pdata;
		u32 min_qp, max_qp;

		min_qp = in->min_qp.qp_packed;
		max_qp = in->max_qp.qp_packed;

		/* We'll be packing in the qp, so make sure we
		 * won't be losing data when masking
		 */
		if (min_qp > 0xff || max_qp > 0xff)
			return -ERANGE;

		range->min_qp.layer_id = 0xFF;
		range->max_qp.layer_id = 0xFF;
		range->min_qp.qp_packed = (min_qp & 0xFF) | ((min_qp & 0xFF) << 8) |
			((min_qp & 0xFF) << 16);
		range->max_qp.qp_packed = (max_qp & 0xFF) | ((max_qp & 0xFF) << 8) |
			((max_qp & 0xFF) << 16);
		range->min_qp.enable = 7;
		range->max_qp.enable = 7;
		packet->shdr.hdr.size += sizeof(*range);
		break;
	}
	case HFI_PROPERTY_CONFIG_FRAME_RATE: {
		struct hfi_framerate *frate = prop_data;
		struct hfi_framerate *in = pdata;

		frate->buffer_type = in->buffer_type;
		frate->framerate = in->framerate;
		packet->shdr.hdr.size += sizeof(*frate);
		break;
	}
	case HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_INFO: {
		struct hfi_uncompressed_plane_actual_info *plane_actual_info = prop_data;
		struct hfi_uncompressed_plane_actual_info *in = pdata;

		plane_actual_info->buffer_type = in->buffer_type;
		plane_actual_info->num_planes = in->num_planes;
		plane_actual_info->plane_format[0] = in->plane_format[0];
		if (in->num_planes > 1)
			plane_actual_info->plane_format[1] = in->plane_format[1];
		packet->shdr.hdr.size += sizeof(*plane_actual_info);
		break;
	}
	case HFI_PROPERTY_PARAM_VENC_INTRA_REFRESH: {
		struct hfi_intra_refresh *in = pdata, *intra_refresh = prop_data;

		intra_refresh->mode = in->mode;
		intra_refresh->mbs = in->mbs;
		packet->shdr.hdr.size += sizeof(*intra_refresh);
		break;
	}
	case HFI_PROPERTY_PARAM_VENC_LTRMODE: {
		struct hfi_ltr_mode *in = pdata, *ltr_mode = prop_data;

		ltr_mode->mode = in->mode;
		ltr_mode->count = in->count;
		ltr_mode->trust_mode = in->trust_mode;
		packet->shdr.hdr.size += sizeof(*ltr_mode);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_USELTRFRAME: {
		struct hfi_ltr_use *in = pdata, *ltr_use = prop_data;

		ltr_use->frames = in->frames;
		ltr_use->ref_ltr = in->ref_ltr;
		ltr_use->use_constrnt = in->use_constrnt;
		packet->shdr.hdr.size += sizeof(*ltr_use);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_MARKLTRFRAME: {
		struct hfi_ltr_mark *in = pdata, *ltr_mark = prop_data;

		ltr_mark->mark_frame = in->mark_frame;
		packet->shdr.hdr.size += sizeof(*ltr_mark);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_INTRA_PERIOD: {
		struct hfi_intra_period *in = pdata, *intra_period = prop_data;

		intra_period->pframes = in->pframes;
		intra_period->bframes = in->bframes;
		packet->shdr.hdr.size += sizeof(*intra_period);
		break;
	}
	case HFI_PROPERTY_PARAM_VENC_HIER_P_MAX_NUM_ENH_LAYER: {
		u32 *in = pdata;

		packet->data[1] = *in;
		packet->shdr.hdr.size += sizeof(u32);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_HIER_P_ENH_LAYER: {
		u32 *in = pdata;

		packet->data[1] = *in;
		packet->shdr.hdr.size += sizeof(u32);
		break;
	}
	case HFI_PROPERTY_PARAM_VDEC_OUTPUT_ORDER: {
		u32 *in = pdata;

		if (*in != HFI_OUTPUT_ORDER_DECODE && *in != HFI_OUTPUT_ORDER_DISPLAY)
			return -EINVAL;

		packet->data[1] = *in;
		packet->shdr.hdr.size += sizeof(u32);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_FRAME_QP: {
		struct hfi_quantization_v2 *quant = prop_data;
		struct hfi_quantization_v2 *in = pdata;

		*quant = *in;
		packet->shdr.hdr.size += sizeof(*quant);
		break;
	}
	case HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME: {
		break;
	}
	default:
		return -EINVAL;
	}

	return 0;
}

static int hfi_gen1_set_property(struct iris_inst *inst, u32 packet_type,
				 void *payload, u32 payload_size)
{
	struct hfi_session_set_property_pkt *pkt;
	u32 packet_size;
	int ret;

	packet_size = sizeof(*pkt) + sizeof(u32) + payload_size;
	pkt = kzalloc(packet_size, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	ret = iris_hfi_gen1_packet_session_set_property(pkt, inst, packet_type, payload);
	if (ret == -EOPNOTSUPP) {
		ret = 0;
		goto exit;
	}
	if (ret)
		goto exit;

	ret = iris_hfi_queue_cmd_write(inst->core, pkt, pkt->shdr.hdr.size);

exit:
	kfree(pkt);

	return ret;
}

static int iris_hfi_gen1_session_set_property(struct iris_inst *inst, u32 packet_type,
					      u32 flag, u32 plane, u32 payload_type,
					      void *payload, u32 payload_size)
{
	return hfi_gen1_set_property(inst, packet_type, payload, payload_size);
}

static int iris_hfi_gen1_set_resolution(struct iris_inst *inst, u32 plane)
{
	u32 ptype = HFI_PROPERTY_PARAM_FRAME_SIZE;
	struct hfi_framesize fs;
	int ret;

	if (!iris_drc_pending(inst) && !(inst->sub_state & IRIS_INST_SUB_FIRST_IPSC)) {
		fs.buffer_type = HFI_BUFFER_INPUT;
		fs.width = inst->fmt_src->fmt.pix_mp.width;
		fs.height = inst->fmt_src->fmt.pix_mp.height;
		if (inst->domain == ENCODER) {
			/* Padding belongs to plane layout, not the visible input frame. */
			fs.width = inst->crop.width;
			fs.height = inst->crop.height;
		}

		ret = hfi_gen1_set_property(inst, ptype, &fs, sizeof(fs));
		if (ret)
			return ret;
	}
	if (inst->domain == DECODER) {
		if (to_iris_inst_hfi_gen1(inst)->primary_output)
			return 0;
		fs.buffer_type = HFI_BUFFER_OUTPUT2;
	} else {
		fs.buffer_type = HFI_BUFFER_OUTPUT;
	}
	fs.width = inst->fmt_dst->fmt.pix_mp.width;
	fs.height = inst->fmt_dst->fmt.pix_mp.height;

	return hfi_gen1_set_property(inst, ptype, &fs, sizeof(fs));
}

static int iris_hfi_gen1_decide_core(struct iris_inst *inst, u32 plane)
{
	const u32 ptype = HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE;
	struct hfi_videocores_usage_type cu;

	cu.video_core_enable_mask = HFI_CORE_ID_1;

	return hfi_gen1_set_property(inst, ptype, &cu, sizeof(cu));
}

static u32 iris_hfi_gen1_raw_format(u32 pixelformat)
{
	switch (pixelformat) {
	case V4L2_PIX_FMT_NV12:
		return HFI_COLOR_FORMAT_NV12;
	case V4L2_PIX_FMT_P010:
		return HFI_COLOR_FORMAT_P010;
	case V4L2_PIX_FMT_QC08C:
		return HFI_COLOR_FORMAT_NV12_UBWC;
	case V4L2_PIX_FMT_QC10C:
		return HFI_COLOR_FORMAT_YUV420_TP10_UBWC;
	default:
		return 0;
	}
}

static int iris_hfi_gen1_set_raw_format(struct iris_inst *inst, u32 plane)
{
	const u32 ptype = HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT;
	struct hfi_uncompressed_format_select fmt = {0};
	u32 pixelformat;
	int ret;

	pixelformat = inst->domain == DECODER ? inst->fmt_dst->fmt.pix_mp.pixelformat :
		inst->fmt_src->fmt.pix_mp.pixelformat;

	if (inst->domain == DECODER) {
		fmt.buffer_type = HFI_BUFFER_OUTPUT;
		fmt.format = iris_fmt_is_10bit(pixelformat) ?
			HFI_COLOR_FORMAT_YUV420_TP10_UBWC : HFI_COLOR_FORMAT_NV12_UBWC;
		ret = hfi_gen1_set_property(inst, ptype, &fmt, sizeof(fmt));
		if (ret)
			return ret;
		fmt.buffer_type = HFI_BUFFER_OUTPUT2;
	} else {
		fmt.buffer_type = HFI_BUFFER_INPUT;
	}

	fmt.format = iris_hfi_gen1_raw_format(pixelformat);
	if (!fmt.format)
		return -EINVAL;

	return hfi_gen1_set_property(inst, ptype, &fmt, sizeof(fmt));
}

static int iris_hfi_gen1_set_format_constraints(struct iris_inst *inst, u32 plane)
{
	const u32 ptype = HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO;
	struct hfi_uncompressed_plane_actual_constraints_info pconstraint;
	u32 stride_multiples = 128;
	u32 pixelformat = inst->domain == DECODER ? inst->fmt_dst->fmt.pix_mp.pixelformat :
		inst->fmt_src->fmt.pix_mp.pixelformat;

	if (pixelformat == V4L2_PIX_FMT_QC08C || pixelformat == V4L2_PIX_FMT_QC10C)
		return 0;

	if (pixelformat == V4L2_PIX_FMT_P010)
		stride_multiples = 256;

	pconstraint.buffer_type = inst->domain == DECODER ? HFI_BUFFER_OUTPUT2 : HFI_BUFFER_INPUT;
	pconstraint.num_planes = 2;
	pconstraint.plane_format[0].stride_multiples = stride_multiples;
	pconstraint.plane_format[0].max_stride = 8192;
	pconstraint.plane_format[0].min_plane_buffer_height_multiple = 32;
	pconstraint.plane_format[0].buffer_alignment = 256;

	pconstraint.plane_format[1].stride_multiples = stride_multiples;
	pconstraint.plane_format[1].max_stride = 8192;
	pconstraint.plane_format[1].min_plane_buffer_height_multiple = 16;
	pconstraint.plane_format[1].buffer_alignment = 256;

	return hfi_gen1_set_property(inst, ptype, &pconstraint, sizeof(pconstraint));
}

static bool iris_hfi_gen1_config_split_mode(struct iris_inst *inst, u32 plane)
{
	/* Use the current port when starting or restarting the coded queue. */
	if (V4L2_TYPE_IS_OUTPUT(plane))
		return !to_iris_inst_hfi_gen1(inst)->primary_output;

	return iris_split_mode_enabled(inst);
}

static int iris_hfi_gen1_set_num_bufs(struct iris_inst *inst, u32 plane)
{
	u32 ptype = HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL;
	struct hfi_buffer_count_actual buf_count;
	int ret;

	buf_count.type = HFI_BUFFER_INPUT;
	buf_count.count_actual = VIDEO_MAX_FRAME;
	if (inst->domain == ENCODER && inst->core->iris_firmware_data->hfi_4xx)
		buf_count.count_actual = vb2_get_num_buffers(v4l2_m2m_get_src_vq(inst->m2m_ctx));
	buf_count.count_min_host = buf_count.count_actual;

	ret = hfi_gen1_set_property(inst, ptype, &buf_count, sizeof(buf_count));
	if (ret)
		return ret;

	if (inst->domain == DECODER) {
		if (iris_hfi_gen1_config_split_mode(inst, plane)) {
			buf_count.type = HFI_BUFFER_OUTPUT;
			buf_count.count_actual = VIDEO_MAX_FRAME;
			buf_count.count_min_host = VIDEO_MAX_FRAME;

			ret = hfi_gen1_set_property(inst, ptype, &buf_count, sizeof(buf_count));
			if (ret)
				return ret;

			buf_count.type = HFI_BUFFER_OUTPUT2;
			if (inst->core->iris_firmware_data->hfi_4xx) {
				struct vb2_queue *q = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
				struct iris_inst_hfi_gen1 *hfi = to_iris_inst_hfi_gen1(inst);
				u32 minimum = inst->fw_min_count ? inst->fw_min_count :
					hfi->buffer_requirements[HFI_BUFFER_OUTPUT2].hold_count;

				buf_count.count_actual = V4L2_TYPE_IS_OUTPUT(plane) ?
					VIDEO_MAX_FRAME : vb2_get_num_buffers(q);
				if (buf_count.count_actual < minimum)
					return -EINVAL;
			} else {
				buf_count.count_actual = iris_vpu_buf_count(inst, BUF_DPB);
			}
			buf_count.count_min_host = buf_count.count_actual;

			ret = hfi_gen1_set_property(inst, ptype, &buf_count, sizeof(buf_count));
		} else {
			buf_count.type = HFI_BUFFER_OUTPUT;
			if (inst->core->iris_firmware_data->hfi_4xx) {
				struct vb2_queue *q = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
				struct iris_inst_hfi_gen1 *hfi = to_iris_inst_hfi_gen1(inst);
				u32 minimum = inst->fw_min_count ? inst->fw_min_count :
					hfi->buffer_requirements[HFI_BUFFER_OUTPUT].hold_count;

				buf_count.count_actual = V4L2_TYPE_IS_OUTPUT(plane) ?
					VIDEO_MAX_FRAME : vb2_get_num_buffers(q);
				if (buf_count.count_actual < minimum)
					return -EINVAL;
			} else {
				buf_count.count_actual = VIDEO_MAX_FRAME;
			}
			buf_count.count_min_host = buf_count.count_actual;

			ret = hfi_gen1_set_property(inst, ptype, &buf_count, sizeof(buf_count));
		}
	} else {
		buf_count.type = HFI_BUFFER_OUTPUT;
		buf_count.count_actual = VIDEO_MAX_FRAME;
		if (inst->core->iris_firmware_data->hfi_4xx)
			buf_count.count_actual =
				vb2_get_num_buffers(v4l2_m2m_get_dst_vq(inst->m2m_ctx));
		buf_count.count_min_host = buf_count.count_actual;

		ret = hfi_gen1_set_property(inst, ptype, &buf_count, sizeof(buf_count));
	}

	return ret;
}

static int iris_hfi_gen1_set_multistream(struct iris_inst *inst, u32 plane)
{
	struct iris_inst_hfi_gen1 *hfi = to_iris_inst_hfi_gen1(inst);
	const u32 ptype = HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM;
	bool split = iris_hfi_gen1_config_split_mode(inst, plane);
	struct hfi_multi_stream multi = {
		.buffer_type = HFI_BUFFER_OUTPUT,
		.enable = !split,
	};
	int ret;

	if (V4L2_TYPE_IS_CAPTURE(plane) && hfi->primary_output == !split)
		return 0;

	ret = hfi_gen1_set_property(inst, ptype, &multi, sizeof(multi));
	if (ret)
		return ret;

	multi.buffer_type = HFI_BUFFER_OUTPUT2;
	multi.enable = split;

	ret = hfi_gen1_set_property(inst, ptype, &multi, sizeof(multi));
	if (!ret)
		hfi->primary_output = !split;

	return ret;
}

static int iris_hfi_gen1_set_bufsize(struct iris_inst *inst, u32 plane)
{
	const u32 ptype = HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL;
	struct hfi_buffer_size_actual bufsz;
	int ret;

	if (inst->core->iris_firmware_data->query_buffer_requirements) {
		ret = inst->hfi_session_ops->session_get_property(inst,
								  HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS);
		if (ret)
			return ret;
	} else if (inst->domain == DECODER && V4L2_TYPE_IS_CAPTURE(plane) &&
		   inst->core->iris_firmware_data->hfi_4xx) {
		/* Format changes alter firmware DPB and scratch requirements. */
		ret = iris_hfi_gen1_session_get_buffer_requirements(inst);
		if (ret)
			return ret;
	}

	bufsz.type = HFI_BUFFER_OUTPUT;
	bufsz.size = inst->buffers[BUF_OUTPUT].size;
	if (inst->domain == DECODER && iris_hfi_gen1_config_split_mode(inst, plane))
		bufsz.size = inst->core->iris_firmware_desc->get_vpu_buffer_size(inst, BUF_DPB);

	ret = hfi_gen1_set_property(inst, ptype, &bufsz, sizeof(bufsz));
	if (ret)
		return ret;

	/* Firmware validates the secondary size even with its port disabled. */
	bufsz.type = HFI_BUFFER_OUTPUT2;
	bufsz.size = inst->domain == DECODER ? inst->buffers[BUF_OUTPUT].size : 0;

	return hfi_gen1_set_property(inst, ptype, &bufsz, sizeof(bufsz));
}

static int iris_hfi_gen1_set_frame_rate(struct iris_inst *inst, u32 plane)
{
	const u32 ptype = HFI_PROPERTY_CONFIG_FRAME_RATE;
	struct hfi_framerate frate;

	if (V4L2_TYPE_IS_OUTPUT(plane) && !inst->core->iris_firmware_data->hfi_4xx)
		return 0;

	frate.buffer_type = HFI_BUFFER_OUTPUT;
	frate.framerate = inst->frame_rate << 16;

	return hfi_gen1_set_property(inst, ptype, &frate, sizeof(frate));
}

static int iris_hfi_gen1_set_vui_timing(struct iris_inst *inst, u32 plane)
{
	struct hfi_vui_timing_info timing = {
		.enable = 1,
		.fixed_frame_rate = 1,
		/* Two ticks per frame avoid rounding the period to nanoseconds. */
		.time_scale = inst->frame_rate * 2,
	};

	if (inst->codec != V4L2_PIX_FMT_H264)
		return 0;

	return hfi_gen1_set_property(inst, HFI_PROPERTY_PARAM_VENC_VUI_TIMING_INFO,
				     &timing, sizeof(timing));
}

static int iris_hfi_gen1_set_stride(struct iris_inst *inst, u32 plane)
{
	const u32 ptype = HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_INFO;
	struct hfi_uncompressed_plane_actual_info plane_actual_info;

	plane_actual_info.buffer_type = HFI_BUFFER_INPUT;
	plane_actual_info.num_planes = 2;
	plane_actual_info.plane_format[0].actual_stride =
		inst->fmt_src->fmt.pix_mp.plane_fmt[0].bytesperline;
	plane_actual_info.plane_format[0].actual_plane_buffer_height =
		ALIGN(inst->fmt_src->fmt.pix_mp.height, 32);
	plane_actual_info.plane_format[1].actual_stride =
		inst->fmt_src->fmt.pix_mp.plane_fmt[0].bytesperline;
	plane_actual_info.plane_format[1].actual_plane_buffer_height =
		(ALIGN(inst->fmt_src->fmt.pix_mp.height, 32)) / 2;

	return hfi_gen1_set_property(inst, ptype, &plane_actual_info, sizeof(plane_actual_info));
}

static int iris_hfi_gen1_session_set_config_params(struct iris_inst *inst, u32 plane)
{
	struct iris_hfi_prop_type_handle const *handler = NULL;
	u32 handler_size = 0;
	struct iris_core *core = inst->core;
	u32 config_params_size, i, j;
	const u32 *config_params;
	int ret;

	static const struct iris_hfi_prop_type_handle vdec_prop_type_handle_inp_arr[] = {
		{HFI_PROPERTY_PARAM_FRAME_SIZE,
			iris_hfi_gen1_set_resolution},
		{HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE,
			iris_hfi_gen1_decide_core},
		{HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
			iris_hfi_gen1_set_raw_format},
		{HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO,
			iris_hfi_gen1_set_format_constraints},
		{HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL,
			iris_hfi_gen1_set_num_bufs},
		{HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM,
			iris_hfi_gen1_set_multistream},
		{HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL,
			iris_hfi_gen1_set_bufsize},
	};

	static const struct iris_hfi_prop_type_handle vdec_prop_type_handle_out_arr[] = {
		{HFI_PROPERTY_PARAM_FRAME_SIZE,
			iris_hfi_gen1_set_resolution},
		{HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
			iris_hfi_gen1_set_raw_format},
		{HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO,
			iris_hfi_gen1_set_format_constraints},
		{HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL,
			iris_hfi_gen1_set_num_bufs},
		{HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM,
			iris_hfi_gen1_set_multistream},
		{HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL,
			iris_hfi_gen1_set_bufsize},
	};

	static const struct iris_hfi_prop_type_handle venc_prop_type_handle_inp_arr[] = {
		{HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO,
			iris_hfi_gen1_set_format_constraints},
		{HFI_PROPERTY_CONFIG_FRAME_RATE,
			iris_hfi_gen1_set_frame_rate},
		{HFI_PROPERTY_PARAM_VENC_VUI_TIMING_INFO,
			iris_hfi_gen1_set_vui_timing},
		{HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_INFO,
			iris_hfi_gen1_set_stride},
		{HFI_PROPERTY_PARAM_FRAME_SIZE,
			iris_hfi_gen1_set_resolution},
		{HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
			iris_hfi_gen1_set_raw_format},
		{HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL,
			iris_hfi_gen1_set_num_bufs},
		{HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL,
			iris_hfi_gen1_set_bufsize},
	};

	if (inst->domain == DECODER) {
		config_params = core->iris_firmware_data->dec_input_config_params_default;
		config_params_size = core->iris_firmware_data->dec_input_config_params_default_size;
		if (V4L2_TYPE_IS_OUTPUT(plane)) {
			handler = vdec_prop_type_handle_inp_arr;
			handler_size = ARRAY_SIZE(vdec_prop_type_handle_inp_arr);
		} else if (V4L2_TYPE_IS_CAPTURE(plane)) {
			config_params = core->iris_firmware_data->dec_output_config_params;
			config_params_size =
				core->iris_firmware_data->dec_output_config_params_size;
			handler = vdec_prop_type_handle_out_arr;
			handler_size = ARRAY_SIZE(vdec_prop_type_handle_out_arr);
		}
	} else {
		config_params = core->iris_firmware_data->enc_input_config_params;
		config_params_size = core->iris_firmware_data->enc_input_config_params_size;
		handler = venc_prop_type_handle_inp_arr;
		handler_size = ARRAY_SIZE(venc_prop_type_handle_inp_arr);
	}

	for (i = 0; i < config_params_size; i++) {
		for (j = 0; j < handler_size; j++) {
			if (handler[j].type == config_params[i]) {
				ret = handler[j].handle(inst, plane);
				if (ret)
					return ret;
				break;
			}
		}
	}

	return 0;
}

static int iris_hfi_gen1_session_get_property(struct iris_inst *inst, u32 packet_type)
{
	struct hfi_session_get_property_pkt pkt;
	int ret;

	pkt.shdr.hdr.size = sizeof(pkt);
	pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_GET_PROPERTY;
	pkt.shdr.session_id = inst->session_id;
	pkt.num_properties = 1;
	pkt.data = packet_type;

	reinit_completion(&inst->completion);

	ret = iris_hfi_queue_cmd_write(inst->core, &pkt, pkt.shdr.hdr.size);
	if (ret)
		return ret;

	return iris_wait_for_session_response(inst, false);
}

static const struct iris_hfi_session_ops iris_hfi_gen1_session_ops = {
	.session_get_buffer_requirements = iris_hfi_gen1_session_get_buffer_requirements,
	.session_open = iris_hfi_gen1_session_open,
	.session_set_config_params = iris_hfi_gen1_session_set_config_params,
	.session_set_property = iris_hfi_gen1_session_set_property,
	.session_get_property = iris_hfi_gen1_session_get_property,
	.session_start = iris_hfi_gen1_session_start,
	.session_queue_buf = iris_hfi_gen1_session_queue_buffer,
	.session_release_buf = iris_hfi_gen1_session_unset_buffers,
	.session_resume_drc = iris_hfi_gen1_session_continue,
	.session_resume_drain = iris_hfi_gen1_session_continue,
	.session_stop = iris_hfi_gen1_session_stop,
	.session_drain = iris_hfi_gen1_session_drain,
	.session_close = iris_hfi_gen1_session_close,
};

static struct iris_inst *iris_hfi_gen1_get_instance(void)
{
	struct iris_inst_hfi_gen1 *out;

	out = kzalloc_obj(*out);
	if (!out)
		return NULL;

	out->inst.hfi_session_ops = &iris_hfi_gen1_session_ops;
	init_completion(&out->initial_src_change);

	return &out->inst;
}

static const struct iris_hfi_sys_ops iris_hfi_gen1_sys_ops = {
	.sys_init = iris_hfi_gen1_sys_init,
	.sys_image_version = iris_hfi_gen1_sys_image_version,
	.sys_interframe_powercollapse = iris_hfi_gen1_sys_interframe_powercollapse,
	.sys_set_subcaches = iris_hfi_gen1_sys_set_subcaches,
	.sys_pc_prep = iris_hfi_gen1_sys_pc_prep,

	.sys_hfi_response_handler = iris_hfi_gen1_response_handler,

	.sys_get_instance = iris_hfi_gen1_get_instance,
};

void iris_hfi_gen1_sys_ops_init(struct iris_core *core)
{
	core->hfi_sys_ops = &iris_hfi_gen1_sys_ops;
}
