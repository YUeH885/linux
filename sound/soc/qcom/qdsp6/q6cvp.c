// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6core.h"
#include "q6cvp.h"
#include "q6dsp-common.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_DIRECTION_RX	0
#define VSS_IVOCPROC_DIRECTION_TX	1
#define VSS_IVOCPROC_DIRECTION_RX_TX	2

#define VSS_IVOCPROC_PORT_ID_NONE	0xFFFF

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72

#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING		0x00010F7D

#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1

#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3	0x00013169
#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT		0x00013198
#define VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS	0x00013199
#define VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG		0x00011371
#define VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG	0x00011372

#define VSS_ICOMMON_CMD_SET_PARAM_V2			0x0001133D
#define VSS_ICOMMON_CMD_SET_PARAM_V3			0x00013245
#define VSS_MODULE_CVD_GENERIC				0x0001316E
#define VSS_PARAM_VOCPROC_TX_CHANNEL_INFO		0x0001328E
#define VSS_PARAM_VOCPROC_RX_CHANNEL_INFO		0x0001328F
#define VSS_NUM_CHANNELS_MAX				32
#define CVP_API_VERSION_V2				2

static u32 q6cvp_api_version;

struct vss_ivocproc_cmd_create_full_control_session_v2_cmd {
	struct apr_hdr hdr;

	/*
	 * Vocproc direction. The supported values:
	 * VSS_IVOCPROC_DIRECTION_RX
	 * VSS_IVOCPROC_DIRECTION_TX
	 * VSS_IVOCPROC_DIRECTION_RX_TX
	 */
	u16 direction;

	/*
	 * Tx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 tx_port_id;

	/*
	 * Tx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 tx_topology_id;

	/*
	 * Rx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 rx_port_id;

	/*
	 * Rx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 rx_topology_id;

	/* Voice calibration profile ID. */
	u32 profile_id;

	/*
	 * Vocproc mode. The supported values:
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING
	 */
	u32 vocproc_mode;

	/*
	 * Port ID to which the vocproc connects for receiving echo
	 * cancellation reference signal. If a port ID is not being supplied,
	 * set this to #VSS_IVOCPROC_PORT_ID_NONE. This parameter value is
	 * ignored when the vocproc_mode parameter is set to
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING.
	 */
	u16 ec_ref_port_id;

	/*
	 * Session name string used to identify a session that can be shared
	 * with passive controllers (optional).
	 */
	char name[20];
} __packed;

struct vss_ivocproc_cmd_topology_set_dev_channels {
	struct apr_hdr hdr;
	u16 tx_num_channels;
	u16 rx_num_channels;
} __packed;

struct vss_param_vocproc_dev_channel_info {
	u32 num_channels;
	u32 bits_per_sample;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_icommon_cmd_set_channel_info_v2 {
	struct apr_hdr hdr;
	u32 mem_handle;
	u64 mem_address;
	u32 mem_size;
	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;
	struct vss_param_vocproc_dev_channel_info channel_info;
} __packed;

struct vss_ivocproc_cmd_oob_mem {
	struct apr_hdr hdr;
	u32 mem_handle;
	u32 mem_address_lsw;
	u32 mem_address_msw;
	u32 mem_size;
} __packed;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topology_id,
					     u32 rx_topology_id)
{
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd = {};
	int ret;

	if (!tx_topology_id)
		tx_topology_id = VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS;
	if (!rx_topology_id)
		rx_topology_id = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;

	if (tx_topology_id != VSS_IVOCPROC_TOPOLOGY_ID_NONE) {
		ret = q6core_register_topology(tx_topology_id);
		if (ret && ret != -ENOENT)
			return ERR_PTR(ret);
	}
	if (rx_topology_id != VSS_IVOCPROC_TOPOLOGY_ID_NONE) {
		ret = q6core_register_topology(rx_topology_id);
		if (ret && ret != -ENOENT)
			return ERR_PTR(ret);
	}

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3;

	cmd.tx_topology_id = tx_topology_id;
	cmd.rx_topology_id = rx_topology_id;

	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create);

static int q6cvp_set_channel_info_v2(struct q6voice_session *cvp, u32 param_id,
				     u16 channels)
{
	struct vss_icommon_cmd_set_channel_info_v2 cmd = {};
	u8 ch_map[PCM_MAX_NUM_CHANNEL] = {};
	int ret;

	ret = q6dsp_map_channels(ch_map, channels);
	if (ret)
		return ret;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;
	cmd.mem_size = sizeof(cmd) - offsetof(struct vss_icommon_cmd_set_channel_info_v2,
					      module_id);
	cmd.module_id = VSS_MODULE_CVD_GENERIC;
	cmd.param_id = param_id;
	cmd.param_size = sizeof(cmd.channel_info);
	cmd.channel_info.num_channels = channels;
	cmd.channel_info.bits_per_sample = 16;
	memcpy(cmd.channel_info.channel_mapping, ch_map, sizeof(ch_map));

	return q6voice_common_send(cvp, &cmd.hdr);
}

int q6cvp_set_dev_channels(struct q6voice_session *cvp, u16 tx_channels,
			   u16 rx_channels)
{
	struct vss_ivocproc_cmd_topology_set_dev_channels cmd = {};
	int ret;

	if (q6cvp_api_version >= CVP_API_VERSION_V2) {
		ret = q6cvp_set_channel_info_v2(cvp,
						VSS_PARAM_VOCPROC_RX_CHANNEL_INFO,
						rx_channels);
		if (ret)
			return ret;
		return q6cvp_set_channel_info_v2(cvp,
						 VSS_PARAM_VOCPROC_TX_CHANNEL_INFO,
						 tx_channels);
	}

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS;
	cmd.tx_num_channels = tx_channels;
	cmd.rx_num_channels = rx_channels;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_set_dev_channels);

int q6cvp_topology_commit(struct q6voice_session *cvp)
{
	struct apr_pkt cmd = {};

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_topology_commit);

int q6cvp_register_dev_cfg(struct q6voice_session *cvp, u32 mem_handle,
			   phys_addr_t dsp_addr, size_t size)
{
	struct vss_ivocproc_cmd_oob_mem cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG;
	cmd.mem_handle = mem_handle;
	cmd.mem_address_lsw = lower_32_bits(dsp_addr);
	cmd.mem_address_msw = upper_32_bits(dsp_addr);
	cmd.mem_size = size;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_register_dev_cfg);

int q6cvp_deregister_dev_cfg(struct q6voice_session *cvp)
{
	struct apr_pkt cmd = {};

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_deregister_dev_cfg);

int q6cvp_set_params(struct q6voice_session *cvp, u32 mem_handle,
		     phys_addr_t dsp_addr, size_t size)
{
	struct vss_ivocproc_cmd_oob_mem cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V3;
	cmd.mem_handle = mem_handle;
	cmd.mem_address_lsw = lower_32_bits(dsp_addr);
	cmd.mem_address_msw = upper_32_bits(dsp_addr);
	cmd.mem_size = size;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_set_params);

int q6cvp_enable(struct q6voice_session *cvp, bool state)
{
	struct apr_pkt cmd = {};

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IVOCPROC_CMD_ENABLE : VSS_IVOCPROC_CMD_DISABLE;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_enable);

static int q6cvp_probe(struct apr_device *adev)
{
	struct q6core_svc_api_info ainfo = {};

	if (!q6core_get_svc_api_info(adev->svc_id, &ainfo))
		q6cvp_api_version = ainfo.api_version;
	else
		q6cvp_api_version = 0;

	dev_info(&adev->dev, "CVP API version %u\n", q6cvp_api_version);

	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_device_id[]  = {
	{ .compatible = "qcom,q6cvp" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvp_device_id);

static struct apr_driver qcom_q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = of_match_ptr(q6cvp_device_id),
	},
};

module_apr_driver(qcom_q6cvp_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Processor");
MODULE_LICENSE("GPL v2");
