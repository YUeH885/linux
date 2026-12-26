// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include "q6dsp-common.h"
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <sound/pcm.h>

static DEFINE_MUTEX(q6dsp_dma_lock);
static struct device *q6dsp_dma_dev;
static int q6dsp_dma_sid = -1;

void q6dsp_dma_register_device(struct device *dev, int sid)
{
	guard(mutex)(&q6dsp_dma_lock);
	if (q6dsp_dma_dev)
		put_device(q6dsp_dma_dev);
	q6dsp_dma_dev = get_device(dev);
	q6dsp_dma_sid = sid;
}
EXPORT_SYMBOL_GPL(q6dsp_dma_register_device);

void q6dsp_dma_unregister_device(struct device *dev)
{
	guard(mutex)(&q6dsp_dma_lock);
	if (q6dsp_dma_dev == dev) {
		put_device(q6dsp_dma_dev);
		q6dsp_dma_dev = NULL;
		q6dsp_dma_sid = -1;
	}
}
EXPORT_SYMBOL_GPL(q6dsp_dma_unregister_device);

void *q6dsp_dma_alloc(size_t size, dma_addr_t *dma_addr, phys_addr_t *dsp_addr)
{
	size_t aligned = PAGE_ALIGN(size);
	void *vaddr;

	guard(mutex)(&q6dsp_dma_lock);
	if (!q6dsp_dma_dev)
		return NULL;

	vaddr = dma_alloc_coherent(q6dsp_dma_dev, aligned, dma_addr, GFP_KERNEL);
	if (!vaddr)
		return NULL;

	if (q6dsp_dma_sid < 0)
		*dsp_addr = *dma_addr;
	else
		*dsp_addr = (phys_addr_t)*dma_addr | ((phys_addr_t)q6dsp_dma_sid << 32);

	return vaddr;
}
EXPORT_SYMBOL_GPL(q6dsp_dma_alloc);

void q6dsp_dma_free(size_t size, void *vaddr, dma_addr_t dma_addr)
{
	size_t aligned = PAGE_ALIGN(size);

	if (!vaddr)
		return;

	guard(mutex)(&q6dsp_dma_lock);
	if (!q6dsp_dma_dev)
		return;

	dma_free_coherent(q6dsp_dma_dev, aligned, vaddr, dma_addr);
}
EXPORT_SYMBOL_GPL(q6dsp_dma_free);

int q6dsp_map_chmap(u8 ch_map[PCM_MAX_NUM_CHANNEL], unsigned int channels,
		    const unsigned int *map)
{
	static const u8 positions[] = {
		[SNDRV_CHMAP_FL] = PCM_CHANNEL_FL,
		[SNDRV_CHMAP_FR] = PCM_CHANNEL_FR,
		[SNDRV_CHMAP_FC] = PCM_CHANNEL_FC,
		[SNDRV_CHMAP_LFE] = PCM_CHANNEL_LFE,
		[SNDRV_CHMAP_RL] = PCM_CHANNEL_LB,
		[SNDRV_CHMAP_RR] = PCM_CHANNEL_RB,
		[SNDRV_CHMAP_SL] = PCM_CHANNEL_LS,
		[SNDRV_CHMAP_SR] = PCM_CHANNEL_RS,
		[SNDRV_CHMAP_RC] = PCM_CHANNEL_CS,
		[SNDRV_CHMAP_FLC] = PCM_CHANNEL_FLC,
		[SNDRV_CHMAP_FRC] = PCM_CHANNEL_FRC,
		[SNDRV_CHMAP_RLC] = PCM_CHANNEL_RLC,
		[SNDRV_CHMAP_RRC] = PCM_CHANNEL_RRC,
	};
	unsigned int i;

	if (!channels || channels > PCM_MAX_NUM_CHANNEL)
		return -EINVAL;

	memset(ch_map, 0, PCM_MAX_NUM_CHANNEL);
	for (i = 0; i < channels; i++) {
		if (map[i] >= ARRAY_SIZE(positions) || !positions[map[i]])
			return -EINVAL;
		ch_map[i] = positions[map[i]];
	}

	return 0;
}
EXPORT_SYMBOL_GPL(q6dsp_map_chmap);

int q6dsp_map_channels(u8 ch_map[PCM_MAX_NUM_CHANNEL], int ch)
{
	memset(ch_map, 0, PCM_MAX_NUM_CHANNEL);

	switch (ch) {
	case 1:
		ch_map[0] = PCM_CHANNEL_FC;
		break;
	case 2:
		ch_map[0] = PCM_CHANNEL_FL;
		ch_map[1] = PCM_CHANNEL_FR;
		break;
	case 3:
		ch_map[0] = PCM_CHANNEL_FL;
		ch_map[1] = PCM_CHANNEL_FR;
		ch_map[2] = PCM_CHANNEL_FC;
		break;
	case 4:
		ch_map[0] = PCM_CHANNEL_FL;
		ch_map[1] = PCM_CHANNEL_FR;
		ch_map[2] = PCM_CHANNEL_LS;
		ch_map[3] = PCM_CHANNEL_RS;
		break;
	case 5:
		ch_map[0] = PCM_CHANNEL_FL;
		ch_map[1] = PCM_CHANNEL_FR;
		ch_map[2] = PCM_CHANNEL_FC;
		ch_map[3] = PCM_CHANNEL_LS;
		ch_map[4] = PCM_CHANNEL_RS;
		break;
	case 6:
		ch_map[0] = PCM_CHANNEL_FL;
		ch_map[1] = PCM_CHANNEL_FR;
		ch_map[2] = PCM_CHANNEL_LFE;
		ch_map[3] = PCM_CHANNEL_FC;
		ch_map[4] = PCM_CHANNEL_LS;
		ch_map[5] = PCM_CHANNEL_RS;
		break;
	case 8:
		ch_map[0] = PCM_CHANNEL_FL;
		ch_map[1] = PCM_CHANNEL_FR;
		ch_map[2] = PCM_CHANNEL_LFE;
		ch_map[3] = PCM_CHANNEL_FC;
		ch_map[4] = PCM_CHANNEL_LS;
		ch_map[5] = PCM_CHANNEL_RS;
		ch_map[6] = PCM_CHANNEL_LB;
		ch_map[7] = PCM_CHANNEL_RB;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(q6dsp_map_channels);

int q6dsp_get_channel_allocation(int channels)
{
	int channel_allocation;

	/* HDMI spec CEA-861-E: Table 28 Audio InfoFrame Data Byte 4 */
	switch (channels) {
	case 2:
		channel_allocation = 0;
		break;
	case 3:
		channel_allocation = 0x02;
		break;
	case 4:
		channel_allocation = 0x06;
		break;
	case 5:
		channel_allocation = 0x0A;
		break;
	case 6:
		channel_allocation = 0x0B;
		break;
	case 7:
		channel_allocation = 0x12;
		break;
	case 8:
		channel_allocation = 0x13;
		break;
	default:
		return -EINVAL;
	}

	return channel_allocation;
}
EXPORT_SYMBOL_GPL(q6dsp_get_channel_allocation);

MODULE_DESCRIPTION("ASoC MSM QDSP6 helper functions");
MODULE_LICENSE("GPL v2");
