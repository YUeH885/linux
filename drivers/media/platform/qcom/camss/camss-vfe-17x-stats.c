// SPDX-License-Identifier: GPL-2.0

#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "camss.h"
#include "camss-csid.h"
#include "camss-vfe.h"
#include "camss-vfe-17x-stats.h"

#define VFE_MODULE_STATS_CGC_OVERRIDE		(0x030)
#define VFE_MODULE_STATS_EN			(0x044)
#define		STATS_AWB_BG_EN			BIT(3)
#define		STATS_BHIST_EN			BIT(4)
#define		STATS_BF_EN			BIT(2)

#define VFE_STATS_AWB_BG_RGN_OFFSET_CFG		(0x0bc8)
#define VFE_STATS_AWB_BG_RGN_NUM_CFG		(0x0bcc)
#define VFE_STATS_AWB_BG_RGN_SIZE_CFG		(0x0bd0)
#define VFE_STATS_AWB_BG_HI_THRESHOLD_0_CFG	(0x0bd4)
#define VFE_STATS_AWB_BG_HI_THRESHOLD_1_CFG	(0x0bd8)
#define VFE_STATS_AWB_BG_LO_THRESHOLD_0_CFG	(0x0bdc)
#define VFE_STATS_AWB_BG_LO_THRESHOLD_1_CFG	(0x0be0)
#define VFE_STATS_AWB_BG_CH_Y_CFG		(0x0c14)
#define VFE_STATS_AWB_BG_CFG			(0x0cb0)
#define VFE_STATS_BHIST_RGN_OFFSET_CFG		(0x0be4)
#define VFE_STATS_BHIST_RGN_NUM_CFG		(0x0be8)
#define VFE_STATS_BF_CFG			(0x0ae4)
#define VFE_STATS_BF_ACTIVE_WINDOW_CFG		(0x0ca4)
#define VFE_STATS_BF_SHIFT_BITS_CFG		(0x0b4c)
#define		STATS_BHIST_DMI_BANK		(0x3a)
#define		STATS_BF_DMI_BANK		(0x40)
#define		VFE_STATS_BF_MARGIN_X		(64)
#define		VFE_STATS_BF_MARGIN_Y		(32)
#define		VFE_STATS_BF_MIN_WIDTH		(80)
#define		VFE_STATS_BF_MIN_HEIGHT		(40)
#define VFE_STATS_AWB_BG_WM			(15)
#define VFE_STATS_BHIST_WM			(16)
#define VFE_STATS_BF_WM				(14)

#define VFE_DMI_CFG				(0x0c24)
#define VFE_DMI_ADDR				(0x0c28)
#define VFE_DMI_DATA_HI			(0x0c2c)
#define VFE_DMI_DATA_LO			(0x0c30)
#define		DMI_CFG_AUTO_INCREMENT		(0x100)

#define VFE_BUS_WM_CFG(n)			(0x2208 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR(n)		(0x2214 + (n) * 0x100)
#define VFE_BUS_WM_BUFFER_WIDTH_CFG(n)		(0x221c + (n) * 0x100)
#define VFE_BUS_WM_BUFFER_HEIGHT_CFG(n)		(0x2220 + (n) * 0x100)
#define VFE_BUS_WM_PACKER_CFG(n)		(0x2224 + (n) * 0x100)
#define VFE_BUS_WM_STRIDE(n)			(0x2228 + (n) * 0x100)
#define VFE_BUS_WM_FRAME_INC(n)			(0x2258 + (n) * 0x100)
#define VFE_BUS_WM_BURST_LIMIT(n)		(0x225c + (n) * 0x100)
#define VFE_BUS_IRQ_MASK_1			(0x2048)
#define VFE_BUS_IRQ_CLEAR_1			(0x2054)
#define VFE_BUS_IRQ_CLEAR_GLOBAL		(0x2068)

#define VFE_PDAF_WM				(1)
#define VFE_PDAF_SLOTS				(4)
#define VFE_PDAF_MAX_FRAME_BYTES		(6U * 1024U * 1024U)

enum vfe_stats_type {
	VFE_STATS_AWB,
	VFE_STATS_HIST,
	VFE_STATS_FOCUS,
	VFE_STATS_COUNT,
};

#define VFE_STATS_AWB_SIZE \
	(V4L2_QCOM_CAMSS_AWB_BG_REGIONS * V4L2_QCOM_CAMSS_AWB_BG_REGION_SIZE)
#define VFE_STATS_HIST_SIZE \
	(V4L2_QCOM_CAMSS_BHIST_BINS * V4L2_QCOM_CAMSS_BHIST_CHANNELS * sizeof(u32))
#define VFE_STATS_BF_OFFSET (VFE_STATS_AWB_SIZE + VFE_STATS_HIST_SIZE)
#define VFE_STATS_SIZE (VFE_STATS_BF_OFFSET + V4L2_QCOM_CAMSS_BF_SIZE)
#define VFE_STATS_DMA_SIZE ALIGN(VFE_STATS_SIZE, 64)
/* Two DMA addresses, one completed plane, one snapshot and one pinned read. */
#define VFE_STATS_SLOTS 5
#define VFE_STATS_ALL_DONE GENMASK(VFE_STATS_COUNT - 1, 0)

static const struct {
	u8 wm;
	u32 offset;
	u32 size;
} vfe_stats_output[] = {
	{ VFE_STATS_AWB_BG_WM, 0, VFE_STATS_AWB_SIZE },
	{ VFE_STATS_BHIST_WM, VFE_STATS_AWB_SIZE, VFE_STATS_HIST_SIZE },
	{ VFE_STATS_BF_WM, VFE_STATS_BF_OFFSET, V4L2_QCOM_CAMSS_BF_SIZE },
};

struct vfe_17x_stats {
	void *cpu;
	dma_addr_t dma;
	struct mutex read_lock;
	spinlock_t lock;
	u8 queued[VFE_STATS_COUNT][2];
	u8 completed[VFE_STATS_COUNT];
	u8 snapshot[VFE_STATS_COUNT];
	bool reading;
	u8 reader[VFE_STATS_COUNT];
	bool bf_roi_dirty;
	u8 done;
	u32 pending_sequence;
	u32 sequence;
	u64 timestamp;
	bool ready;
	bool sensor_valid;
	struct vfe_sensor_state sensor;
};

static void vfe_stats_wm_queue(struct vfe_device *vfe, u8 wm, dma_addr_t addr)
{
	writel_relaxed(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
	writel(0x3, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_stats_wm_start(struct vfe_device *vfe, u8 wm, dma_addr_t addr)
{
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
	writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_STRIDE(wm));
	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));
	vfe_stats_wm_queue(vfe, wm, addr);
	vfe_stats_wm_queue(vfe, wm, addr + VFE_STATS_DMA_SIZE);
}

static u32 vfe_bf_fir_word(const s8 *a)
{
	return (a[0] & 0x3f) | ((a[1] & 0x3f) << 6) |
	       ((a[2] & 0x3f) << 12) | ((a[3] & 0x3f) << 18);
}

static u32 vfe_bf_iir_word(s16 a, s16 b)
{
	return (u16)a | ((u32)(u16)b << 16);
}

static void vfe_stats_bf_filters(struct vfe_device *vfe)
{
	static const s8 h_fir[16] = {
		-1, -2, -1, 1, 5, 8, 10, 8, 5, 1, -1, -2, -1,
	};
	/* Horizontal IIR: B10/B11, B12/B22, A11/A12, B20/B21, A21/A22. */
	static const s16 h_iir[10] = {
		1513, 0, -1513, -1851, 28052, -13357, 1851, 0, 30632, -14725,
	};
	static const s16 v_iir[10] = {
		14662, -29324, 14662, -1851, 29141, -13120, 1851, 0, 30632, -14725,
	};
	unsigned int i, j;

	for (i = 0; i < 4; i++)
		writel_relaxed(vfe_bf_fir_word(&h_fir[i * 4]),
			       vfe->base + 0x0af0 + 4 * i);
	for (i = 0; i < 5; i++)
		writel_relaxed(vfe_bf_iir_word(h_iir[i * 2], h_iir[i * 2 + 1]),
			       vfe->base + 0x0af0 + 4 * (4 + i));

	for (i = 0; i < 3; i++)
		writel_relaxed(vfe_bf_iir_word(v_iir[i * 2], v_iir[i * 2 + 1]),
			       vfe->base + 0x0b40 + 4 * i);
	for (i = 0; i < 2; i++)
		writel_relaxed(vfe_bf_iir_word(v_iir[6 + i * 2],
					       v_iir[7 + i * 2]),
			       vfe->base + 0x0c9c + 4 * i);

	/* Each coring table has 17 five-bit values, spaced six bits apart. */
	writel_relaxed(0x10000, vfe->base + 0x0b50);
	writel_relaxed(0x10000, vfe->base + 0x0b78);
	for (i = 0; i < 4; i++) {
		u32 word = 0;

		for (j = 0; j < 5 && i * 5 + j < 17; j++)
			if (i * 5 + j)
				word |= 16 << (j * 6);
		writel_relaxed(word, vfe->base + 0x0b50 + 4 * (i + 1));
		writel_relaxed(word, vfe->base + 0x0b78 + 4 * (i + 1));
	}

	writel_relaxed(16, vfe->base + 0x0b8c);
	writel_relaxed(16, vfe->base + 0x0b90);
	writel_relaxed(0x0d, vfe->base + 0x0b4c);
}

static bool vfe_stats_bf_roi_is_default(const struct v4l2_qcom_camss_bf_roi *roi)
{
	return !roi->left && !roi->top && !roi->width && !roi->height;
}

static int vfe_stats_bf_roi_validate(const struct vfe_line *line,
				     const struct v4l2_qcom_camss_bf_roi *roi)
{
	const struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	unsigned int in_width = line->dual_ife ? line->dual_left_in_w : sink->width;

	if (vfe_stats_bf_roi_is_default(roi))
		return 0;
	if ((roi->left | roi->top | roi->width | roi->height) & 1)
		return -ERANGE;
	if (roi->left < VFE_STATS_BF_MARGIN_X || roi->top < VFE_STATS_BF_MARGIN_Y ||
	    roi->width < VFE_STATS_BF_MIN_WIDTH || roi->height < VFE_STATS_BF_MIN_HEIGHT)
		return -ERANGE;
	if (in_width < 2 * VFE_STATS_BF_MARGIN_X + VFE_STATS_BF_MIN_WIDTH ||
	    sink->height < 2 * VFE_STATS_BF_MARGIN_Y + VFE_STATS_BF_MIN_HEIGHT)
		return -EINVAL;
	if ((u32)roi->left + roi->width > in_width - VFE_STATS_BF_MARGIN_X ||
	    (u32)roi->top + roi->height > sink->height - VFE_STATS_BF_MARGIN_Y)
		return -ERANGE;
	return 0;
}

static void vfe_stats_bf_dmi(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	unsigned int in_width = line->dual_ife ? line->dual_left_in_w : sink->width;
	const unsigned int h_num = 5;
	const unsigned int v_num = 5;
	unsigned int left = VFE_STATS_BF_MARGIN_X;
	unsigned int top = VFE_STATS_BF_MARGIN_Y;
	unsigned int width = in_width - 2 * VFE_STATS_BF_MARGIN_X;
	unsigned int height = sink->height - 2 * VFE_STATS_BF_MARGIN_Y;
	unsigned int roi_width, roi_height;
	unsigned int i;

	if (!vfe_stats_bf_roi_is_default(&line->bf_roi) &&
	    !vfe_stats_bf_roi_validate(line, &line->bf_roi)) {
		unsigned int max_right = in_width - VFE_STATS_BF_MARGIN_X;

		top = line->bf_roi.top;
		height = line->bf_roi.height;
		width = min_t(unsigned int, line->bf_roi.width, width);
		left = min_t(unsigned int, line->bf_roi.left, max_right - width) & ~1U;
	}
	roi_width = (width / h_num) & ~1U;
	roi_height = (height / v_num) & ~1U;

	writel_relaxed(DMI_CFG_AUTO_INCREMENT | STATS_BF_DMI_BANK,
		       vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);

	/* DATA_LO commits a 64-bit entry and advances DMI_ADDR. */
	writel(0, vfe->base + VFE_DMI_DATA_HI);
	writel(0, vfe->base + VFE_DMI_DATA_LO);
	for (i = 0; i < h_num * v_num; i++) {
		unsigned int x = i % h_num;
		unsigned int y = i / h_num;
		u64 entry = (u64)(i & 0x1ff) << 54;

		entry |= (u64)((left + x * roi_width) & 0x1fff) << 41;
		entry |= (u64)((top + y * roi_height) & 0x3fff) << 27;
		entry |= (u64)((roi_width - 1) & 0xfff) << 14;
		entry |= (roi_height - 1) & 0x1fff;
		writel(upper_32_bits(entry), vfe->base + VFE_DMI_DATA_HI);
		writel(lower_32_bits(entry), vfe->base + VFE_DMI_DATA_LO);
	}
	writel(0, vfe->base + VFE_DMI_DATA_HI);
	writel(0, vfe->base + VFE_DMI_DATA_LO);

	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
}

int vfe_17x_stats_set_bf_roi(struct vfe_line *line,
			     const struct v4l2_qcom_camss_bf_roi *roi)
{
	struct vfe_device *vfe = to_vfe(line);
	unsigned long flags;
	int ret;

	mutex_lock(&line->ife_config_lock);
	ret = vfe_stats_bf_roi_validate(line, roi);
	if (ret) {
		mutex_unlock(&line->ife_config_lock);
		return ret;
	}
	spin_lock_irqsave(&vfe->output_lock, flags);
	line->bf_roi = *roi;
	if (line->output.state == VFE_OUTPUT_ON && line->stats)
		line->stats->bf_roi_dirty = true;
	spin_unlock_irqrestore(&vfe->output_lock, flags);
	mutex_unlock(&line->ife_config_lock);
	return 0;
}

int vfe_17x_stats_start(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	unsigned int in_width = line->dual_ife ? line->dual_left_in_w : sink->width;
	unsigned int region_width =
		(in_width / V4L2_QCOM_CAMSS_AWB_BG_H_NUM) & ~1U;
	unsigned int region_height =
		(sink->height / V4L2_QCOM_CAMSS_AWB_BG_V_NUM) & ~1U;
	struct vfe_17x_stats *stats = line->stats;
	unsigned long flags;
	unsigned int i;

	if (in_width < 256 || sink->height < 128)
		return -EINVAL;

	if (!stats) {
		stats = devm_kzalloc(vfe->camss->dev, sizeof(*stats), GFP_KERNEL);
		if (!stats)
			return -ENOMEM;
		stats->cpu = dmam_alloc_coherent(vfe->camss->dev,
						  VFE_STATS_SLOTS * VFE_STATS_DMA_SIZE,
						  &stats->dma, GFP_KERNEL);
		if (!stats->cpu) {
			devm_kfree(vfe->camss->dev, stats);
			return -ENOMEM;
		}
		spin_lock_init(&stats->lock);
		mutex_init(&stats->read_lock);
		/* Publish the initialized buffers and lock to concurrent readers. */
		smp_store_release(&line->stats, stats);
	}
	mutex_lock(&stats->read_lock);
	spin_lock_irqsave(&stats->lock, flags);
	stats->ready = false;
	stats->done = 0;
	for (i = 0; i < VFE_STATS_COUNT; i++) {
		stats->queued[i][0] = 0;
		stats->queued[i][1] = 1;
	}
	spin_unlock_irqrestore(&stats->lock, flags);
	memset(stats->cpu, 0, VFE_STATS_SLOTS * VFE_STATS_DMA_SIZE);
	mutex_unlock(&stats->read_lock);

	mutex_lock(&line->ife_config_lock);
	/* Stats clock gating is controlled explicitly while streaming. */
	writel_relaxed(~0U, vfe->base + VFE_MODULE_STATS_CGC_OVERRIDE);

	writel_relaxed(0, vfe->base + VFE_STATS_AWB_BG_RGN_OFFSET_CFG);
	writel_relaxed(((V4L2_QCOM_CAMSS_AWB_BG_V_NUM - 1) << 16) |
		       (V4L2_QCOM_CAMSS_AWB_BG_H_NUM - 1),
		       vfe->base + VFE_STATS_AWB_BG_RGN_NUM_CFG);
	writel_relaxed(((region_height - 1) << 16) | (region_width - 1),
		       vfe->base + VFE_STATS_AWB_BG_RGN_SIZE_CFG);
	writel_relaxed(0x3fff3fff,
		       vfe->base + VFE_STATS_AWB_BG_HI_THRESHOLD_0_CFG);
	writel_relaxed(0x3fff3fff,
		       vfe->base + VFE_STATS_AWB_BG_HI_THRESHOLD_1_CFG);
	writel_relaxed(0, vfe->base + VFE_STATS_AWB_BG_LO_THRESHOLD_0_CFG);
	writel_relaxed(0, vfe->base + VFE_STATS_AWB_BG_LO_THRESHOLD_1_CFG);
	writel_relaxed(0, vfe->base + VFE_STATS_AWB_BG_CH_Y_CFG);
	/* Saturation output plus all sixteen region sampling positions. */
	writel_relaxed(0x00ffff01, vfe->base + VFE_STATS_AWB_BG_CFG);

	writel_relaxed(0, vfe->base + VFE_STATS_BHIST_RGN_OFFSET_CFG);
	writel_relaxed((((sink->height / 2) - 1) << 16) |
		       ((in_width / 2) - 1),
		       vfe->base + VFE_STATS_BHIST_RGN_NUM_CFG);

	/* Nonuniform bin edges are fixed by hardware and do not use this LUT. */
	writel_relaxed(DMI_CFG_AUTO_INCREMENT | STATS_BHIST_DMI_BANK,
		       vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < V4L2_QCOM_CAMSS_BHIST_BINS; i++)
		writel_relaxed(0, vfe->base + VFE_DMI_DATA_LO);
	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);

	writel_relaxed(BIT(8) | BIT(9) | BIT(13), vfe->base + VFE_STATS_BF_CFG);
	writel_relaxed(0, vfe->base + VFE_STATS_BF_CFG + 4);
	writel_relaxed(0, vfe->base + VFE_STATS_BF_CFG + 8);
	writel_relaxed(VFE_STATS_BF_MARGIN_Y << 16 | VFE_STATS_BF_MARGIN_X,
		       vfe->base + VFE_STATS_BF_ACTIVE_WINDOW_CFG);
	writel_relaxed((sink->height - VFE_STATS_BF_MARGIN_Y) << 16 |
		       (in_width - VFE_STATS_BF_MARGIN_X),
		       vfe->base + VFE_STATS_BF_ACTIVE_WINDOW_CFG + 4);
	writel_relaxed(0, vfe->base + VFE_STATS_BF_SHIFT_BITS_CFG);
	vfe_stats_bf_filters(vfe);
	stats->bf_roi_dirty = false;
	vfe_stats_bf_dmi(line);

	writel_relaxed(STATS_AWB_BG_EN | STATS_BHIST_EN | STATS_BF_EN,
		       vfe->base + VFE_MODULE_STATS_EN);

	for (i = 0; i < VFE_STATS_COUNT; i++)
		vfe_stats_wm_start(vfe, vfe_stats_output[i].wm,
				   stats->dma + vfe_stats_output[i].offset);
	mutex_unlock(&line->ife_config_lock);

	return 0;
}

void vfe_17x_stats_stop(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	unsigned int i;

	lockdep_assert_held(&vfe->output_lock);
	if (!line->stats)
		return;
	writel_relaxed(0, vfe->base + VFE_MODULE_STATS_EN);
	for (i = 0; i < VFE_STATS_COUNT; i++)
		writel(0, vfe->base + VFE_BUS_WM_CFG(vfe_stats_output[i].wm));
	vfe_17x_pdaf_stop(line);
}

void vfe_17x_stats_isr(struct vfe_device *vfe, u32 status)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_17x_stats *stats;
	unsigned long flags;
	unsigned int i;
	u32 sequence;

	if (!(status & VFE_17X_STATS_IRQ_MASK))
		return;

	spin_lock_irqsave(&vfe->output_lock, flags);
	stats = line->stats;
	if (!stats || line->output.state != VFE_OUTPUT_ON)
		goto unlock_output;

	sequence = line->output.sof_sequence ? line->output.sof_sequence - 1 : 0;
	spin_lock(&stats->lock);
	if (stats->pending_sequence != sequence) {
		stats->pending_sequence = sequence;
		stats->done = 0;
	}
	for (i = 0; i < VFE_STATS_COUNT; i++) {
		unsigned long busy;
		unsigned int next;

		if (!(status & BIT(vfe_stats_output[i].wm)))
			continue;

		dma_rmb();
		stats->completed[i] = stats->queued[i][0];
		stats->queued[i][0] = stats->queued[i][1];
		busy = BIT(stats->completed[i]) | BIT(stats->queued[i][0]);
		if (stats->ready)
			busy |= BIT(stats->snapshot[i]);
		if (stats->reading)
			busy |= BIT(stats->reader[i]);

		next = ffz(busy);
		stats->queued[i][1] = next;
		vfe_stats_wm_queue(vfe, vfe_stats_output[i].wm,
				   stats->dma + next * VFE_STATS_DMA_SIZE +
				   vfe_stats_output[i].offset);
		stats->done |= BIT(i);
	}
	if (stats->done == VFE_STATS_ALL_DONE) {
		stats->sensor_valid = vfe_sensor_state(line, sequence ? sequence - 1 : 0,
						       &stats->sensor);
		memcpy(stats->snapshot, stats->completed, sizeof(stats->snapshot));
		stats->sequence = sequence;
		stats->timestamp = ktime_get_ns();
		stats->ready = true;
		stats->done = 0;
	}
	spin_unlock(&stats->lock);

	/*
	 * Reprogram BF ROI LUT immediately after WM14 completes so Bank 0 is
	 * updated during the idle bottom-margin/blanking window between frames.
	 */
	if ((status & BIT(VFE_STATS_BF_WM)) && stats->bf_roi_dirty) {
		vfe_stats_bf_dmi(line);
		stats->bf_roi_dirty = false;
	}

unlock_output:
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

long vfe_17x_get_stats(struct camss_video *vid,
		       struct v4l2_qcom_camss_stats *request)
{
	struct vfe_line *line = container_of(vid, struct vfe_line, video_out);
	/* Pair with the buffer publication in vfe_17x_stats_start(). */
	struct vfe_17x_stats *stats = smp_load_acquire(&line->stats);
	unsigned long flags;
	void __user *destinations[] = {
		u64_to_user_ptr(request->awb_bg),
		u64_to_user_ptr(request->bhist),
		u64_to_user_ptr(request->bf),
	};
	unsigned int i;
	long ret = 0;

	BUILD_BUG_ON(ARRAY_SIZE(destinations) != VFE_STATS_COUNT);
	if (line->id != VFE_LINE_PIX || !stats)
		return -ENODATA;
	if (request->version != V4L2_QCOM_CAMSS_STATS_VERSION || request->reserved)
		return -EINVAL;
	if (!request->awb_bg || !request->bhist || !request->bf)
		return -EINVAL;

	if (mutex_lock_interruptible(&stats->read_lock))
		return -ERESTARTSYS;

	spin_lock_irqsave(&stats->lock, flags);
	if (!stats->ready) {
		ret = -EAGAIN;
	} else {
		memcpy(stats->reader, stats->snapshot, sizeof(stats->reader));
		stats->reading = true;
		request->sequence = stats->sequence;
		request->timestamp = stats->timestamp;
		request->flags = stats->sensor_valid ? V4L2_QCOM_CAMSS_STATS_SENSOR_CONTROLS : 0;
		request->exposure_lines = stats->sensor_valid ? stats->sensor.exposure : 0;
		request->analogue_gain = stats->sensor_valid ? stats->sensor.gain : 0;
		request->reserved1 = 0;
	}
	spin_unlock_irqrestore(&stats->lock, flags);
	if (ret)
		goto out;

	request->awb_bg_regions = V4L2_QCOM_CAMSS_AWB_BG_REGIONS;
	request->bhist_bins = V4L2_QCOM_CAMSS_BHIST_BINS;
	request->bf_regions = V4L2_QCOM_CAMSS_BF_ROIS;
	for (i = 0; i < VFE_STATS_COUNT; i++) {
		const void *src = stats->cpu + stats->reader[i] * VFE_STATS_DMA_SIZE +
				  vfe_stats_output[i].offset;

		if (copy_to_user(destinations[i], src, vfe_stats_output[i].size)) {
			ret = -EFAULT;
			break;
		}
	}
	spin_lock_irqsave(&stats->lock, flags);
	stats->reading = false;
	spin_unlock_irqrestore(&stats->lock, flags);
out:
	mutex_unlock(&stats->read_lock);
	return ret;
}

struct vfe_17x_pdaf {
	void *cpu;
	dma_addr_t dma;
	size_t slot_size;
	u32 width;
	u32 height;
	u32 stride;
	u32 frame_bytes;
	struct mutex read_lock;
	spinlock_t lock;
	u8 queued[2];
	u8 snapshot;
	u8 reader;
	bool reading;
	bool ready;
	u32 sequence;
	u64 timestamp;
};

static void vfe_pdaf_wm_queue(struct vfe_device *vfe, dma_addr_t addr,
			      u32 frame_bytes)
{
	writel_relaxed(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PDAF_WM));
	writel_relaxed(frame_bytes, vfe->base + VFE_BUS_WM_FRAME_INC(VFE_PDAF_WM));
	vfe->res->hw_ops->reg_update(vfe, VFE_LINE_RDI1);
}

int vfe_17x_pdaf_start(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	const struct v4l2_qcom_camss_pdaf_cfg *cfg = &line->ife_pdaf;
	struct vfe_17x_pdaf *pdaf = line->pdaf;
	unsigned long flags;
	size_t frame_bytes, slot_size;
	u32 mask;

	if (!cfg->enable || line->dual_ife || vfe->res->is_lite)
		return 0;

	if (vfe->line[VFE_LINE_RDI1].output.state != VFE_OUTPUT_OFF)
		return -EBUSY;

	frame_bytes = (size_t)cfg->stride * cfg->height;
	if (!frame_bytes || frame_bytes > VFE_PDAF_MAX_FRAME_BYTES)
		return -EINVAL;
	slot_size = PAGE_ALIGN(frame_bytes + PAGE_SIZE);

	if (!pdaf) {
		pdaf = devm_kzalloc(vfe->camss->dev, sizeof(*pdaf), GFP_KERNEL);
		if (!pdaf)
			return -ENOMEM;
		spin_lock_init(&pdaf->lock);
		mutex_init(&pdaf->read_lock);
		smp_store_release(&line->pdaf, pdaf);
	}

	mutex_lock(&pdaf->read_lock);
	if (pdaf->slot_size != slot_size) {
		if (pdaf->cpu) {
			dma_free_coherent(vfe->camss->dev,
					  VFE_PDAF_SLOTS * pdaf->slot_size,
					  pdaf->cpu, pdaf->dma);
			pdaf->cpu = NULL;
			pdaf->dma = 0;
			pdaf->slot_size = 0;
		}
		pdaf->cpu = dma_alloc_coherent(vfe->camss->dev,
					       VFE_PDAF_SLOTS * slot_size,
					       &pdaf->dma, GFP_KERNEL);
		if (!pdaf->cpu) {
			mutex_unlock(&pdaf->read_lock);
			return -ENOMEM;
		}
		pdaf->slot_size = slot_size;
	}

	spin_lock_irqsave(&pdaf->lock, flags);
	pdaf->width = cfg->width;
	pdaf->height = cfg->height;
	pdaf->stride = cfg->stride;
	pdaf->frame_bytes = frame_bytes;
	pdaf->queued[0] = 0;
	pdaf->queued[1] = 1;
	pdaf->snapshot = 0;
	pdaf->ready = false;
	pdaf->sequence = 0;
	pdaf->timestamp = 0;
	spin_unlock_irqrestore(&pdaf->lock, flags);
	mutex_unlock(&pdaf->read_lock);

	spin_lock_irqsave(&vfe->output_lock, flags);
	vfe->res->hw_ops->reg_update_clear(vfe, VFE_LINE_RDI1);
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_PDAF_WM));
	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(VFE_PDAF_WM));
	writel_relaxed(0xff01, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(VFE_PDAF_WM));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(VFE_PDAF_WM));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_PDAF_WM));
	writel_relaxed(0xff01, vfe->base + VFE_BUS_WM_STRIDE(VFE_PDAF_WM));
	writel_relaxed(0x3, vfe->base + VFE_BUS_WM_CFG(VFE_PDAF_WM));

	vfe_pdaf_wm_queue(vfe, pdaf->dma, pdaf->frame_bytes);
	vfe_pdaf_wm_queue(vfe, pdaf->dma + pdaf->slot_size, pdaf->frame_bytes);

	writel_relaxed(BIT(VFE_PDAF_WM), vfe->base + VFE_BUS_IRQ_CLEAR_1);
	writel(1, vfe->base + VFE_BUS_IRQ_CLEAR_GLOBAL);
	mask = readl_relaxed(vfe->base + VFE_BUS_IRQ_MASK_1);
	writel(mask | BIT(VFE_PDAF_WM), vfe->base + VFE_BUS_IRQ_MASK_1);

	line->pdaf_active = true;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (vfe->id < vfe->camss->res->csid_num)
		msm_csid_pdaf_setup(&vfe->camss->csid[vfe->id], true,
				    cfg->vc, cfg->dt);

	return 0;
}

void vfe_17x_pdaf_stop(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	u32 mask;

	lockdep_assert_held(&vfe->output_lock);
	if (!line->pdaf_active)
		return;

	mask = readl_relaxed(vfe->base + VFE_BUS_IRQ_MASK_1);
	writel(mask & ~BIT(VFE_PDAF_WM), vfe->base + VFE_BUS_IRQ_MASK_1);
	writel(0, vfe->base + VFE_BUS_WM_CFG(VFE_PDAF_WM));
	readl(vfe->base + VFE_BUS_WM_CFG(VFE_PDAF_WM));
	vfe->res->hw_ops->reg_update_clear(vfe, VFE_LINE_RDI1);
	line->pdaf_active = false;
}

void vfe_17x_pdaf_cleanup(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_17x_pdaf *pdaf = smp_load_acquire(&line->pdaf);

	if (!pdaf)
		return;

	mutex_lock(&pdaf->read_lock);
	if (pdaf->cpu) {
		dma_free_coherent(vfe->camss->dev,
				  VFE_PDAF_SLOTS * pdaf->slot_size,
				  pdaf->cpu, pdaf->dma);
		pdaf->cpu = NULL;
		pdaf->dma = 0;
		pdaf->slot_size = 0;
	}
	mutex_unlock(&pdaf->read_lock);
}

void vfe_17x_pdaf_isr(struct vfe_device *vfe)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_17x_pdaf *pdaf;
	unsigned long flags, busy;
	unsigned int next;
	u8 completed;

	spin_lock_irqsave(&vfe->output_lock, flags);
	pdaf = line->pdaf;
	if (!pdaf || !line->pdaf_active || line->output.state != VFE_OUTPUT_ON) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		return;
	}

	spin_lock(&pdaf->lock);
	dma_rmb();
	completed = pdaf->queued[0];
	pdaf->queued[0] = pdaf->queued[1];
	pdaf->snapshot = completed;
	pdaf->sequence = line->output.sof_sequence ?
			 line->output.sof_sequence - 1 : 0;
	pdaf->timestamp = ktime_get_ns();
	pdaf->ready = true;

	busy = BIT(pdaf->queued[0]) | BIT(pdaf->snapshot);
	if (pdaf->reading)
		busy |= BIT(pdaf->reader);
	next = ffz(busy);
	if (next >= VFE_PDAF_SLOTS)
		next = pdaf->queued[0];
	pdaf->queued[1] = next;
	vfe_pdaf_wm_queue(vfe, pdaf->dma + next * pdaf->slot_size,
			  pdaf->frame_bytes);
	spin_unlock(&pdaf->lock);
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

long vfe_17x_get_pdaf(struct camss_video *vid,
		      struct v4l2_qcom_camss_pdaf_buf *req)
{
	struct vfe_line *line = container_of(vid, struct vfe_line, video_out);
	struct vfe_17x_pdaf *pdaf = smp_load_acquire(&line->pdaf);
	unsigned long flags;
	u32 copy_lines, offset_y, stride, height;
	long ret = 0;

	if (line->id != VFE_LINE_PIX || !pdaf)
		return -ENODATA;
	if (req->version != V4L2_QCOM_CAMSS_PDAF_VERSION || req->reserved)
		return -EINVAL;
	if (!req->data)
		return -EINVAL;

	if (mutex_lock_interruptible(&pdaf->read_lock))
		return -ERESTARTSYS;

	spin_lock_irqsave(&pdaf->lock, flags);
	if (!pdaf->ready || !pdaf->cpu) {
		ret = -EAGAIN;
	} else {
		height = pdaf->height;
		stride = pdaf->stride;
		offset_y = req->offset_y;
		copy_lines = req->copy_lines ? req->copy_lines : height;
		if (offset_y >= height || copy_lines > height - offset_y) {
			ret = -ERANGE;
		} else {
			pdaf->reader = pdaf->snapshot;
			pdaf->reading = true;
			req->sequence = pdaf->sequence;
			req->timestamp = pdaf->timestamp;
			req->width = pdaf->width;
			req->height = height;
			req->stride = stride;
			req->copy_lines = copy_lines;
		}
	}
	spin_unlock_irqrestore(&pdaf->lock, flags);
	if (ret)
		goto out;

	if (copy_to_user(u64_to_user_ptr(req->data),
			 pdaf->cpu + pdaf->reader * pdaf->slot_size +
			 (size_t)offset_y * stride,
			 (size_t)copy_lines * stride))
		ret = -EFAULT;

	spin_lock_irqsave(&pdaf->lock, flags);
	pdaf->reading = false;
	spin_unlock_irqrestore(&pdaf->lock, flags);
out:
	mutex_unlock(&pdaf->read_lock);
	return ret;
}
