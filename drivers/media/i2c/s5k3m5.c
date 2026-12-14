// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2025 Linaro Ltd

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K3M5_LINK_FREQ_720MHZ		(720 * HZ_PER_MHZ)
#define S5K3M5_LINK_FREQ_360MHZ		(360 * HZ_PER_MHZ)
#define S5K3M5_LINK_FREQ_400MHZ		(400 * HZ_PER_MHZ)
#define S5K3M5_LINK_FREQ_180MHZ		(180 * HZ_PER_MHZ)
#define S5K3M5_MCLK_FREQ_19P2MHZ		(19200 * HZ_PER_KHZ)
#define S5K3M5_PIXEL_RATE		483200000ULL
#define S5K3M5_DATA_LANES		4

/* Register map is similar to MIPI CCS compliant camera sensors */
#define S5K3M5_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K3M5_CHIP_ID			0x30d5

/* Both streaming and flipping settings are controlled at the same time */
#define S5K3M5_REG_CTRL_MODE		CCI_REG16(0x0100)
#define S5K3M5_MODE_STREAMING		BIT(8)
#define S5K3M5_VFLIP			BIT(1)
#define S5K3M5_HFLIP			BIT(0)

#define S5K3M5_REG_GROUP_HOLD		CCI_REG16(0x0104)

#define S5K3M5_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3M5_EXPOSURE_MIN		8
#define S5K3M5_EXPOSURE_STEP		1
#define S5K3M5_EXPOSURE_MARGIN		4

#define S5K3M5_REG_AGAIN		CCI_REG16(0x0204)
#define S5K3M5_AGAIN_MIN		32
#define S5K3M5_AGAIN_MAX		512
#define S5K3M5_AGAIN_STEP		1
#define S5K3M5_AGAIN_DEFAULT		32

#define S5K3M5_REG_VTS			CCI_REG16(0x0340)
#define S5K3M5_VTS_MAX			0xffff

#define S5K3M5_REG_HTS			CCI_REG16(0x0342)
#define S5K3M5_REG_X_ADDR_START		CCI_REG16(0x0344)
#define S5K3M5_REG_Y_ADDR_START		CCI_REG16(0x0346)
#define S5K3M5_REG_X_ADDR_END		CCI_REG16(0x0348)
#define S5K3M5_REG_Y_ADDR_END		CCI_REG16(0x034a)
#define S5K3M5_REG_X_OUTPUT_SIZE	CCI_REG16(0x034c)
#define S5K3M5_REG_Y_OUTPUT_SIZE	CCI_REG16(0x034e)

#define S5K3M5_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define to_s5k3m5(_sd)			container_of(_sd, struct s5k3m5, sd)

static const s64 s5k3m5_link_freq_menu[] = {
	S5K3M5_LINK_FREQ_720MHZ,
	S5K3M5_LINK_FREQ_360MHZ,
	S5K3M5_LINK_FREQ_400MHZ,
	S5K3M5_LINK_FREQ_180MHZ,
};

/* List of supported formats to cover horizontal and vertical flip controls */
static const u32 s5k3m5_mbus_formats[] = {
	MEDIA_BUS_FMT_SGBRG10_1X10,	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,	MEDIA_BUS_FMT_SGRBG10_1X10,
};

struct s5k3m5_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k3m5_mode {
	u32 width;			/* Frame width in pixels */
	u32 height;			/* Frame height in pixels */
	u32 hts;			/* Horizontal timing size */
	u32 vts;			/* Default vertical timing size */
	u32 exposure;			/* Default exposure value */
	u8 link_freq_index;
	struct v4l2_rect crop;

	const struct s5k3m5_reg_list reg_list;	/* Sensor register setting */
};

static const char * const s5k3m5_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

static const char * const s5k3m5_supply_names[] = {
	"vddd",		/* Digital core power */
	"vdda",		/* Analog power */
	"vddio",	/* Digital I/O power */
};

#define S5K3M5_NUM_SUPPLIES	ARRAY_SIZE(s5k3m5_supply_names)

struct s5k3m5 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *mclk_request_gpio;
	struct regulator_bulk_data supplies[S5K3M5_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	/* Frame length and exposure must be validated and latched together. */
	struct {
		struct v4l2_ctrl *exposure;
		struct v4l2_ctrl *analogue_gain;
		struct v4l2_ctrl *vblank;
	};
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;

	const struct s5k3m5_mode *mode;
};

static const struct cci_reg_sequence s5k3m5_init_regs[] = {
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e18), 0x0040 },
	{ CCI_REG16(0x0ef6), 0x0100 },
	{ CCI_REG16(0x1066), 0x000c },
	{ CCI_REG16(0x12f2), 0x0f0f },
	{ CCI_REG16(0x12f6), 0x7008 },
	{ CCI_REG16(0x12f8), 0x3d09 },
	{ CCI_REG16(0x13dc), 0x806f },
	{ CCI_REG16(0x13de), 0x0000 },
	{ CCI_REG16(0x1662), 0x1e00 },
	{ CCI_REG16(0x1a40), 0x0100 },
	{ CCI_REG16(0x1c9a), 0x0000 },
	{ CCI_REG16(0x1c9c), 0x0000 },
	{ CCI_REG16(0x1c9e), 0x0000 },
	{ CCI_REG16(0x1ca0), 0x0000 },
	{ CCI_REG16(0x1ca2), 0x0000 },
	{ CCI_REG16(0x1ca4), 0x0000 },
	{ CCI_REG16(0x1ca6), 0x0000 },
	{ CCI_REG16(0x1ca8), 0x0000 },
	{ CCI_REG16(0x1caa), 0x0000 },
	{ CCI_REG16(0x1cac), 0x0000 },
	{ CCI_REG16(0x1cae), 0x0000 },
	{ CCI_REG16(0x1cb0), 0x0000 },
	{ CCI_REG16(0x1cb2), 0x0000 },
	{ CCI_REG16(0x1cb4), 0x0000 },
	{ CCI_REG16(0x1cb6), 0x0000 },
	{ CCI_REG16(0x1cb8), 0x0000 },
	{ CCI_REG16(0x23b0), 0x0100 },
	{ CCI_REG16(0x23b2), 0x0001 },
	{ CCI_REG16(0x1ff6), 0x0100 },
	{ CCI_REG16(0x0ff2), 0x0020 },
	{ CCI_REG16(0x0fe4), 0x0100 },
	{ CCI_REG16(0x0fe6), 0x07d0 },
	{ CCI_REG16(0x12f6), 0x7008 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0x0bc6), 0x0000 },
	{ CCI_REG16(0xf44a), 0x0007 },
	{ CCI_REG16(0xf456), 0x000a },
	{ CCI_REG16(0xf46c), 0xbfa0 },
	{ CCI_REG16(0xf46e), 0x00c3 },
};

static const struct cci_reg_sequence s5k3m5_4032x3024_30fps_regs[] = {
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e4c), 0x0101 },
	{ CCI_REG16(0x0e4a), 0x00a6 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0202), 0x0100 },
	{ CCI_REG16(0x0204), 0x0020 },
	{ CCI_REG16(0x020e), 0x0100 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0226), 0x0100 },
	{ CCI_REG16(0x0230), 0x0100 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x012e },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0002 },
	{ CCI_REG16(0x0310), 0x004b },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0340), 0x0c64 },
	{ CCI_REG16(0x0342), 0x13d0 },
	{ CCI_REG16(0x0344), 0x0060 },
	{ CCI_REG16(0x0346), 0x0038 },
	{ CCI_REG16(0x0348), 0x101f },
	{ CCI_REG16(0x034a), 0x0c07 },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x0bd0 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0d06), 0x0000 },
	{ CCI_REG16(0x0d08), 0x0000 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3m5_4032x2272_30fps_regs[] = {
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e4c), 0x0101 },
	{ CCI_REG16(0x0e4a), 0x00a6 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0202), 0x0100 },
	{ CCI_REG16(0x0204), 0x0020 },
	{ CCI_REG16(0x020e), 0x0100 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0226), 0x0100 },
	{ CCI_REG16(0x0230), 0x0100 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x012e },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0002 },
	{ CCI_REG16(0x0310), 0x004b },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0340), 0x0970 },
	{ CCI_REG16(0x0342), 0x1a08 },
	{ CCI_REG16(0x0344), 0x0060 },
	{ CCI_REG16(0x0346), 0x01b0 },
	{ CCI_REG16(0x0348), 0x101f },
	{ CCI_REG16(0x034a), 0x0a8f },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x08e0 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0d06), 0x0000 },
	{ CCI_REG16(0x0d08), 0x0000 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3m5_2016x1512_30fps_regs[] = {
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e4c), 0x0101 },
	{ CCI_REG16(0x0e4a), 0x0064 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0202), 0x0100 },
	{ CCI_REG16(0x0204), 0x0020 },
	{ CCI_REG16(0x020e), 0x0100 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0226), 0x0100 },
	{ CCI_REG16(0x0230), 0x0100 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x012e },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0002 },
	{ CCI_REG16(0x0310), 0x004b },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0340), 0x066a },
	{ CCI_REG16(0x0342), 0x2650 },
	{ CCI_REG16(0x0344), 0x0060 },
	{ CCI_REG16(0x0346), 0x0038 },
	{ CCI_REG16(0x0348), 0x101f },
	{ CCI_REG16(0x034a), 0x0c07 },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x05e8 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0404), 0x2000 },
	{ CCI_REG16(0x0900), 0x0112 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0d06), 0x01f8 },
	{ CCI_REG16(0x0d08), 0x02f0 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3m5_2016x1136_60fps_regs[] = {
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e4c), 0x0101 },
	{ CCI_REG16(0x0e4a), 0x0064 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0202), 0x0100 },
	{ CCI_REG16(0x0204), 0x0020 },
	{ CCI_REG16(0x020e), 0x0100 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0226), 0x0100 },
	{ CCI_REG16(0x0230), 0x0100 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x012e },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0310), 0x007d },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0340), 0x04f0 },
	{ CCI_REG16(0x0342), 0x18e0 },
	{ CCI_REG16(0x0344), 0x0060 },
	{ CCI_REG16(0x0346), 0x01b0 },
	{ CCI_REG16(0x0348), 0x101f },
	{ CCI_REG16(0x034a), 0x0a8f },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x0470 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0404), 0x2000 },
	{ CCI_REG16(0x0900), 0x0112 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0d06), 0x01f8 },
	{ CCI_REG16(0x0d08), 0x0230 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3m5_1008x568_120fps_regs[] = {
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e4c), 0x0101 },
	{ CCI_REG16(0x0e4a), 0x002a },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0202), 0x0100 },
	{ CCI_REG16(0x0204), 0x0020 },
	{ CCI_REG16(0x020e), 0x0100 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0226), 0x0100 },
	{ CCI_REG16(0x0230), 0x0100 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x012e },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0310), 0x0071 },
	{ CCI_REG16(0x0312), 0x0002 },
	{ CCI_REG16(0x0340), 0x02b7 },
	{ CCI_REG16(0x0342), 0x16a0 },
	{ CCI_REG16(0x0344), 0x0060 },
	{ CCI_REG16(0x0346), 0x01b0 },
	{ CCI_REG16(0x0348), 0x101f },
	{ CCI_REG16(0x034a), 0x0a8f },
	{ CCI_REG16(0x034c), 0x03f0 },
	{ CCI_REG16(0x034e), 0x0238 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0007 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0404), 0x4000 },
	{ CCI_REG16(0x0900), 0x0114 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0001 },
	{ CCI_REG16(0x0d06), 0x0000 },
	{ CCI_REG16(0x0d08), 0x0000 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct s5k3m5_mode s5k3m5_supported_modes[] = {
	{
		.width = 4032,
		.height = 3024,
		.hts = 5072,
		.vts = 3172,
		.exposure = 256,
		.link_freq_index = 0,
		.crop = { 0, 0, 4032, 3024 },
		.reg_list = {
			.regs = s5k3m5_4032x3024_30fps_regs,
			.num_regs = ARRAY_SIZE(s5k3m5_4032x3024_30fps_regs),
		},
	},
	{
		.width = 4032,
		.height = 2272,
		.hts = 6664,
		.vts = 2416,
		.exposure = 256,
		.link_freq_index = 0,
		.crop = { 0, 376, 4032, 2272 },
		.reg_list = {
			.regs = s5k3m5_4032x2272_30fps_regs,
			.num_regs = ARRAY_SIZE(s5k3m5_4032x2272_30fps_regs),
		},
	},
	{
		.width = 2016,
		.height = 1512,
		.hts = 9808,
		.vts = 1642,
		.exposure = 256,
		.link_freq_index = 1,
		.crop = { 0, 0, 4032, 3024 },
		.reg_list = {
			.regs = s5k3m5_2016x1512_30fps_regs,
			.num_regs = ARRAY_SIZE(s5k3m5_2016x1512_30fps_regs),
		},
	},
	{
		.width = 2016,
		.height = 1136,
		.hts = 6368,
		.vts = 1264,
		.exposure = 256,
		.link_freq_index = 2,
		.crop = { 0, 376, 4032, 2272 },
		.reg_list = {
			.regs = s5k3m5_2016x1136_60fps_regs,
			.num_regs = ARRAY_SIZE(s5k3m5_2016x1136_60fps_regs),
		},
	},
	{
		.width = 1008,
		.height = 568,
		.hts = 5792,
		.vts = 695,
		.exposure = 256,
		.link_freq_index = 3,
		.crop = { 0, 376, 4032, 2272 },
		.reg_list = {
			.regs = s5k3m5_1008x568_120fps_regs,
			.num_regs = ARRAY_SIZE(s5k3m5_1008x568_120fps_regs),
		},
	},
};

static int s5k3m5_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3m5 *sensor = container_of(ctrl->handler, struct s5k3m5, ctrl_handler);

	if (ctrl->id == V4L2_CID_EXPOSURE) {
		int max_exposure = sensor->mode->height + sensor->vblank->val - S5K3M5_EXPOSURE_MARGIN;

		ctrl->val = min(ctrl->val, max_exposure);
	}
	return 0;
}

static int s5k3m5_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3m5 *s5k3m5 = container_of(ctrl->handler, struct s5k3m5,
					     ctrl_handler);
	const struct s5k3m5_mode *mode = s5k3m5->mode;
	int ret, release;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The orientation settings are applied along with streaming */
		return 0;
	}

	/* V4L2 controls are applied, when sensor is powered up for streaming */
	if (pm_runtime_get_if_in_use(s5k3m5->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k3m5->regmap, S5K3M5_REG_GROUP_HOLD, 0x0100, NULL);
		cci_write(s5k3m5->regmap, S5K3M5_REG_VTS,
			  s5k3m5->vblank->val + mode->height, &ret);
		cci_write(s5k3m5->regmap, S5K3M5_REG_EXPOSURE,
			  s5k3m5->exposure->val, &ret);
		cci_write(s5k3m5->regmap, S5K3M5_REG_AGAIN,
			  s5k3m5->analogue_gain->val, &ret);
		release = cci_write(s5k3m5->regmap, S5K3M5_REG_GROUP_HOLD, 0, NULL);
		if (!ret)
			ret = release;
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5k3m5->regmap, S5K3M5_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5k3m5->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k3m5_ctrl_ops = {
	.s_ctrl = s5k3m5_set_ctrl,
	.try_ctrl = s5k3m5_try_ctrl,
};

static int s5k3m5_init_controls(struct s5k3m5 *s5k3m5)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k3m5->ctrl_handler;
	const struct s5k3m5_mode *mode = s5k3m5->mode;
	s64 pixel_rate, hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 9);

	s5k3m5->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, NULL,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k3m5_link_freq_menu) - 1,
						   mode->link_freq_index,
						   s5k3m5_link_freq_menu);
	if (s5k3m5->link_freq)
		s5k3m5->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* The timing PLL is independent of the MIPI output clock. */
	pixel_rate = S5K3M5_PIXEL_RATE;
	s5k3m5->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3m5_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       0, pixel_rate, 1, pixel_rate);

	hblank = mode->hts - mode->width;
	s5k3m5->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3m5_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (s5k3m5->hblank)
		s5k3m5->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k3m5->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3m5_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K3M5_VTS_MAX - mode->height, 1,
					   vblank);

	s5k3m5->analogue_gain =
		v4l2_ctrl_new_std(ctrl_hdlr, &s5k3m5_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
				  S5K3M5_AGAIN_MIN, S5K3M5_AGAIN_MAX,
				  S5K3M5_AGAIN_STEP, S5K3M5_AGAIN_DEFAULT);

	exposure_max = S5K3M5_VTS_MAX - S5K3M5_EXPOSURE_MARGIN;
	s5k3m5->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3m5_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3M5_EXPOSURE_MIN,
					     exposure_max,
					     S5K3M5_EXPOSURE_STEP,
					     mode->exposure);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5k3m5_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3m5_test_pattern_menu) - 1,
				     0, 0, s5k3m5_test_pattern_menu);

	s5k3m5->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3m5_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k3m5->hflip)
		s5k3m5->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k3m5->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3m5_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k3m5->vflip)
		s5k3m5->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5k3m5->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5k3m5_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}
	v4l2_ctrl_cluster(3, &s5k3m5->exposure);

	s5k3m5->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5k3m5_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);
	const struct s5k3m5_reg_list *reg_list = &s5k3m5->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s5k3m5->dev);
	if (ret)
		return ret;

	cci_write(s5k3m5->regmap, CCI_REG16(0x6010), 0x0001, &ret);
	if (ret)
		goto error;

	usleep_range(3 * USEC_PER_MSEC, 4 * USEC_PER_MSEC);

	cci_multi_reg_write(s5k3m5->regmap, s5k3m5_init_regs,
			    ARRAY_SIZE(s5k3m5_init_regs), &ret);
	cci_multi_reg_write(s5k3m5->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k3m5->sd.ctrl_handler);
	if (ret)
		goto error;

	/* The factory readout has both sensor flips enabled. */
	cci_write(s5k3m5->regmap, S5K3M5_REG_CTRL_MODE,
		  S5K3M5_MODE_STREAMING |
		  (!s5k3m5->vflip->val ? S5K3M5_VFLIP : 0) |
		  (!s5k3m5->hflip->val ? S5K3M5_HFLIP : 0), &ret);
	if (ret)
		goto error;

	__v4l2_ctrl_grab(s5k3m5->hflip, true);
	__v4l2_ctrl_grab(s5k3m5->vflip, true);

	return 0;

error:
	dev_err(s5k3m5->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k3m5->dev);

	return ret;
}

static int s5k3m5_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);
	int ret;

	ret = cci_write(s5k3m5->regmap, S5K3M5_REG_CTRL_MODE, 0, NULL);
	if (ret)
		dev_err(s5k3m5->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(s5k3m5->hflip, false);
	__v4l2_ctrl_grab(s5k3m5->vflip, false);
	pm_runtime_put_autosuspend(s5k3m5->dev);

	return ret;
}

static u32 s5k3m5_get_format_code(struct s5k3m5 *s5k3m5)
{
	unsigned int i;

	i = (s5k3m5->vflip->val ? 2 : 0) | (s5k3m5->hflip->val ? 1 : 0);

	return s5k3m5_mbus_formats[i];
}

static void s5k3m5_update_pad_format(struct s5k3m5 *s5k3m5,
				     const struct s5k3m5_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k3m5_get_format_code(s5k3m5);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k3m5_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);
	s64 hblank, vblank;
	const struct s5k3m5_mode *mode;

	mode = v4l2_find_nearest_size(s5k3m5_supported_modes,
				      ARRAY_SIZE(s5k3m5_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k3m5_update_pad_format(s5k3m5, mode, &fmt->format);

	/* Format code could be updated with respect to flip controls */
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k3m5->mode == mode)
		goto set_format;

	s5k3m5->mode = mode;
	__v4l2_ctrl_s_ctrl(s5k3m5->link_freq, mode->link_freq_index);

	/* Update limits and set FPS and exposure to default values */
	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(s5k3m5->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(s5k3m5->vblank, vblank,
				 S5K3M5_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s5k3m5->vblank, vblank);

	__v4l2_ctrl_modify_range(s5k3m5->exposure, S5K3M5_EXPOSURE_MIN,
				 S5K3M5_VTS_MAX - S5K3M5_EXPOSURE_MARGIN,
				 S5K3M5_EXPOSURE_STEP, mode->exposure);
	__v4l2_ctrl_s_ctrl(s5k3m5->exposure, mode->exposure);

	if (s5k3m5->sd.ctrl_handler->error)
		return s5k3m5->sd.ctrl_handler->error;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5k3m5_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);

	/* Media bus code index is constant, but code formats are not */
	if (code->index > 0)
		return -EINVAL;

	code->code = s5k3m5_get_format_code(s5k3m5);

	return 0;
}

static int s5k3m5_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);

	if (fse->index >= ARRAY_SIZE(s5k3m5_supported_modes))
		return -EINVAL;

	if (fse->code != s5k3m5_get_format_code(s5k3m5))
		return -EINVAL;

	fse->min_width = s5k3m5_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k3m5_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k3m5_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *format;
	const struct s5k3m5_mode *mode;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		format = v4l2_subdev_state_get_format(sd_state, 0);
		mode = v4l2_find_nearest_size(s5k3m5_supported_modes,
					      ARRAY_SIZE(s5k3m5_supported_modes),
					      width, height,
					      format->width, format->height);
		sel->r = mode->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = s5k3m5_supported_modes[0].crop;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k3m5_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			/* Media bus code depends on current flip controls */
			.width = s5k3m5->mode->width,
			.height = s5k3m5->mode->height,
		},
	};

	s5k3m5_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops s5k3m5_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3m5_pad_ops = {
	.set_fmt = s5k3m5_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k3m5_get_selection,
	.enum_mbus_code = s5k3m5_enum_mbus_code,
	.enum_frame_size = s5k3m5_enum_frame_size,
	.enable_streams = s5k3m5_enable_streams,
	.disable_streams = s5k3m5_disable_streams,
};

static const struct v4l2_subdev_ops s5k3m5_subdev_ops = {
	.video = &s5k3m5_video_ops,
	.pad = &s5k3m5_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3m5_internal_ops = {
	.init_state = s5k3m5_init_state,
};

static const struct media_entity_operations s5k3m5_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k3m5_identify_sensor(struct s5k3m5 *s5k3m5)
{
	u64 val;
	int ret;

	ret = cci_read(s5k3m5->regmap, S5K3M5_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(s5k3m5->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != S5K3M5_CHIP_ID) {
		dev_err(s5k3m5->dev, "chip id mismatch: %x!=%llx\n",
			S5K3M5_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int s5k3m5_check_hwcfg(struct s5k3m5 *s5k3m5)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k3m5->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = S5K3M5_DATA_LANES,
			},
		},
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K3M5_DATA_LANES) {
		dev_err(s5k3m5->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k3m5->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3m5_link_freq_menu,
				       ARRAY_SIZE(s5k3m5_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k3m5_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);
	unsigned int i;
	int ret;

	/* The factory sequence enables VDIG, VANA and VIO in that order. */
	for (i = 0; i < S5K3M5_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s5k3m5->supplies[i].consumer);
		if (ret)
			goto disable_regulators;
	}
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(s5k3m5->reset_gpio, 0);
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(s5k3m5->mclk);
	if (ret)
		goto assert_reset;
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(s5k3m5->mclk_request_gpio, 1);
	usleep_range(1000, 2000);

	return 0;

assert_reset:
	gpiod_set_value_cansleep(s5k3m5->reset_gpio, 1);
	usleep_range(1000, 2000);
disable_regulators:
	regulator_bulk_disable(i, s5k3m5->supplies);

	return ret;
}

static int s5k3m5_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);
	int ret;

	clk_disable_unprepare(s5k3m5->mclk);
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(s5k3m5->reset_gpio, 1);
	usleep_range(1000, 2000);

	/* Bulk disable walks the supplies in reverse: VIO, VANA, VDIG. */
	ret = regulator_bulk_disable(S5K3M5_NUM_SUPPLIES, s5k3m5->supplies);
	gpiod_set_value_cansleep(s5k3m5->mclk_request_gpio, 0);

	return ret;
}

static int s5k3m5_probe(struct i2c_client *client)
{
	struct s5k3m5 *s5k3m5;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k3m5 = devm_kzalloc_obj(&client->dev, *s5k3m5);
	if (!s5k3m5)
		return -ENOMEM;

	s5k3m5->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k3m5->sd, client, &s5k3m5_subdev_ops);

	s5k3m5->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k3m5->regmap))
		return dev_err_probe(s5k3m5->dev, PTR_ERR(s5k3m5->regmap),
				     "failed to init CCI\n");

	s5k3m5->mclk = devm_v4l2_sensor_clk_get(s5k3m5->dev, NULL);
	if (IS_ERR(s5k3m5->mclk))
		return dev_err_probe(s5k3m5->dev, PTR_ERR(s5k3m5->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5k3m5->mclk);
	if (freq != S5K3M5_MCLK_FREQ_19P2MHZ)
		return dev_err_probe(s5k3m5->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5k3m5_check_hwcfg(s5k3m5);
	if (ret)
		return dev_err_probe(s5k3m5->dev, ret,
				     "failed to check HW configuration\n");

	s5k3m5->reset_gpio = devm_gpiod_get_optional(s5k3m5->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k3m5->reset_gpio))
		return dev_err_probe(s5k3m5->dev, PTR_ERR(s5k3m5->reset_gpio),
				     "cannot get reset GPIO\n");

	s5k3m5->mclk_request_gpio = devm_gpiod_get_optional(s5k3m5->dev,
							    "mclk-request",
							    GPIOD_OUT_LOW);
	if (IS_ERR(s5k3m5->mclk_request_gpio))
		return dev_err_probe(s5k3m5->dev, PTR_ERR(s5k3m5->mclk_request_gpio),
				     "cannot get MCLK request GPIO\n");

	for (i = 0; i < S5K3M5_NUM_SUPPLIES; i++)
		s5k3m5->supplies[i].supply = s5k3m5_supply_names[i];

	ret = devm_regulator_bulk_get(s5k3m5->dev, S5K3M5_NUM_SUPPLIES,
				      s5k3m5->supplies);
	if (ret)
		return dev_err_probe(s5k3m5->dev, ret,
				     "failed to get supply regulators\n");

	/* The sensor must be powered on to read the CHIP_ID register */
	ret = s5k3m5_power_on(s5k3m5->dev);
	if (ret)
		return ret;

	ret = s5k3m5_identify_sensor(s5k3m5);
	if (ret) {
		dev_err_probe(s5k3m5->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	s5k3m5->mode = &s5k3m5_supported_modes[0];
	ret = s5k3m5_init_controls(s5k3m5);
	if (ret) {
		dev_err_probe(s5k3m5->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5k3m5->sd.state_lock = s5k3m5->ctrl_handler.lock;
	s5k3m5->sd.internal_ops = &s5k3m5_internal_ops;
	s5k3m5->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k3m5->sd.entity.ops = &s5k3m5_subdev_entity_ops;
	s5k3m5->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k3m5->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k3m5->sd.entity, 1, &s5k3m5->pad);
	if (ret) {
		dev_err_probe(s5k3m5->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&s5k3m5->sd);
	if (ret < 0) {
		dev_err_probe(s5k3m5->dev, ret,
			      "failed to init media entity pads\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(s5k3m5->dev);
	pm_runtime_enable(s5k3m5->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k3m5->sd);
	if (ret < 0) {
		dev_err_probe(s5k3m5->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(s5k3m5->dev, 1000);
	pm_runtime_use_autosuspend(s5k3m5->dev);
	pm_runtime_idle(s5k3m5->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&s5k3m5->sd);
	pm_runtime_disable(s5k3m5->dev);
	pm_runtime_set_suspended(s5k3m5->dev);

media_entity_cleanup:
	media_entity_cleanup(&s5k3m5->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(s5k3m5->sd.ctrl_handler);

power_off:
	s5k3m5_power_off(s5k3m5->dev);

	return ret;
}

static void s5k3m5_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3m5 *s5k3m5 = to_s5k3m5(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5k3m5->dev);

	if (!pm_runtime_status_suspended(s5k3m5->dev)) {
		s5k3m5_power_off(s5k3m5->dev);
		pm_runtime_set_suspended(s5k3m5->dev);
	}
}

static int __maybe_unused s5k3m5_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	struct v4l2_subdev_state *state = v4l2_subdev_lock_and_get_active_state(sd);
	bool streaming = v4l2_subdev_is_streaming(sd);

	v4l2_subdev_unlock_state(state);
	if (streaming)
		return -EBUSY;

	return pm_runtime_force_suspend(dev);
}

static const struct dev_pm_ops s5k3m5_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(s5k3m5_suspend, pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(s5k3m5_power_off, s5k3m5_power_on, NULL)
};

static const struct of_device_id s5k3m5_of_match[] = {
	{ .compatible = "samsung,s5k3m5" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k3m5_of_match);

static struct i2c_driver s5k3m5_i2c_driver = {
	.driver = {
		.name = "s5k3m5",
		.pm = &s5k3m5_pm_ops,
		.of_match_table = s5k3m5_of_match,
	},
	.probe = s5k3m5_probe,
	.remove = s5k3m5_remove,
};

module_i2c_driver(s5k3m5_i2c_driver);

MODULE_AUTHOR("Vladimir Zapolskiy <vladimir.zapolskiy@linaro.org>");
MODULE_DESCRIPTION("Samsung S5K3M5 image sensor driver");
MODULE_LICENSE("GPL");
