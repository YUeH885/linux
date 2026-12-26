// SPDX-License-Identifier: GPL-2.0-only

#include <linux/alarmtimer.h>
#include <linux/backlight.h>
#include <linux/bitops.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <soc/qcom/qcom-spmi-pmic.h>

#include "idtp9222.h"

struct pm8150b_board_thermal_trip {
	int temperature_mc;
	int clear_mc;
	int fcc_ua;
};

struct pm8150b_board_thermal_profile {
	int xo_coefficient;
	int skin_coefficient;
	int offset;
	int denominator;
	int display_offset_mc;
	const struct pm8150b_board_thermal_trip *trips;
	unsigned int num_trips;
};

#define PM8150B_FG_PROFILE_LEN	416
#define PM8150B_FG_RSLOW_LEN	4

struct pm8150b_fg_profile {
	int id_kohms;
	u8 rslow_normal[PM8150B_FG_RSLOW_LEN];
	u8 rslow_low[PM8150B_FG_RSLOW_LEN];
	u8 data[PM8150B_FG_PROFILE_LEN];
};

/* AlphaPlus KR battery data for the Tocad and LGC BL-T41 packs. */
static const struct pm8150b_fg_profile pm8150b_alphaplus_profiles[] = {
	{
		.id_kohms = 91,
		.rslow_normal = { 0x16, 0x05, 0xad, 0x13 },
		.rslow_low = { 0x9a, 0x14, 0xbc, 0x03 },
		.data = {
			0x09, 0x00, 0x85, 0xea, 0xfc, 0xe4, 0xba, 0xea, 0xfe, 0xe4, 0x00, 0x00,
			0xd7, 0xbc, 0xab, 0x8b, 0xf5, 0x87, 0xef, 0x9a, 0xfc, 0x9c, 0x1c, 0x80,
			0x16, 0x00, 0x16, 0x05, 0xad, 0x13, 0x2e, 0x05, 0xc7, 0xfb, 0xce, 0x07,
			0x32, 0x00, 0x76, 0xea, 0xf4, 0xed, 0x86, 0xda, 0x51, 0x12, 0x21, 0xe5,
			0xfc, 0x07, 0xf2, 0x1b, 0x5d, 0x0b, 0xb4, 0xda, 0x60, 0x00, 0x4d, 0x00,
			0x50, 0x00, 0x44, 0x00, 0x2b, 0x00, 0x2b, 0x00, 0x35, 0x00, 0x43, 0x00,
			0x40, 0x00, 0x45, 0x00, 0x38, 0x00, 0x60, 0x00, 0x38, 0x00, 0x40, 0x00,
			0x5b, 0x00, 0x50, 0x00, 0x46, 0x00, 0x9b, 0x00, 0x6a, 0x64, 0x56, 0x00,
			0x51, 0x08, 0x51, 0x10, 0x60, 0x00, 0x51, 0x00, 0x5b, 0x00, 0x91, 0x10,
			0x6c, 0x10, 0x5e, 0x00, 0xb9, 0x28, 0x80, 0x48, 0x69, 0x60, 0x5d, 0x0d,
			0x5f, 0x00, 0xd8, 0x08, 0xb8, 0x20, 0xef, 0x15, 0x01, 0x02, 0xd2, 0x04,
			0x69, 0x1c, 0x47, 0x03, 0xc0, 0x05, 0x77, 0x2a, 0x44, 0x17, 0x64, 0x4a,
			0x46, 0x5d, 0x25, 0x02, 0x6f, 0x0f, 0xfa, 0x21, 0x71, 0x05, 0x4c, 0x0a,
			0x52, 0x04, 0xfc, 0x1c, 0x93, 0xf9, 0x31, 0x05, 0x7a, 0x03, 0x8a, 0x17,
			0x29, 0x22, 0xd2, 0x45, 0x00, 0x5b, 0x8f, 0x10, 0xa3, 0x20, 0x5a, 0xec,
			0x93, 0xd3, 0x34, 0xcd, 0xe3, 0x1c, 0x49, 0xb3, 0x2f, 0x05, 0x75, 0xbb,
			0xac, 0x17, 0xe6, 0x8b, 0x50, 0x84, 0x61, 0xa2, 0x88, 0xa0, 0x09, 0x80,
			0x3e, 0xfa, 0xf8, 0x0d, 0x51, 0x03, 0x81, 0x05, 0x00, 0x00, 0x19, 0xdd,
			0x9b, 0xe3, 0xf4, 0xef, 0x0f, 0xe2, 0x56, 0xb5, 0x32, 0x18, 0x12, 0xe8,
			0x3b, 0xbd, 0x05, 0x02, 0x2a, 0x06, 0x2b, 0x01, 0xce, 0x07, 0x32, 0x00,
			0x76, 0x01, 0xfa, 0x02, 0x03, 0x05, 0xe7, 0x02, 0x2b, 0x02, 0xff, 0x04,
			0x54, 0x02, 0x3c, 0x03, 0xda, 0x04, 0x52, 0x00, 0x35, 0x00, 0x40, 0x00,
			0x43, 0x64, 0x48, 0x00, 0x49, 0x00, 0x44, 0x08, 0x47, 0x00, 0x46, 0x00,
			0x47, 0x00, 0x40, 0x10, 0x3d, 0x10, 0x40, 0x00, 0x56, 0x28, 0x57, 0x48,
			0x63, 0x60, 0x74, 0x0b, 0x4d, 0x00, 0x57, 0x00, 0x65, 0x08, 0x6e, 0x00,
			0x56, 0x00, 0x41, 0x00, 0x4a, 0x10, 0x58, 0x10, 0x4f, 0x00, 0x66, 0x20,
			0x7e, 0x48, 0x4a, 0x58, 0x5d, 0x0d, 0x69, 0x00, 0x69, 0x00, 0x48, 0x08,
			0xd8, 0x00, 0x9d, 0x20, 0xa9, 0x04, 0x37, 0x0b, 0x97, 0x0d, 0xb5, 0x1c,
			0xad, 0x23, 0x6a, 0x45, 0xbe, 0x5a, 0x40, 0x18, 0x71, 0x02, 0xbf, 0x04,
			0x01, 0x03, 0x6b, 0x10, 0x3f, 0x0a, 0x57, 0x20, 0xb6, 0x04, 0x62, 0x03,
			0x51, 0x05, 0xc9, 0x1c, 0x2f, 0x03, 0xc4, 0x05, 0x82, 0x02, 0x8a, 0x18,
			0xf9, 0x03, 0xc0, 0x05, 0x8a, 0x03, 0x69, 0x00, 0x8e, 0x20, 0x6d, 0x04,
			0xa2, 0x03, 0x0e, 0x05, 0xe9, 0x1c, 0x41, 0x02, 0x6a, 0x05, 0xf3, 0x02,
			0xac, 0x18, 0x52, 0x03, 0xce, 0x04, 0x20, 0x02, 0x78, 0x00, 0x85, 0x01,
			0xc0, 0x00, 0xfa, 0x00, 0xca, 0x0d, 0x00, 0x00,
		},
	},
	{
		.id_kohms = 12,
		.rslow_normal = { 0xb0, 0x05, 0xdb, 0x12 },
		.rslow_low = { 0x56, 0xf5, 0xc8, 0x13 },
		.data = {
			0x09, 0x00, 0x4f, 0x00, 0x6a, 0xdc, 0x2a, 0xe3, 0x8d, 0xdc, 0x00, 0x00,
			0x5c, 0xbc, 0x43, 0x8a, 0x04, 0x80, 0x06, 0x92, 0x25, 0x94, 0x40, 0x80,
			0x17, 0x00, 0xb0, 0x05, 0xdb, 0x12, 0xe1, 0xe3, 0x4a, 0x06, 0xce, 0x07,
			0x32, 0x00, 0x36, 0xea, 0x2c, 0xe4, 0x4c, 0xe2, 0xe1, 0x0a, 0x02, 0xed,
			0x19, 0xc4, 0x96, 0x22, 0x2d, 0x0b, 0x04, 0xdb, 0x60, 0x00, 0x48, 0x00,
			0x49, 0x00, 0x3d, 0x00, 0x2b, 0x00, 0x32, 0x00, 0x3a, 0x00, 0x46, 0x00,
			0x44, 0x00, 0x46, 0x00, 0x3d, 0x00, 0x60, 0x00, 0x3e, 0x00, 0x45, 0x00,
			0x58, 0x00, 0x50, 0x00, 0x4e, 0x00, 0xa8, 0x00, 0x70, 0x64, 0x5b, 0x00,
			0x52, 0x00, 0x4f, 0x08, 0x60, 0x00, 0x51, 0x00, 0x4a, 0x00, 0x81, 0x10,
			0x64, 0x10, 0x5d, 0x00, 0xa4, 0x28, 0x78, 0x48, 0x64, 0x58, 0x5b, 0x0e,
			0x5d, 0x00, 0xd8, 0x00, 0xc5, 0x1f, 0x1d, 0x0d, 0xf5, 0x02, 0xea, 0xfd,
			0x74, 0x1c, 0x26, 0x03, 0xd2, 0x0d, 0x71, 0x22, 0xbd, 0x17, 0x0d, 0x42,
			0xd5, 0x5d, 0x2c, 0x03, 0x69, 0x10, 0xd0, 0x1f, 0x43, 0x05, 0xe0, 0x0a,
			0xe9, 0x05, 0xe9, 0x1c, 0x9f, 0xfb, 0x3e, 0x04, 0x45, 0x0a, 0x07, 0x18,
			0xc7, 0x23, 0x53, 0x44, 0x72, 0x52, 0x7a, 0x11, 0x0e, 0x1f, 0x1b, 0xee,
			0x4f, 0xca, 0x61, 0xb6, 0xc7, 0x1c, 0xb7, 0xcb, 0x5e, 0x04, 0x36, 0xba,
			0xc8, 0x17, 0x8b, 0x8b, 0xdb, 0x84, 0xd3, 0x9b, 0x74, 0xa8, 0x09, 0x80,
			0x45, 0x02, 0x24, 0x0d, 0x23, 0x05, 0xcb, 0xe2, 0x00, 0xf8, 0x23, 0xe4,
			0xfd, 0xeb, 0xf6, 0xe7, 0x20, 0xcc, 0xe7, 0xbd, 0x9e, 0x11, 0x14, 0x00,
			0x6c, 0xd5, 0x08, 0x02, 0xd8, 0x06, 0x9b, 0x02, 0xce, 0x07, 0x32, 0x00,
			0xd7, 0x02, 0x8d, 0x02, 0xab, 0x05, 0x67, 0x05, 0xad, 0x05, 0x99, 0x02,
			0x6a, 0x03, 0xf1, 0x00, 0xaf, 0x05, 0x4b, 0x00, 0x3a, 0x00, 0x45, 0x00,
			0x4a, 0x64, 0x4c, 0x00, 0x4c, 0x00, 0x4d, 0x00, 0x4e, 0xf0, 0x4c, 0x00,
			0x4d, 0x00, 0x50, 0x10, 0x47, 0x10, 0x3f, 0x00, 0x59, 0x20, 0x5e, 0x48,
			0x69, 0x58, 0x85, 0x0e, 0x5c, 0x00, 0x65, 0x00, 0x71, 0x08, 0x7e, 0x00,
			0x85, 0x00, 0x4a, 0x00, 0x4b, 0x10, 0x67, 0x10, 0x62, 0x00, 0x7a, 0x28,
			0x98, 0x48, 0x5f, 0x58, 0x72, 0x0d, 0x7d, 0x00, 0x7c, 0x00, 0x75, 0x08,
			0xd8, 0xf8, 0x45, 0x1f, 0x82, 0x06, 0x59, 0x0b, 0x79, 0x0c, 0xe4, 0x1c,
			0x2b, 0x23, 0xcc, 0x45, 0x6e, 0x5a, 0x8a, 0x18, 0xee, 0x03, 0xdb, 0x05,
			0x41, 0x03, 0x62, 0x10, 0x3f, 0x0a, 0xbc, 0x1f, 0x73, 0x05, 0xca, 0x02,
			0xea, 0x05, 0xca, 0x1c, 0x13, 0x03, 0xd1, 0x05, 0x85, 0x02, 0x7d, 0x18,
			0x03, 0x02, 0xb8, 0x05, 0x97, 0x03, 0x64, 0x00, 0x58, 0x1f, 0xdb, 0x05,
			0x86, 0x02, 0x49, 0x04, 0xdb, 0x1c, 0x62, 0x02, 0x09, 0x05, 0x83, 0x03,
			0x9c, 0x18, 0x56, 0x03, 0xcb, 0x04, 0x21, 0x02, 0x69, 0x00, 0x3d, 0x01,
			0xc0, 0x00, 0xfa, 0x00, 0x99, 0x0d, 0x00, 0x00,
		},
	},
};

static const struct {
	int temp;
	int offset;
} pm8150b_alphaplus_temp_offsets[] = {
	{ -300, -50 }, { -230, -50 }, { -200, -30 }, { -170, -10 },
	{ -120, -10 }, { -60, -20 }, { -10, -20 }, { 40, -20 },
	{ 80, -10 }, { 130, -10 }, { 170, 0 }, { 220, 0 },
	{ 260, 10 }, { 310, 10 }, { 370, 0 }, { 420, 0 },
	{ 480, -10 }, { 520, 0 }, { 570, 0 }, { 620, 0 },
	{ 660, 10 }, { 700, 10 }, { 730, 50 }, { 750, 60 }, { 800, 120 },
};

struct pm8150b_board_data {
	const struct pm8150b_board_thermal_profile *thermal;
	const char *battery_model;
};

static const struct pm8150b_board_thermal_trip pm8150b_alphaplus_thermal_trips[] = {
	{ 10000, 9000, 2600000 },
	{ 38500, 37500, 1500000 },
	{ 39000, 38000, 700000 },
	{ 40000, 39000, 500000 },
	{ 43000, 42000, 300000 },
};

static const struct pm8150b_board_thermal_profile pm8150b_alphaplus_thermal = {
	.xo_coefficient = 410,
	.skin_coefficient = 446,
	.offset = 2640000,
	.denominator = 1000,
	.display_offset_mc = 4000,
	.trips = pm8150b_alphaplus_thermal_trips,
	.num_trips = ARRAY_SIZE(pm8150b_alphaplus_thermal_trips),
};

static const struct pm8150b_board_data pm8150b_alphaplus_board = {
	.thermal = &pm8150b_alphaplus_thermal,
	.battery_model = "BL-T41",
};

static int
pm8150b_board_temperature(const struct pm8150b_board_thermal_profile *profile,
			  int xo_mc, int skin_mc, bool wired, bool display_on)
{
	s64 temperature = (s64)xo_mc * profile->xo_coefficient +
			  (s64)skin_mc * profile->skin_coefficient + profile->offset;
	int temperature_mc = div_s64(temperature, profile->denominator);

	/* The stock VTS interface reports tenths of a degree. */
	temperature_mc = temperature_mc / 100 * 100;
	if (wired && display_on)
		temperature_mc += profile->display_offset_mc;

	return temperature_mc;
}

static int
pm8150b_board_fcc(const struct pm8150b_board_thermal_profile *profile,
		  unsigned int *level, int temperature_mc)
{
	while (*level < profile->num_trips &&
	       temperature_mc >= profile->trips[*level].temperature_mc)
		(*level)++;
	while (*level && temperature_mc < profile->trips[*level - 1].clear_mc)
		(*level)--;

	return *level ? profile->trips[*level - 1].fcc_ua : 0;
}

enum pm8150b_temp_zone {
	PM8150B_TEMP_COLD,
	PM8150B_TEMP_COOL,
	PM8150B_TEMP_NORMAL,
	PM8150B_TEMP_WARM,
	PM8150B_TEMP_HOT,
};

static enum pm8150b_temp_zone
pm8150b_next_temp_zone(enum pm8150b_temp_zone zone, int temp_decic)
{
	if (temp_decic < 0 || (zone == PM8150B_TEMP_COLD && temp_decic < 30))
		return PM8150B_TEMP_COLD;
	if (temp_decic >= 550 || (zone == PM8150B_TEMP_HOT && temp_decic >= 520))
		return PM8150B_TEMP_HOT;
	if (temp_decic < 100 || (zone == PM8150B_TEMP_COOL && temp_decic < 120))
		return PM8150B_TEMP_COOL;
	if (temp_decic >= 450 || (zone == PM8150B_TEMP_WARM && temp_decic >= 430))
		return PM8150B_TEMP_WARM;
	return PM8150B_TEMP_NORMAL;
}

static bool pm8150b_use_gadget_limit(bool typec_online, int typec_ua)
{
	/* Type-C medium/high Rp supersedes USB enumeration power limits. */
	return !typec_online || typec_ua < 1500000;
}

static int pm8150b_parallel_fcc(int total_ua, int settled_ua,
				int input_limit_ua, int voltage_uv,
				int float_uv, int percent)
{
	u64 budget;
	int share;

	if (voltage_uv <= 0 || settled_ua <= 0)
		return 0;
	budget = div64_u64((u64)min(settled_ua, input_limit_ua) * voltage_uv * 80,
			  (u64)float_uv * 100);
	share = min_t(u64, total_ua, budget) * percent / 100;
	return rounddown(share, 50000);
}

#define PM8150B_CHGR_STATUS_1		0x1006
#define PM8150B_CHGR_STATUS_2		0x1007
#define PM8150B_CHGR_STATUS_7		0x100d
#define PM8150B_CHGR_ENABLE_CMD		0x1042
#define PM8150B_CHGR_CFG2		0x1051
#define PM8150B_CHGR_FCC_CFG		0x1061
#define PM8150B_CHGR_TERM_RCHG_CFG	0x106b
#define PM8150B_CHGR_ADC_TERM_CFG	0x106c
#define PM8150B_CHGR_FV_CFG		0x1070
#define PM8150B_CHGR_RCHG_SOC_CFG	0x107d
#define PM8150B_CHGR_JEITA_CFG		0x1090
#define PM8150B_CHGR_HARD_JEITA_THR	0x1098
#define PM8150B_CHGR_FAST_SAFETY_TIMER	0x10a2
#define PM8150B_FAST_SAFETY_TIMER_MASK	GENMASK(1, 0)
#define PM8150B_FAST_SAFETY_768_MIN	0x02
#define PM8150B_AICL_ICL_STATUS		0x1108
#define PM8150B_DCDC_FSW_SEL		0x1150
#define PM8150B_DCDC_DC_ICL_CFG		0x118c
#define PM8150B_DCDC_ENG_SDCDC_CFG5	0x11c4
#define PM8150B_DCDC_BOOST_THRESH	GENMASK(7, 6)
#define PM8150B_DCDC_BOOST_THRESH_3P6V	PM8150B_DCDC_BOOST_THRESH
#define PM8150B_AICL_5V_THRESHOLD	0x1381
#define PM8150B_AICL_CONT_THRESHOLD	0x1384
#define PM8150B_POWER_PATH_STATUS	0x110b
#define PM8150B_DCDC_CMD_OTG		0x1140
#define PM8150B_OTG_EN			BIT(0)
#define PM8150B_BATIF_INT_RT_STS	0x1210
#define PM8150B_BATIF_ADC_CHANNEL_EN	0x1282
#define PM8150B_APSD_STATUS		0x1307
#define PM8150B_APSD_RESULT		0x1308
#define PM8150B_USB_INT_RT_STS		0x1310
#define PM8150B_USBIN_CMD_IL		0x1340
#define PM8150B_CMD_ICL_OVERRIDE	0x1342
#define PM8150B_USB_ADAPTER_ALLOW_OVERRIDE	0x1344
#define PM8150B_USB_CMD_PULLDOWN	0x1345
#define PM8150B_EN_PULLDOWN_USB_IN	BIT(0)
#define PM8150B_TYPE_C_CFG		0x1358
#define PM8150B_BC1P2_START_ON_CC	BIT(7)
#define PM8150B_USB_ADAPTER_ALLOW_CFG	0x1360
#define PM8150B_USB_OPTIONS_1_CFG	0x1362
#define PM8150B_USB_OPTIONS_2_CFG	0x1363
#define PM8150B_DCD_TIMEOUT_SEL		BIT(5)
#define PM8150B_FLOAT_OPTIONS_MASK	GENMASK(2, 0)
#define PM8150B_USB_LOAD_CFG		0x1365
#define PM8150B_USB_LOAD_TIMING_MASK	GENMASK(3, 0)
#define PM8150B_USB_ICL_OPTIONS		0x1366
#define PM8150B_USB_ICL_CFG		0x1370
#define PM8150B_USB_AICL_OPTIONS	0x1380
#define PM8150B_DC_INT_RT_STS		0x1410
#define PM8150B_DCIN_CMD_IL		0x1440
#define PM8150B_DCIN_LOAD_CFG		0x1465
#define PM8150B_MISC_DIE_TEMP_STATUS	0x1607
#define PM8150B_WDOG_PET		0x1643
#define PM8150B_AICL_CMD		0x1644
#define PM8150B_SMB_EN_CMD		0x1648
#define PM8150B_WDOG_CFG		0x1651
#define PM8150B_WDOG_TIMEOUT_CFG	0x1653
#define PM8150B_AICL_RERUN_TIME_CFG	0x1661
#define PM8150B_THERMREG_SRC_CFG	0x1670
#define PM8150B_SMB_CFG			0x1690
#define PM8150B_FG_MONOTONIC_SOC	0x4009
#define PM8150B_FG_BATT_SOC_INT_RT_STS	0x4010
#define PM8150B_FG_SOC_READY_BIT	BIT(1)
#define PM8150B_FG_RESTART		0x4048
#define PM8150B_FG_VBATT		0x41a0
#define PM8150B_FG_IBATT		0x41a2
#define PM8150B_FG_VBATT_COPY		0x41a6
#define PM8150B_FG_IBATT_COPY		0x41a8
#define PM8150B_FG_ESR_PULL_DOWN	0x4169
#define PM8150B_FG_ESR_FAST_CRG_CFG	0x416a
#define PM8150B_FG_CNV_CHAR_CFG	0x41b7
#define PM8150B_FG_PEEK_MUX4		0x41ee
#define PM8150B_FG_PEEK_RD		0x41ef
#define PM8150B_FG_RRADC_INT_RT_STS	0x4210
#define PM8150B_FG_BATTERY_MISSING	BIT(0)
#define PM8150B_FG_BATT_THERM_CFG	0x4281
#define PM8150B_FG_BATT_THERM_FREQ	0x4282
#define PM8150B_FG_MEM_INT_RT_STS	0x4310
#define PM8150B_FG_MEM_ARB_CFG		0x4340
#define PM8150B_FG_MEM_INTF_CFG	0x4350
#define PM8150B_FG_IMA_CTL		0x4351
#define PM8150B_FG_IMA_CFG		0x4352
#define PM8150B_FG_IMA_EXP_STS		0x4355
#define PM8150B_FG_IMA_HW_STS		0x4356
#define PM8150B_FG_IMA_ADDR_MSB		0x4362
#define PM8150B_FG_IMA_WR_DATA1		0x4364
#define PM8150B_FG_IMA_RD_DATA1		0x4368
#define PM8150B_FG_DMA_STS		0x4370
#define PM8150B_FG_DMA_CTL		0x4371
/* Gen4 SRAM DMA windows use two-byte words with independent SPMI bases. */
#define PM8150B_FG_THERM_CENTER		0x4427
#define PM8150B_FG_THERM_COEFFS		0x4428
#define PM8150B_FG_ESR_THRESHOLDS	0x4435
#define PM8150B_FG_ESR_PULSE_THR	0x4439
#define PM8150B_FG_ESR_DELTA_THR	0x443c
#define PM8150B_FG_ESR_TIMERS		0x4442
#define PM8150B_FG_CUTOFF_PARAMS	0x4446
#define PM8150B_FG_CUTOFF_KI		0x444a
#define PM8150B_FG_SYS_TERM_CURRENT	0x444c
#define PM8150B_FG_VBATT_FULL		0x444e
#define PM8150B_FG_KI_COEFF_CHG		0x4458
#define PM8150B_FG_BSOC_DELTA_THR	0x445d
#define PM8150B_FG_MSOC_DELTA_THR	0x4461
#define PM8150B_FG_VBATT_LOW		0x4467
#define PM8150B_FG_SYS_CFG		0x4498
#define PM8150B_FG_PROFILE_FIRST	0x4522
#define PM8150B_FG_PROFILE_SECOND	0x4620
#define PM8150B_FG_RSLOW_COEFFS		0x453c
#define PM8150B_FG_RSLOW_CFG		0x46ae
#define PM8150B_FG_RSLOW_SCALE_DISCHG	0x472c
#define PM8150B_FG_RSLOW_SCALE_CHG	0x4734
#define PM8150B_FG_ESR_MEASURED		0x485e
#define PM8150B_FG_ESR_DELTA_DISCHG	0x4870
#define PM8150B_FG_FIRST_LOG_CURRENT	0x49a2
#define PM8150B_FG_NOM_CAP		0x46ea
#define PM8150B_FG_ACT_CAP_V1		0x4734
#define PM8150B_FG_ACT_CAP_V2		0x4738
#define PM8150B_FG_CYCLE_COUNT		0x4740
#define PM8150B_FG_PROFILE_INTEGRITY	0x4750
#define PM8150B_FG_BATT_TEMP		0x4858
#define PM8150B_FG_BATT_SOC_V1		0x4976
#define PM8150B_FG_BATT_SOC_V2		0x4982
#define PM8150B_FG_FULL_SOC_V1		0x4982
#define PM8150B_FG_FULL_SOC_V2		0x498e
#define PM8150B_FG_MONOTONIC_SOC_V1	0x4992
#define PM8150B_FG_MONOTONIC_SOC_V2	0x499e
#define PM8150B_FG_CC_SOC_SW_V1		0x4988
#define PM8150B_FG_CC_SOC_V1		0x498c
#define PM8150B_FG_CC_SOC_SW_V2		0x4994
#define PM8150B_FG_CC_SOC_V2		0x4998

#define PM8150B_QNOVO_PE_CTRL		0xb045
#define PM8150B_QNOVO_PTRAIN_EN		BIT(7)

#define PM8150B_FG_PROFILE_PREFIX_LEN	24
#define PM8150B_FG_PROFILE_FIRST_LEN	210
#define PM8150B_FG_PROFILE_RESTARTED	BIT(3)
#define PM8150B_FG_VI_SIDELOAD		BIT(0)
#define PM8150B_FG_RESTART_GO		BIT(0)
#define PM8150B_FG_ESR_DISCHG		GENMASK(7, 6)
#define PM8150B_FG_ESR_SAMPLES		5
#define PM8150B_FG_ESR_STOP_MAX_RETRIES	5
#define PM8150B_FG_ESR_FAST_SECS	10
#define PM8150B_FG_ESR_SLOW_SECS	96
#define PM8150B_FG_CUTOFF_MV		3100
#define PM8150B_FG_VBATT_RECOVER_MV	3200
#define PM8150B_FG_VBATT_FULL_MV	4430
#define PM8150B_FG_EMPTY_MV		2812
#define PM8150B_FG_CUTOFF_MA		200
#define PM8150B_FG_SYS_TERM_MA		(-125)
#define PM8150B_FG_CUTOFF_KI_NORMAL	5900
#define PM8150B_FG_KI_COEFF_CHG_VAL	200
#define PM8150B_FG_CUTOFF_KI_COLD	9200
#define PM8150B_FG_RESTART_SETTLE_MS	10000
#define PM8150B_FG_PROFILE_LOADED	BIT(0)
#define PM8150B_FG_CYCLE_BUCKETS		8
#define PM8150B_FG_MAX_CYCLES		3000
#define PM8150B_FG_SDAM_VALID		0xa5
#define PM8150B_FG_SDAM_CALIBRATED	0x4c
#define PM8150B_FG_CC_SOC_MAX		GENMASK(29, 0)
#define PM8150B_FG_LEARN_MAX_SOC		15
#define PM8150B_FG_LEARN_MIN_TEMP	150
#define PM8150B_FG_LEARN_MAX_TEMP	445

#define PM8150B_CHGR_STATUS_MASK	GENMASK(2, 0)
#define PM8150B_CHGR_BAT_OV		BIT(1)
#define PM8150B_CHARGING_ENABLE		BIT(0)
#define PM8150B_RECHG_MASK		GENMASK(2, 1)
#define PM8150B_SOC_BASED_RECHG		GENMASK(2, 1)
#define PM8150B_RCHG_SAMPLE_MASK	GENMASK(3, 2)
#define PM8150B_RERUN_AICL		BIT(0)
#define PM8150B_USBIN_SUSPEND		BIT(0)
#define PM8150B_DCIN_SUSPEND		BIT(0)
#define PM8150B_DCIN_EN_OVERRIDE	BIT(1)
#define PM8150B_DC_PLUGIN		BIT(4)
#define PM8150B_DC_VASHDN		BIT(1)
#define PM8150B_DC_REVERSE_VOLTAGE	0xe6
#define PM8150B_DC_INPUT_MISS_POLL	BIT(5)
#define PM8150B_BAT_TEMP_TOO_HOT	BIT(3)
#define PM8150B_BAT_TEMP_TOO_COLD	BIT(2)
#define PM8150B_USE_USBIN		BIT(4)
#define PM8150B_USE_DCIN		BIT(3)
#define PM8150B_USBIN_SUSPEND_STS	BIT(6)
#define PM8150B_VALID_INPUT		BIT(0)
#define PM8150B_BAT_TERMINAL_MISSING	BIT(5)
#define PM8150B_BAT_THERM_MISSING	BIT(4)
#define PM8150B_APSD_DONE		BIT(0)
#define PM8150B_APSD_SDP		BIT(0)
#define PM8150B_APSD_DCP		BIT(3)
#define PM8150B_APSD_CDP		BIT(2)
#define PM8150B_APSD_OCP		BIT(1)
#define PM8150B_USB_PLUGIN		BIT(4)
#define PM8150B_ICL_OVERRIDE		BIT(0)
#define PM8150B_FORCE_5V		BIT(0)
#define PM8150B_FORCE_9V		BIT(1)
#define PM8150B_ALLOW_5V_OR_9V		0x03
#define PM8150B_HVDCP_AUTH_ENABLE	BIT(6)
#define PM8150B_HVDCP_AUTONOMOUS_ENABLE	BIT(5)
#define PM8150B_HVDCP_ENABLE		BIT(2)
#define PM8150B_HVDCP_MASK		(PM8150B_HVDCP_AUTH_ENABLE | \
					 PM8150B_HVDCP_AUTONOMOUS_ENABLE | \
					 PM8150B_HVDCP_ENABLE)
#define PM8150B_ICL_OVERRIDE_AFTER_APSD	BIT(4)
#define PM8150B_USB3P0_SEL		BIT(2)
#define PM8150B_USB51_MODE		BIT(1)
#define PM8150B_USBIN_MODE_CHG		BIT(0)
#define PM8150B_SUSPEND_ON_COLLAPSE	BIT(7)
#define PM8150B_AICL_PERIODIC_RERUN	BIT(4)
#define PM8150B_AICL_ADC_ENABLE		BIT(3)
#define PM8150B_AICL_ENABLE		BIT(2)
#define PM8150B_HARD_JEITA_ENABLE	BIT(4)
#define PM8150B_SOFT_JEITA_MASK		GENMASK(3, 0)
#define PM8150B_CHGR_ADC_TERM_SAMPLE_COUNT	BIT(0)
#define PM8150B_THERMREG_SW_ICL_ADJUST	BIT(7)
#define PM8150B_THERMREG_MITIGATION_MASK	(PM8150B_THERMREG_SW_ICL_ADJUST | \
					 GENMASK(5, 0))
#define PM8150B_THERMREG_CONNECTOR_ADC_SRC_EN	BIT(4)
#define PM8150B_THERMREG_SKIN_ADC_SRC_EN	BIT(2)
#define PM8150B_THERMREG_DIE_ADC_SRC_EN	BIT(1)
#define PM8150B_THERMREG_DIE_CMP_SRC_EN	BIT(0)
#define PM8150B_CONN_THM_CHANNEL_EN	BIT(4)
#define PM8150B_MISC_THM_CHANNEL_EN	BIT(1)
#define PM8150B_DIE_TEMP_CHANNEL_EN	BIT(2)
#define PM8150B_DIE_TEMP_RST_BIT	BIT(2)
#define PM8150B_DIE_TEMP_ICL_LIMIT_UA	500000
#define PM8150B_WDOG_TRIGGER_AFP	BIT(7)
#define PM8150B_WDOG_BARK_IRQ_ENABLE	BIT(6)
#define PM8150B_WDOG_ENABLE_ON_PLUGIN	BIT(1)
#define PM8150B_WDOG_PET_BIT		BIT(0)
#define PM8150B_WDOG_BITE_DISABLE_CHARGING	BIT(7)
#define PM8150B_WDOG_SNARL_TIMEOUT_MASK	GENMASK(6, 4)
#define PM8150B_WDOG_BARK_TIMEOUT_MASK	GENMASK(3, 2)
#define PM8150B_WDOG_BITE_TIMEOUT_MASK	GENMASK(1, 0)
#define PM8150B_WDOG_BITE_TIMEOUT_8S	0x03
#define PM8150B_WDOG_DEFAULT_BARK_SECS	64
#define PM8150B_WDOG_DEFAULT_SNARL_CFG	0x07
#define PM8150B_WDOG_MIN_BARK_SECS	16
#define PM8150B_SMB_EN_OVERRIDE_VALUE	BIT(4)
#define PM8150B_SMB_EN_OVERRIDE		BIT(3)
#define PM8150B_EN_STAT_CMD		BIT(2)
#define PM8150B_SMB_EN_SEL		BIT(4)
#define PM8150B_AICL_RERUN_12S		0x01
#define PM8150B_FSW_5V			0x0f
#define PM8150B_FSW_6V_8V		0x0b
#define PM8150B_FSW_9V			0x08
#define PM8150B_FSW_REMOVAL		PM8150B_FSW_9V
#define PM8150B_CXSD_BLOCK_LATENCY_US	100
#define PM8150B_FG_ALG_ACTIVE_PEEK_CFG	0xac
#define PM8150B_FG_ALG_ACTIVE		BIT(3)
#define PM8150B_FG_MEM_GRANT		BIT(3)
#define PM8150B_FG_IMA_XCP		BIT(1)
#define PM8150B_FG_MEM_ARB_REQUEST	BIT(0)
#define PM8150B_FG_LOW_LATENCY		BIT(1)
#define PM8150B_FG_CLEAR_LOG		BIT(2)
#define PM8150B_FG_ESR_FCC_MASK		(GENMASK(7, 4) | BIT(0))
#define PM8150B_FG_ESR_FCC_PARALLEL	BIT(0)
#define PM8150B_FG_ESR_FCC_SINGLE	BIT(5)
#define PM8150B_FG_SMB_MEASURE_EN	BIT(2)
#define PM8150B_FG_MEM_ACCESS_REQUEST	BIT(7)
#define PM8150B_FG_IACS_SELECT		BIT(5)
#define PM8150B_FG_IMA_CTL_MASK		GENMASK(7, 6)
#define PM8150B_FG_IACS_CLEAR		BIT(2)
#define PM8150B_FG_IMA_STATIC_CLK_EN	BIT(4)
#define PM8150B_FG_IMA_ERROR_MASK	(BIT(7) | GENMASK(5, 3) | GENMASK(1, 0))
#define PM8150B_FG_IACS_CLEAR_TRIES	250
#define PM8150B_FG_IACS_CLEAR_ADDR_MSB	0x04
#define PM8150B_FG_THERM_FREQ_DEFAULT	8
#define PM8150B_FG_DMA_ERROR_MASK	GENMASK(2, 1)
#define PM8150B_FG_ADDR_KIND		BIT(1)
#define PM8150B_FG_DMA_CLEAR_LOG		BIT(0)

#define PM8150B_FCC_STEP_UA		50000
#define PM8150B_FV_MIN_UV		3600000
#define PM8150B_FV_STEP_UV		10000
#define PM8150B_PARALLEL_FV_DELTA_UV	50000
#define PM8150B_USB_ICL_STEP_UA		50000
#define PM8150B_DC_ICL_STEP_UA		50000
#define PM8150B_DC_ICL_MIN_UA		100000
#define PM8150B_DC_ICL_RETRY_MS		5000
#define PM8150B_DC_UV_STORM_MS		500
#define PM8150B_DC_UV_STORM_COUNT	8
#define PM8150B_DC_VASHDN_DELAY_MS	3000
#define PM8150B_WIRELESS_HOT_DECIC	450
#define PM8150B_WIRELESS_EPT_RETRY_MS	3000
#define PM8150B_WIRELESS_CS100_SOC	247
#define PM8150B_WIRELESS_FULL_ICL_UA	500000
#define PM8150B_USB_ICL_UNKNOWN_UA	100000
#define PM8150B_USB_ICL_USB3_MIN_UA	150000
#define PM8150B_USB_ICL_SDP_INITIAL_UA	100000
#define PM8150B_USB_ICL_SDP_UA		500000
#define PM8150B_USB_ICL_USB3_MAX_UA	900000
#define PM8150B_USB_ICL_CDP_UA		1500000
#define PM8150B_USB_ICL_DCP_UA		1500000
#define PM8150B_USB_ICL_FAST_5V_UA	3000000
#define PM8150B_USB_ICL_FAST_9V_UA	1650000
#define PM8150B_USB_VOLTAGE_5V_UV	5000000
#define PM8150B_USB_VOLTAGE_9V_UV	9000000
#define PM8150B_POLICY_NORMAL_MS		5000
#define PM8150B_PARALLEL_ENABLE_DELAY_MS	30000
#define PM8150B_PARALLEL_AICL_SETTLE_MS	3000
#define PM8150B_POLICY_FCC_STEP_UA	100000
#define PM8150B_TAPER_STEP_MS		500
#define PM8150B_TAPER_STEP_UA		200000
#define PM8150B_TERM_ENTRY_SECS		300
#define PM8150B_TERM_EXIT_SECS		60
#define PM8150B_BATVOLT_LIMIT_UV		4250000
#define PM8150B_BATVOLT_CLEAR_UV		4200000
#define PM8150B_BATVOLT_IBAT_PERCENT	60
#define PM8150B_BATVOLT_CV_IBAT_PERCENT	30
#define PM8150B_AICL_5V_MIN_MV		4000
#define PM8150B_AICL_5V_MAX_MV		4700
#define PM8150B_AICL_CONT_MIN_MV		4000
#define PM8150B_AICL_CONT_MAX_MV		11800
#define PM8150B_AICL_STORM_STEP_MV	200
#define PM8150B_AICL_STORM_MAX_MV	4800
#define PM8150B_UV_STORM_PERIOD_MS	3000
#define PM8150B_UV_STORM_COUNT		5
#define PM8150B_ICL_CHANGE_DELAY_MS	1000
#define PM8150B_PARALLEL_MIN_FCC_UA	500000
#define PM8150B_PARALLEL_MIN_TOTAL_ICL_UA	1400000

enum pm8150b_charge_phase {
	PM8150B_INHIBIT_CHARGE,
	PM8150B_TRICKLE_CHARGE,
	PM8150B_PRE_CHARGE,
	PM8150B_FULLON_CHARGE,
	PM8150B_TAPER_CHARGE,
	PM8150B_TERMINATE_CHARGE,
	PM8150B_PAUSE_CHARGE,
	PM8150B_DISABLE_CHARGE,
};

struct pm8150b_policy_snapshot {
	int usb_type;
	int source_current_max_ua;
	int battery_temp_decic;
	int battery_raw_temp_decic;
	int battery_voltage_uv;
	int battery_capacity;
	u8 battery_soc_raw;
	int board_temperature_mc;
	bool aicl_max_reached;
	int phase;
	bool present;
	bool usb_present;
	bool wireless;
	bool online;
	bool dc_vashdn;
	bool battery_temp_limited;
	bool battery_missing;
	bool battery_overvoltage;
	bool die_temp_rst;
};

struct pm8150b_policy_target {
	int input_current_ua;
	int fcc_ua;
	int fv_uv;
	bool disable_charging;
	bool suspend_input;
};

struct pm8150b_fg_health {
	__le16 cycles[PM8150B_FG_CYCLE_BUCKETS];
	__le16 capacity;
	u8 cookie;
	/* The factory cookie is also set when the profile seeds a nominal value. */
	u8 calibrated;
};

struct pm8150b_charger {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *usb_in_i;
	struct iio_channel *mid_chg;
	struct iio_channel *xo_therm;
	struct iio_channel *skin_therm;
	struct backlight_device *backlight;
	const struct pm8150b_board_thermal_profile *board_thermal;
	bool alphaplus;
	const char *battery_model;
	unsigned int board_thermal_level;
	struct power_supply *battery;
	struct power_supply *parallel;
	struct power_supply *usb;
	struct power_supply *wireless;
	struct idtp9222 *receiver;
	struct idtp9222_profile qi_profile;
	struct fwnode_handle *typec_fwnode;
	struct notifier_block psy_nb;
	struct delayed_work policy_work;
	struct alarm termination_alarm;
	struct wakeup_source *termination_ws;
	ktime_t termination_deadline;
	bool termination_blocked;
	bool termination_pending;
	struct alarm fg_esr_alarm;
	struct work_struct fg_esr_work;
	struct wakeup_source *fg_esr_ws;
	struct completion fg_soc_ready;
	int fg_soc_ready_irq;
	int fg_esr_irq;
	ktime_t fg_last_restart;
	ktime_t fg_esr_deadline;
	bool fg_esr_fast;
	bool fg_esr_retried;
	unsigned int fg_esr_samples;
	unsigned int fg_esr_stop_retries;
	const struct pm8150b_fg_profile *fg_profile;
	bool fg_profile_reloaded;
	int fg_bsoc_irq;
	bool fg_bsoc_enabled;
	bool fg_vbatt_low;
	bool fg_charge_full;
	int fg_last_msoc;
	int fg_maint_soc;
	int fg_delta_soc;
	int fg_soc_override;
	u8 fg_cutoff_ki;
	bool fg_rslow_low;
	bool fg_skip_boot_temp;
	/* Serialize Gen4 register updates and SRAM DMA arbitration. */
	struct mutex fg_lock;
	struct pm_qos_request fg_qos;
	struct completion fg_mem_attn;
	int fg_mem_attn_irq;
	/* Serialize ADC channel selection and reads. */
	struct mutex adc_lock;
	/* Serialize charging policy and all input limit updates. */
	struct mutex usb_lock;
	bool typec_online;
	bool pd_active;
	bool shutting_down;
	bool input_present;
	bool wireless_present;
	bool wireless_reported_full;
	unsigned long wireless_ept_after;
	unsigned long dc_recover_after;
	int aicl_5v_threshold_mv;
	int aicl_cont_threshold_mv;
	int default_aicl_5v_threshold_mv;
	int default_aicl_cont_threshold_mv;
	unsigned int usbin_uv_count;
	ktime_t usbin_uv_last;
	unsigned int dcin_uv_count;
	ktime_t dcin_uv_last;
	bool aicl_max_reached;
	int typec_current_max_ua;
	/* Gadget reset/configuration limits apply only while the source is SDP. */
	int gadget_current_limit_ua;
	bool gadget_current_limit_valid;
	int applied_icl_ua;
	int dc_icl_ua;
	int applied_fcc_ua;
	int applied_fv_uv;
	int policy_fcc_ua;
	int parallel_fcc_ua;
	int parallel_fv_uv;
	int bvp_fcc_ua;
	int parallel_percent;
	unsigned long parallel_enable_after;
	unsigned long dc_icl_next_step;
	unsigned long bvp_next_step;
	unsigned long taper_next_step;
	int profile_fcc_ua;
	int profile_fv_uv;
	int taper_entry_fv_uv;
	int taper_fcc_ua;
	int usb_voltage_max_uv;
	int auto_recharge_soc;
	unsigned int wd_bark_time_secs;
	unsigned int wd_snarl_time_cfg;
	bool hw_die_temp_mitigation;
	bool hw_connector_mitigation;
	bool hw_skin_temp_mitigation;
	int charge_phase;
	bool fg_smb_measure_enabled;
	bool fg_gen4_v1;
	bool fg_rslow_scale_wa;
	enum pm8150b_temp_zone temp_zone;
	bool taper_active;
	bool taper_step_pending;
	bool charging_enabled;
	bool charging_state_valid;
	bool parallel_enabled;
	bool parallel_uncertain;
	bool suspended;
	bool policy_pending;
	int technology;
	int charge_full_design_uah;
	int energy_full_design_uwh;
	struct nvmem_cell *fg_health_cell;
	struct pm8150b_fg_health fg_health;
	u32 fg_initial_cc_soc;
	int fg_nominal_uah;
	int fg_learn_base_uah;
	int charge_full_uah;
	int cycle_count;
	int voltage_max_design_uv;
	int constant_charge_current_max_ua;
	int constant_charge_voltage_max_uv;
	int charge_start_threshold;
	int charge_end_threshold;
	int charge_behaviour;
	bool charge_limit_inhibited;
};

static int pm8150b_fg_release(struct pm8150b_charger *chip)
{
	int ret, ret2;

	ret = regmap_update_bits(chip->regmap, PM8150B_FG_MEM_INTF_CFG,
				 PM8150B_FG_MEM_ACCESS_REQUEST |
				 PM8150B_FG_IACS_SELECT, 0);
	ret2 = regmap_update_bits(chip->regmap, PM8150B_FG_MEM_ARB_CFG,
				  PM8150B_FG_MEM_ARB_REQUEST, 0);

	return ret ?: ret2;
}

static void pm8150b_remove_fg_qos(void *data)
{
	cpu_latency_qos_remove_request(data);
}

static int pm8150b_fg_begin_sram_access(struct pm8150b_charger *chip)
{
	unsigned int val;
	int ret;

	/* The caller must finish the transaction even after a partial request. */
	mutex_lock(&chip->fg_lock);
	pm_stay_awake(chip->dev);
	/* Prevent cluster CXSD while holding PM8150B FG MEM_ARB / polling grant. */
	cpu_latency_qos_update_request(&chip->fg_qos, PM8150B_CXSD_BLOCK_LATENCY_US);

	/*
	 * PM8150B v1.0 cannot grant SRAM access while the fuel gauge algorithm
	 * runs; the ESR pulse holds it for up to ~320 ms.
	 */
	if (chip->fg_gen4_v1) {
		ret = regmap_read_poll_timeout(chip->regmap,
					       PM8150B_FG_PEEK_RD, val,
					       !(val & PM8150B_FG_ALG_ACTIVE),
					       10000, 350000);
		if (ret)
			return ret;
		usleep_range(1000, 1100);
	}

	ret = regmap_update_bits(chip->regmap, PM8150B_FG_MEM_ARB_CFG,
				 PM8150B_FG_MEM_ARB_REQUEST,
				 PM8150B_FG_MEM_ARB_REQUEST);
	if (ret)
		return ret;

	ret = regmap_update_bits(chip->regmap, PM8150B_FG_MEM_INTF_CFG,
				 PM8150B_FG_MEM_ACCESS_REQUEST |
				 PM8150B_FG_IACS_SELECT,
				 PM8150B_FG_MEM_ACCESS_REQUEST);
	if (ret)
		return ret;

	usleep_range(40, 50);
	ret = regmap_read_poll_timeout(chip->regmap, PM8150B_FG_MEM_INT_RT_STS,
				       val, val & PM8150B_FG_MEM_GRANT,
				       10000, 500000);
	if (!ret && chip->fg_gen4_v1)
		usleep_range(1000, 1100);

	return ret;
}

static int pm8150b_fg_clear_dma_errors(struct pm8150b_charger *chip)
{
	unsigned int status;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_FG_DMA_STS, &status);
	if (ret)
		return ret;

	if (status & PM8150B_FG_DMA_ERROR_MASK) {
		ret = regmap_write_bits(chip->regmap, PM8150B_FG_DMA_CTL,
					PM8150B_FG_DMA_CLEAR_LOG,
					PM8150B_FG_DMA_CLEAR_LOG);
		if (ret)
			return ret;
		/* FG MEM_IF runs at 200 kHz; hold CLEAR_LOG long enough to latch. */
		usleep_range(15, 25);
	}

	return regmap_clear_bits(chip->regmap, PM8150B_FG_DMA_CTL,
				 PM8150B_FG_DMA_CLEAR_LOG);
}

static int pm8150b_fg_end_sram_access(struct pm8150b_charger *chip, int ret)
{
	int release_ret;

	if (ret)
		pm8150b_fg_clear_dma_errors(chip);
	release_ret = pm8150b_fg_release(chip);

	cpu_latency_qos_update_request(&chip->fg_qos, PM_QOS_DEFAULT_VALUE);
	pm_relax(chip->dev);
	mutex_unlock(&chip->fg_lock);

	return ret ?: release_ret;
}

static int pm8150b_fg_clear_ima_errors(struct pm8150b_charger *chip)
{
	unsigned int val;
	u8 status[2];
	int i, ret, clear_ret, release_ret;

	ret = regmap_bulk_read(chip->regmap, PM8150B_FG_IMA_EXP_STS,
			       status, sizeof(status));
	if (ret)
		return ret;

	if (!(status[0] & PM8150B_FG_IMA_ERROR_MASK) &&
	    (status[1] & 0xf) == status[1] >> 4)
		return 0;

	dev_warn_ratelimited(chip->dev, "Recovering FG IMA exception: exp=%#x hw=%#x\n",
			     status[0], status[1]);

	ret = regmap_set_bits(chip->regmap, PM8150B_FG_IMA_CFG,
			      PM8150B_FG_IACS_CLEAR | PM8150B_FG_IMA_STATIC_CLK_EN);
	if (ret)
		goto cleanup;

	ret = regmap_clear_bits(chip->regmap, PM8150B_FG_IMA_CTL,
				PM8150B_FG_IMA_CTL_MASK);
	if (ret)
		goto cleanup;

	ret = regmap_set_bits(chip->regmap, PM8150B_FG_MEM_INTF_CFG,
			      PM8150B_FG_MEM_ACCESS_REQUEST | PM8150B_FG_IACS_SELECT);
	if (ret)
		goto cleanup;

	usleep_range(35, 40);
	/* Gen4 IACS recovery uses the second data byte and a dummy read. */
	for (i = 0; i < PM8150B_FG_IACS_CLEAR_TRIES; i++) {
		ret = regmap_write(chip->regmap, PM8150B_FG_IMA_ADDR_MSB,
				   PM8150B_FG_IACS_CLEAR_ADDR_MSB);
		if (ret)
			goto cleanup;

		ret = regmap_write(chip->regmap, PM8150B_FG_IMA_WR_DATA1, 0);
		if (ret)
			goto cleanup;

		ret = regmap_read(chip->regmap, PM8150B_FG_IMA_RD_DATA1, &val);
		if (ret)
			goto cleanup;

		usleep_range(35, 40);
		ret = regmap_read(chip->regmap, PM8150B_FG_IMA_HW_STS, &val);
		if (ret)
			goto cleanup;
		if (val)
			continue;

		ret = regmap_read(chip->regmap, PM8150B_FG_IMA_EXP_STS, &val);
		if (ret || !val)
			goto cleanup;
	}
	ret = -ETIMEDOUT;

cleanup:
	clear_ret = regmap_clear_bits(chip->regmap, PM8150B_FG_IMA_CFG,
				      PM8150B_FG_IACS_CLEAR);
	udelay(5);
	release_ret = pm8150b_fg_release(chip);
	usleep_range(35, 40);

	return ret ?: clear_ret ?: release_ret;
}

static int pm8150b_fg_init(struct pm8150b_charger *chip)
{
	const struct qcom_spmi_pmic *pmic;
	unsigned int cnv_cfg;
	u32 therm_freq = PM8150B_FG_THERM_FREQ_DEFAULT;
	int ret;

	pmic = qcom_pmic_get(chip->dev);
	if (IS_ERR(pmic))
		return PTR_ERR(pmic);
	chip->fg_gen4_v1 = pmic->major == 1;
	chip->fg_rslow_scale_wa = pmic->major == 2;

	if (device_property_present(chip->dev, "qcom,fg-batt-therm-freq")) {
		ret = device_property_read_u32(chip->dev, "qcom,fg-batt-therm-freq",
					       &therm_freq);
		if (ret || !therm_freq || therm_freq > U8_MAX)
			return dev_err_probe(chip->dev, ret ?: -EINVAL,
					     "Invalid qcom,fg-batt-therm-freq\n");
	}

	ret = pm8150b_fg_clear_dma_errors(chip);
	if (ret)
		return ret;

	ret = regmap_update_bits(chip->regmap, PM8150B_FG_DMA_CTL,
				 PM8150B_FG_ADDR_KIND, PM8150B_FG_ADDR_KIND);
	if (ret)
		return ret;

	ret = pm8150b_fg_release(chip);
	if (ret)
		return ret;

	ret = regmap_update_bits(chip->regmap, PM8150B_FG_MEM_ARB_CFG,
				 PM8150B_FG_LOW_LATENCY |
				 PM8150B_FG_CLEAR_LOG,
				 PM8150B_FG_LOW_LATENCY);
	if (ret)
		return ret;

	/* This supports the v1.0 DMA wait and prevents ADC lockup on v2.0+. */
	ret = regmap_write(chip->regmap, PM8150B_FG_PEEK_MUX4,
			   PM8150B_FG_ALG_ACTIVE_PEEK_CFG);
	if (ret)
		return ret;

	ret = regmap_read(chip->regmap, PM8150B_FG_CNV_CHAR_CFG, &cnv_cfg);
	if (ret)
		return ret;
	chip->fg_smb_measure_enabled = !!(cnv_cfg & PM8150B_FG_SMB_MEASURE_EN);

	return regmap_write(chip->regmap, PM8150B_FG_BATT_THERM_FREQ, therm_freq);
}

static int pm8150b_fg_access_sram(struct pm8150b_charger *chip, unsigned int reg,
				 void *read_buf, const void *write_buf, size_t len)
{
	int ret;

	ret = pm8150b_fg_begin_sram_access(chip);
	if (!ret) {
		if (write_buf)
			ret = regmap_bulk_write(chip->regmap, reg, write_buf, len);
		else
			ret = regmap_bulk_read(chip->regmap, reg, read_buf, len);
	}
	return pm8150b_fg_end_sram_access(chip, ret);
}

static int pm8150b_fg_read_sram(struct pm8150b_charger *chip, unsigned int reg,
			       void *buf, size_t len)
{
	return pm8150b_fg_access_sram(chip, reg, buf, NULL, len);
}

static int pm8150b_fg_write_sram(struct pm8150b_charger *chip, unsigned int reg,
				const void *buf, size_t len)
{
	return pm8150b_fg_access_sram(chip, reg, NULL, buf, len);
}

static int pm8150b_fg_update_sram(struct pm8150b_charger *chip, unsigned int reg,
				 unsigned int mask, unsigned int value)
{
	int ret;

	ret = pm8150b_fg_begin_sram_access(chip);
	if (!ret)
		ret = regmap_update_bits(chip->regmap, reg, mask, value);

	return pm8150b_fg_end_sram_access(chip, ret);
}

static int pm8150b_fg_select_profile(struct pm8150b_charger *chip)
{
	struct iio_channel *channel;
	unsigned int i;
	int id_uv, id, ret;

	channel = devm_iio_channel_get(chip->dev, "bat_id");
	if (IS_ERR(channel))
		return PTR_ERR(channel);
	ret = iio_read_channel_processed(channel, &id_uv);
	if (ret)
		return ret;

	/* BAT_ID uses a 100 kOhm pull-up to the 1.825 V reference. */
	if (id_uv <= 0 || id_uv >= 1825000) {
		chip->fg_profile = &pm8150b_alphaplus_profiles[0];
		dev_warn(chip->dev,
			 "Battery ID voltage %d uV out of range; using default profile\n",
			 id_uv);
		return 0;
	}

	id = div_s64(100LL * id_uv, 1825000 - id_uv);
	for (i = 0; i < ARRAY_SIZE(pm8150b_alphaplus_profiles); i++) {
		const struct pm8150b_fg_profile *profile = &pm8150b_alphaplus_profiles[i];

		if (abs(id - profile->id_kohms) <= profile->id_kohms * 15 / 100) {
			chip->fg_profile = profile;
			return 0;
		}
	}

	/* LG uses the Tocad profile for an unmatched battery ID. */
	chip->fg_profile = &pm8150b_alphaplus_profiles[0];
	dev_info(chip->dev, "Using default fuel gauge profile for battery ID %d kOhm\n", id);
	return 0;
}

static bool pm8150b_fg_profile_valid(u8 integrity)
{
	switch (integrity) {
	case 0x03: /* Bootloader load */
	case 0x07: /* Bootloader load and restart */
	case 0x09: /* OS load and restart */
	case 0x0d: /* Bootloader and OS restart */
	case 0x13: /* First bootloader load */
	case 0x17: /* First bootloader load and restart */
	case 0x1d: /* First load, bootloader and OS restart */
		return true;
	default:
		return false;
	}
}

static int pm8150b_fg_write_profile(struct pm8150b_charger *chip)
{
	const u8 *data = chip->fg_profile->data;
	int ret;

	/* Both DMA windows must be updated under a single grant. */
	ret = pm8150b_fg_begin_sram_access(chip);
	if (!ret)
		ret = regmap_write(chip->regmap, PM8150B_FG_PROFILE_INTEGRITY, 0);
	if (!ret)
		ret = regmap_bulk_write(chip->regmap, PM8150B_FG_PROFILE_FIRST, data,
					PM8150B_FG_PROFILE_FIRST_LEN);
	if (!ret)
		ret = regmap_bulk_write(chip->regmap, PM8150B_FG_PROFILE_SECOND,
					data + PM8150B_FG_PROFILE_FIRST_LEN,
					PM8150B_FG_PROFILE_LEN - PM8150B_FG_PROFILE_FIRST_LEN);
	return pm8150b_fg_end_sram_access(chip, ret);
}

static int pm8150b_fg_restart(struct pm8150b_charger *chip)
{
	int ret, clear_ret;

	reinit_completion(&chip->fg_soc_ready);
	enable_irq(chip->fg_soc_ready_irq);
	ret = regmap_set_bits(chip->regmap, PM8150B_FG_RESTART, PM8150B_FG_RESTART_GO);
	if (!ret && !wait_for_completion_timeout(&chip->fg_soc_ready, HZ))
		ret = -ETIMEDOUT;
	disable_irq(chip->fg_soc_ready_irq);
	clear_ret = regmap_clear_bits(chip->regmap, PM8150B_FG_RESTART,
				      PM8150B_FG_RESTART_GO);
	if (!ret && !clear_ret)
		chip->fg_last_restart = ktime_get();

	return ret ?: clear_ret;
}

static int pm8150b_fg_cycle_count(const __le16 *buckets, bool saved)
{
	unsigned int total = 0;
	int i;

	for (i = 0; i < PM8150B_FG_CYCLE_BUCKETS; i++)
		total += le16_to_cpu(buckets[i]);

	/* An empty SRAM table may have been reset when the PMIC lost power. */
	if ((!saved && !total) ||
	    total > PM8150B_FG_MAX_CYCLES * PM8150B_FG_CYCLE_BUCKETS)
		return -ENODATA;

	return total / PM8150B_FG_CYCLE_BUCKETS;
}

static int pm8150b_fg_load_profile(struct pm8150b_charger *chip)
{
	u8 prefix[PM8150B_FG_PROFILE_PREFIX_LEN], integrity;
	__le16 cycle_count[PM8150B_FG_CYCLE_BUCKETS], nominal;
	const __le16 first_current = 0;
	unsigned int capacity_reg;
	int ret, clear_ret;

	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_PROFILE_INTEGRITY,
				  &integrity, sizeof(integrity));
	if (ret)
		return ret;
	if (pm8150b_fg_profile_valid(integrity)) {
		ret = pm8150b_fg_read_sram(chip, PM8150B_FG_PROFILE_FIRST,
					  prefix, sizeof(prefix));
		if (ret || !memcmp(prefix, chip->fg_profile->data, sizeof(prefix)))
			return ret;
	}

	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_CYCLE_COUNT, cycle_count,
				  sizeof(cycle_count));
	if (ret)
		return ret;
	if (pm8150b_fg_cycle_count(cycle_count, true) < 0)
		memset(cycle_count, 0, sizeof(cycle_count));

	ret = regmap_clear_bits(chip->regmap, PM8150B_FG_RESTART,
				PM8150B_FG_RESTART_GO);
	if (ret)
		return ret;

	ret = pm8150b_fg_write_profile(chip);
	if (ret)
		return ret;
	ret = pm8150b_fg_update_sram(chip, PM8150B_FG_SYS_CFG, PM8150B_FG_VI_SIDELOAD,
				     PM8150B_FG_VI_SIDELOAD);
	if (ret)
		return ret;

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_FIRST_LOG_CURRENT, &first_current,
				    sizeof(first_current));
	if (!ret) {
		integrity = PM8150B_FG_PROFILE_LOADED | PM8150B_FG_PROFILE_RESTARTED;
		ret = pm8150b_fg_write_sram(chip, PM8150B_FG_PROFILE_INTEGRITY,
					    &integrity, sizeof(integrity));
	}
	if (!ret)
		ret = pm8150b_fg_restart(chip);

	clear_ret = pm8150b_fg_update_sram(chip, PM8150B_FG_SYS_CFG,
					   PM8150B_FG_VI_SIDELOAD, 0);
	if (ret || clear_ret) {
		integrity = 0;
		pm8150b_fg_write_sram(chip, PM8150B_FG_PROFILE_INTEGRITY,
				       &integrity, sizeof(integrity));
	}
	if (ret || clear_ret)
		return ret ?: clear_ret;

	if (chip->fg_gen4_v1)
		msleep(1000);
	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_NOM_CAP, &nominal, sizeof(nominal));
	if (ret)
		return ret;
	capacity_reg = chip->fg_gen4_v1 ? PM8150B_FG_ACT_CAP_V1 : PM8150B_FG_ACT_CAP_V2;
	ret = pm8150b_fg_write_sram(chip, capacity_reg, &nominal, sizeof(nominal));
	if (ret)
		return ret;
	chip->fg_profile_reloaded = true;

	return pm8150b_fg_write_sram(chip, PM8150B_FG_CYCLE_COUNT, cycle_count,
				      sizeof(cycle_count));
}

static int pm8150b_fg_read_temp(struct pm8150b_charger *chip, int *temp)
{
	u8 buf[2];
	int ret;

	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_BATT_TEMP, buf, sizeof(buf));
	if (ret)
		return ret;

	*temp = sign_extend32(get_unaligned_le16(buf), 9) * 100 / 40;
	return 0;
}

static int pm8150b_fg_init_cutoff(struct pm8150b_charger *chip)
{
	const __le16 cutoff[] = {
		cpu_to_le16(PM8150B_FG_CUTOFF_MA * 100000 / 48828),
		cpu_to_le16(PM8150B_FG_CUTOFF_MV * 1000000LL / 244141),
	};
	const __le16 sys_term = cpu_to_le16(PM8150B_FG_SYS_TERM_MA * 100000 / 48828);
	const __le16 vbatt_full =
		cpu_to_le16(DIV_ROUND_CLOSEST_ULL((u64)PM8150B_FG_VBATT_FULL_MV * 1000000,
						  244141));
	const u8 ki_chg_val = DIV_ROUND_CLOSEST(PM8150B_FG_KI_COEFF_CHG_VAL * 1000, 61035);
	const u8 ki_chg[3] = { ki_chg_val, ki_chg_val, ki_chg_val };
	const u8 empty = (PM8150B_FG_EMPTY_MV - 2000) * 1000 / 15625;
	int ret;

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_CUTOFF_PARAMS, cutoff, sizeof(cutoff));
	if (ret)
		return ret;
	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_SYS_TERM_CURRENT,
				    &sys_term, sizeof(sys_term));
	if (ret)
		return ret;
	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_VBATT_FULL,
				    &vbatt_full, sizeof(vbatt_full));
	if (ret)
		return ret;
	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_KI_COEFF_CHG,
				    ki_chg, sizeof(ki_chg));
	if (ret)
		return ret;

	return pm8150b_fg_write_sram(chip, PM8150B_FG_VBATT_LOW, &empty, sizeof(empty));
}

static int pm8150b_fg_init_profile(struct pm8150b_charger *chip)
{
	static const u8 therm_coeffs[] = { 0x0d, 0x23, 0xf0, 0x0c, 0x42, 0x00,
					 0xbe, 0xcc, 0xca, 0x81 };
	const __le16 rslow_scale = cpu_to_le16(0x4000);
	const u8 therm_center = 0x5b;
	const u8 soc_delta = 3 * 2048 / 1000;
	u8 rslow[PM8150B_FG_RSLOW_LEN];
	unsigned int status;
	int ret, temp;

	ret = regmap_read(chip->regmap, PM8150B_FG_RRADC_INT_RT_STS, &status);
	if (ret || (status & PM8150B_FG_BATTERY_MISSING))
		return ret;
	ret = pm8150b_fg_init_cutoff(chip);
	if (ret)
		return ret;
	ret = pm8150b_fg_select_profile(chip);
	if (ret || !chip->fg_profile)
		return ret;
	ret = pm8150b_fg_load_profile(chip);
	if (ret)
		return ret;

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_THERM_COEFFS, therm_coeffs,
				    sizeof(therm_coeffs));
	if (ret)
		return ret;
	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_THERM_CENTER, &therm_center, 1);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_FG_BATT_THERM_CFG,
				 GENMASK(1, 0), 2);
	if (ret)
		return ret;

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_BSOC_DELTA_THR, &soc_delta, 1);
	if (ret)
		return ret;
	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_MSOC_DELTA_THR, &soc_delta, 1);
	if (ret)
		return ret;

	if (chip->fg_gen4_v1) {
		ret = pm8150b_fg_update_sram(chip, PM8150B_FG_RSLOW_CFG, BIT(1), 0);
		if (ret)
			return ret;
	}
	if (chip->fg_rslow_scale_wa) {
		ret = pm8150b_fg_write_sram(chip, PM8150B_FG_RSLOW_SCALE_DISCHG,
					    &rslow_scale, sizeof(rslow_scale));
		if (ret)
			return ret;
		ret = pm8150b_fg_write_sram(chip, PM8150B_FG_RSLOW_SCALE_CHG,
					    &rslow_scale, sizeof(rslow_scale));
		if (ret)
			return ret;
	}

	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_RSLOW_COEFFS, rslow, sizeof(rslow));
	if (ret)
		return ret;
	chip->fg_rslow_low = !memcmp(rslow, chip->fg_profile->rslow_low, sizeof(rslow));

	ret = pm8150b_fg_read_temp(chip, &temp);
	if (!ret)
		chip->fg_skip_boot_temp = temp <= -300;
	return ret;
}

static int pm8150b_fg_update_rslow(struct pm8150b_charger *chip, int temp)
{
	const u8 *coeffs;
	bool low = temp < 0;
	int ret;

	if (!chip->fg_profile || low == chip->fg_rslow_low ||
	    READ_ONCE(chip->fg_skip_boot_temp))
		return 0;

	coeffs = low ? chip->fg_profile->rslow_low : chip->fg_profile->rslow_normal;
	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_RSLOW_COEFFS, coeffs,
				    PM8150B_FG_RSLOW_LEN);
	if (!ret)
		chip->fg_rslow_low = low;

	return ret;
}

static int pm8150b_fg_update_cutoff_ki(struct pm8150b_charger *chip,
				       const struct pm8150b_policy_snapshot *s)
{
	u8 ki = (s->battery_raw_temp_decic < 0 && !s->online ?
		 PM8150B_FG_CUTOFF_KI_COLD : PM8150B_FG_CUTOFF_KI_NORMAL) * 1000 / 61035;
	int ret;

	if (s->battery_missing || !chip->fg_profile || chip->fg_cutoff_ki == ki ||
	    READ_ONCE(chip->fg_skip_boot_temp))
		return 0;

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_CUTOFF_KI, &ki, sizeof(ki));
	if (!ret)
		chip->fg_cutoff_ki = ki;

	return ret;
}

static int pm8150b_fg_configure_esr(struct pm8150b_charger *chip, bool fast)
{
	u8 interval = fast ? PM8150B_FG_ESR_FAST_SECS : PM8150B_FG_ESR_SLOW_SECS;
	const u8 timers[] = { interval, 0, interval, 0 };
	/* The SOC limits are encoded on a 0–255 scale, temperatures as signed °C. */
	const u8 thresholds[] = { fast ? 0 : 26, fast ? 255 : 230,
				  fast ? -127 : 10, fast ? 127 : 40 };
	int ret;

	if (fast) {
		ret = enable_irq_wake(chip->fg_esr_irq);
		if (ret)
			return ret;
	}

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_ESR_TIMERS, timers, sizeof(timers));
	if (ret)
		goto undo_wake;
	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_ESR_THRESHOLDS,
				    thresholds, sizeof(thresholds));
	if (ret)
		goto undo_wake;
	ret = pm8150b_fg_update_sram(chip, PM8150B_FG_SYS_CFG, PM8150B_FG_ESR_DISCHG,
				     fast ? PM8150B_FG_ESR_DISCHG : 0);
	if (ret)
		goto undo_wake;

	if (!fast) {
		ret = disable_irq_wake(chip->fg_esr_irq);
		if (ret)
			return ret;
	}

	chip->fg_esr_fast = fast;
	if (fast) {
		enable_irq(chip->fg_esr_irq);
		chip->fg_esr_deadline = ktime_add_ms(ktime_get_boottime(),
					3 * PM8150B_FG_ESR_SAMPLES * interval * 1000);
		alarm_start_timer(&chip->fg_esr_alarm, chip->fg_esr_deadline, false);
	} else {
		disable_irq_nosync(chip->fg_esr_irq);
		alarm_cancel(&chip->fg_esr_alarm);
	}

	return 0;

undo_wake:
	if (fast)
		disable_irq_wake(chip->fg_esr_irq);
	return ret;
}

static int pm8150b_fg_calibrate_esr(struct pm8150b_charger *chip)
{
	u8 sample[20];
	__le16 new_delta[2];
	int ret, measured, characterized, delta, difference;

	/* Read the measured, characterized and delta words under one grant. */
	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_ESR_MEASURED, sample, sizeof(sample));
	if (ret)
		return ret;

	measured = (s16)get_unaligned_le16(sample);
	characterized = (s16)get_unaligned_le16(sample + 10);
	delta = (s16)get_unaligned_le16(sample + 18);
	difference = measured - characterized - delta / 32;
	if (chip->fg_esr_samples)
		difference >>= 2;
	delta = clamp(delta + difference * 32, (int)S16_MIN, (int)S16_MAX);
	new_delta[0] = cpu_to_le16(delta);
	new_delta[1] = new_delta[0];

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_ESR_DELTA_DISCHG, new_delta,
				    sizeof(new_delta));
	if (!ret)
		chip->fg_esr_samples++;
	return ret;
}

static int pm8150b_fg_init_esr(struct pm8150b_charger *chip)
{
	const u8 pulse_threshold = 47 * 1000 / 15625;
	const __le16 delta_threshold = cpu_to_le16(U16_MAX);
	int ret;

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_ESR_PULSE_THR, &pulse_threshold, 1);
	if (ret)
		return ret;
	mutex_lock(&chip->fg_lock);
	ret = regmap_update_bits(chip->regmap, PM8150B_FG_ESR_PULL_DOWN, GENMASK(3, 2), BIT(2));
	mutex_unlock(&chip->fg_lock);
	if (ret)
		return ret;

	ret = pm8150b_fg_write_sram(chip, PM8150B_FG_ESR_DELTA_THR,
				    &delta_threshold, sizeof(delta_threshold));
	if (ret)
		return ret;

	return pm8150b_fg_configure_esr(chip, true);
}

static void pm8150b_fg_esr_work(struct work_struct *work)
{
	struct pm8150b_charger *chip = container_of(work, struct pm8150b_charger, fg_esr_work);
	int ret;

	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down && !chip->suspended && chip->fg_esr_fast &&
	    ktime_get_boottime() >= chip->fg_esr_deadline) {
		ret = pm8150b_fg_configure_esr(chip, false);
		if (!ret) {
			chip->fg_esr_stop_retries = 0;
		} else if (chip->fg_esr_stop_retries < PM8150B_FG_ESR_STOP_MAX_RETRIES) {
			chip->fg_esr_stop_retries++;
			dev_err(chip->dev, "Failed to end fast ESR calibration: %d\n", ret);
			alarm_start_timer(&chip->fg_esr_alarm, ms_to_ktime(1000), true);
		} else {
			dev_err(chip->dev,
				"Stopping fast ESR retry after %u failures: %d\n",
				chip->fg_esr_stop_retries, ret);
		}
	}
	__pm_relax(chip->fg_esr_ws);
	mutex_unlock(&chip->usb_lock);
}

static void pm8150b_fg_esr_alarm(struct alarm *alarm, ktime_t now)
{
	struct pm8150b_charger *chip = container_of(alarm, struct pm8150b_charger, fg_esr_alarm);

	__pm_stay_awake(chip->fg_esr_ws);
	schedule_work(&chip->fg_esr_work);
}

static irqreturn_t pm8150b_fg_esr_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	int ret = 0;

	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down && !chip->suspended && chip->fg_esr_fast) {
		if (chip->fg_esr_samples < PM8150B_FG_ESR_SAMPLES)
			ret = pm8150b_fg_calibrate_esr(chip);
		if (!ret && chip->fg_esr_samples == PM8150B_FG_ESR_SAMPLES)
			ret = pm8150b_fg_configure_esr(chip, false);
		if (ret)
			dev_err_ratelimited(chip->dev, "Failed to calibrate ESR: %d\n", ret);
	}
	mutex_unlock(&chip->usb_lock);

	return IRQ_HANDLED;
}

static int pm8150b_fg_full_capacity(struct pm8150b_charger *chip, __le16 raw)
{
	int uah = le16_to_cpu(raw) * 1000;

	if (!uah || uah > 2 * chip->charge_full_design_uah)
		return 0;

	return uah;
}

static int pm8150b_fg_read_saved_health(struct pm8150b_charger *chip)
{
	struct pm8150b_fg_health *saved;
	struct nvmem_cell *cell;
	size_t len;

	chip->cycle_count = -ENODATA;
	memset(chip->fg_health.cycles, 0xff, sizeof(chip->fg_health.cycles));
	if (!device_property_present(chip->dev, "nvmem-cells"))
		return 0;

	cell = devm_nvmem_cell_get(chip->dev, "fg-health");
	if (IS_ERR(cell))
		return PTR_ERR(cell);
	chip->fg_health_cell = cell;

	saved = nvmem_cell_read(cell, &len);
	if (IS_ERR(saved))
		return PTR_ERR(saved);

	if (len == sizeof(*saved) &&
	    saved->cookie == PM8150B_FG_SDAM_VALID) {
		chip->fg_health = *saved;
		chip->cycle_count = pm8150b_fg_cycle_count(saved->cycles, true);
	}
	kfree(saved);

	return 0;
}

static unsigned int pm8150b_fg_act_cap_reg(const struct pm8150b_charger *chip)
{
	return chip->fg_gen4_v1 ? PM8150B_FG_ACT_CAP_V1 : PM8150B_FG_ACT_CAP_V2;
}

static bool pm8150b_fg_valid_learned_capacity(const struct pm8150b_charger *chip,
					      int cap_uah)
{
	return chip->fg_nominal_uah &&
	       cap_uah >= chip->fg_nominal_uah / 2 &&
	       cap_uah <= chip->fg_nominal_uah * 12 / 10;
}

static int pm8150b_fg_store_learned_capacity(struct pm8150b_charger *chip,
					     int cap_uah)
{
	struct pm8150b_fg_health saved = chip->fg_health;
	__le16 cap_mah = cpu_to_le16(DIV_ROUND_CLOSEST(cap_uah, 1000));
	int ret;

	/* Feed the learned full capacity back into FG SRAM like downstream qpnp-fg-gen4. */
	ret = pm8150b_fg_write_sram(chip, pm8150b_fg_act_cap_reg(chip),
				    &cap_mah, sizeof(cap_mah));
	if (ret)
		return ret;

	saved.capacity = cap_mah;
	saved.cookie = PM8150B_FG_SDAM_VALID;
	saved.calibrated = PM8150B_FG_SDAM_CALIBRATED;
	ret = nvmem_cell_write(chip->fg_health_cell, &saved, sizeof(saved));
	if (ret < 0)
		return ret;

	chip->fg_health = saved;
	WRITE_ONCE(chip->charge_full_uah, le16_to_cpu(cap_mah) * 1000);
	return 0;
}

static int pm8150b_fg_read_health(struct pm8150b_charger *chip)
{
	__le16 buckets[PM8150B_FG_CYCLE_BUCKETS], capacity, sram_cap, nominal;
	unsigned int reg;
	bool calibrated;
	int cap_uah;
	u8 profile;
	int ret;

	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_PROFILE_INTEGRITY,
				  &profile, sizeof(profile));
	if (ret || !(profile & PM8150B_FG_PROFILE_LOADED))
		return ret;

	ret = pm8150b_fg_read_sram(chip, PM8150B_FG_NOM_CAP,
				  &nominal, sizeof(nominal));
	if (ret)
		return ret;

	chip->fg_nominal_uah = pm8150b_fg_full_capacity(chip, nominal);
	if (chip->fg_profile_reloaded) {
		/* A freshly loaded battery profile supersedes prior SDAM learned capacity. */
		chip->fg_health.capacity = 0;
		chip->fg_health.calibrated = 0;
	}
	reg = pm8150b_fg_act_cap_reg(chip);
	ret = pm8150b_fg_read_sram(chip, reg, &sram_cap, sizeof(sram_cap));
	if (ret)
		return ret;

	capacity = chip->fg_health.capacity;
	calibrated = chip->fg_health.calibrated == PM8150B_FG_SDAM_CALIBRATED;
	cap_uah = pm8150b_fg_full_capacity(chip, capacity);
	if (!calibrated || !pm8150b_fg_valid_learned_capacity(chip, cap_uah)) {
		calibrated = false;
		capacity = sram_cap;
		cap_uah = pm8150b_fg_full_capacity(chip, capacity);
	} else if (sram_cap != capacity) {
		/* Restore SDAM learned capacity into FG SRAM if SRAM drifted or reset. */
		ret = pm8150b_fg_write_sram(chip, reg, &capacity, sizeof(capacity));
		if (ret)
			dev_warn(chip->dev,
				 "Failed to sync learned capacity to FG SRAM: %d\n", ret);
	}

	/* Loading a new fuel gauge profile seeds ACT_CAP with NOM_CAP. */
	if (nominal && (capacity != nominal || calibrated))
		chip->charge_full_uah = cap_uah;

	if (chip->cycle_count < 0) {
		ret = pm8150b_fg_read_sram(chip, PM8150B_FG_CYCLE_COUNT,
					  buckets, sizeof(buckets));
		if (ret)
			return ret;
		chip->cycle_count = pm8150b_fg_cycle_count(buckets, false);
		if (chip->cycle_count >= 0)
			memcpy(chip->fg_health.cycles, buckets, sizeof(buckets));
	}

	return 0;
}

static int pm8150b_fg_charge_counter(struct pm8150b_charger *chip, int *charge_uah)
{
	unsigned int reg;
	__le32 raw;
	s32 cc;
	int ret;

	if (!chip->fg_nominal_uah)
		return -ENODATA;

	reg = chip->fg_gen4_v1 ? PM8150B_FG_CC_SOC_V1 : PM8150B_FG_CC_SOC_V2;
	ret = pm8150b_fg_read_sram(chip, reg, &raw, sizeof(raw));
	if (ret)
		return ret;

	cc = le32_to_cpu(raw);
	*charge_uah = div_s64((s64)cc * chip->fg_nominal_uah, PM8150B_FG_CC_SOC_MAX);

	return 0;
}

static int pm8150b_fg_begin_learning(struct pm8150b_charger *chip,
				     unsigned int cc_reg)
{
	unsigned int batt_reg, cap_reg;
	__le16 cap_raw;
	__le32 raw;
	u32 soc, cc;
	int baseline, ret;

	batt_reg = chip->fg_gen4_v1 ? PM8150B_FG_BATT_SOC_V1 : PM8150B_FG_BATT_SOC_V2;
	ret = pm8150b_fg_read_sram(chip, batt_reg, &raw, sizeof(raw));
	if (ret)
		return ret;
	soc = le32_to_cpu(raw);
	if (DIV_ROUND_CLOSEST_ULL((u64)soc * 100, U32_MAX) > PM8150B_FG_LEARN_MAX_SOC)
		return 0;

	cap_reg = pm8150b_fg_act_cap_reg(chip);
	ret = pm8150b_fg_read_sram(chip, cap_reg, &cap_raw, sizeof(cap_raw));
	if (ret)
		return ret;
	baseline = pm8150b_fg_full_capacity(chip, cap_raw);
	if (!baseline)
		baseline = chip->fg_nominal_uah;

	/* The software coulomb counter must start at the gauge's internal SOC. */
	cc = div_u64((u64)soc * PM8150B_FG_CC_SOC_MAX, U32_MAX);
	raw = cpu_to_le32(cc);
	ret = pm8150b_fg_write_sram(chip, cc_reg, &raw, sizeof(raw));
	if (ret)
		return ret;

	chip->fg_initial_cc_soc = cc;
	chip->fg_learn_base_uah = baseline;
	dev_info(chip->dev, "Fuel gauge capacity learning started\n");
	return 0;
}

static int pm8150b_fg_finish_learning(struct pm8150b_charger *chip,
				      unsigned int cc_reg, int baseline)
{
	const __le32 full_cc = cpu_to_le32(PM8150B_FG_CC_SOC_MAX);
	__le32 raw;
	s32 cc;
	int cap_uah, ret;

	ret = pm8150b_fg_read_sram(chip, cc_reg, &raw, sizeof(raw));
	if (ret)
		return ret;
	cc = le32_to_cpu(raw);
	/* An interrupted or reset counter cannot account for a full charge. */
	if (cc < 0 ||
	    (u32)cc < chip->fg_initial_cc_soc + PM8150B_FG_CC_SOC_MAX / 2)
		return 0;

	cap_uah = DIV_ROUND_CLOSEST_ULL((u64)baseline * cc, PM8150B_FG_CC_SOC_MAX);
	if (!pm8150b_fg_valid_learned_capacity(chip, cap_uah))
		return 0;

	/* Prime CC_SOC_SW to full on termination like downstream cap_learning_done(). */
	ret = pm8150b_fg_write_sram(chip, cc_reg, &full_cc, sizeof(full_cc));
	if (ret)
		return ret;

	ret = pm8150b_fg_store_learned_capacity(chip, cap_uah);
	if (ret)
		return ret;

	power_supply_changed(chip->battery);
	dev_info(chip->dev, "Fuel gauge learned full capacity: %d uAh (previous %d uAh)\n",
		 chip->charge_full_uah, baseline);
	return 0;
}

static void pm8150b_fg_update_learning(struct pm8150b_charger *chip,
				      const struct pm8150b_policy_snapshot *s,
				      const struct pm8150b_policy_target *target)
{
	unsigned int cc_reg;
	int baseline, ret = 0;

	if (!chip->fg_health_cell || !chip->fg_nominal_uah)
		return;
	if (!s->present || target->disable_charging || target->suspend_input ||
	    chip->charge_end_threshold != 100 ||
	    target->fv_uv != chip->profile_fv_uv ||
	    s->battery_raw_temp_decic < PM8150B_FG_LEARN_MIN_TEMP ||
	    s->battery_raw_temp_decic > PM8150B_FG_LEARN_MAX_TEMP) {
		chip->fg_learn_base_uah = 0;
		return;
	}

	cc_reg = chip->fg_gen4_v1 ? PM8150B_FG_CC_SOC_SW_V1 : PM8150B_FG_CC_SOC_SW_V2;
	if (s->phase == PM8150B_TERMINATE_CHARGE && chip->fg_learn_base_uah) {
		baseline = chip->fg_learn_base_uah;
		chip->fg_learn_base_uah = 0;
		ret = pm8150b_fg_finish_learning(chip, cc_reg, baseline);
	} else if (s->online &&
		   s->phase >= PM8150B_TRICKLE_CHARGE &&
		   s->phase <= PM8150B_FULLON_CHARGE &&
		   !chip->fg_learn_base_uah &&
		   s->battery_capacity <= PM8150B_FG_LEARN_MAX_SOC) {
		ret = pm8150b_fg_begin_learning(chip, cc_reg);
	}

	if (ret)
		dev_warn_ratelimited(chip->dev, "Failed to update fuel gauge learning: %d\n", ret);
}

static int pm8150b_fg_set_smb_measure(struct pm8150b_charger *chip,
				      bool enable)
{
	int ret;

	if (chip->fg_smb_measure_enabled == enable)
		return 0;

	mutex_lock(&chip->fg_lock);
	pm_stay_awake(chip->dev);
	/* Keep CPUs out of cluster CXSD while awaiting the FG mem-attn boundary. */
	cpu_latency_qos_update_request(&chip->fg_qos, PM8150B_CXSD_BLOCK_LATENCY_US);
	/* Changing the conversion sequence requires the FG measurement boundary. */
	reinit_completion(&chip->fg_mem_attn);
	enable_irq(chip->fg_mem_attn_irq);
	ret = wait_for_completion_timeout(&chip->fg_mem_attn,
					  msecs_to_jiffies(2000));
	disable_irq(chip->fg_mem_attn_irq);
	if (!ret) {
		ret = -ETIMEDOUT;
		goto unlock;
	}

	ret = regmap_update_bits(chip->regmap, PM8150B_FG_CNV_CHAR_CFG,
				 PM8150B_FG_SMB_MEASURE_EN,
				 enable ? PM8150B_FG_SMB_MEASURE_EN : 0);
unlock:
	cpu_latency_qos_update_request(&chip->fg_qos, PM_QOS_DEFAULT_VALUE);
	pm_relax(chip->dev);
	mutex_unlock(&chip->fg_lock);
	if (ret)
		return ret;

	chip->fg_smb_measure_enabled = enable;
	return 0;
}

static int pm8150b_fg_read_shadow(struct pm8150b_charger *chip,
				  unsigned int reg,
				  unsigned int copy_reg, u16 *raw)
{
	u8 buf[2], copy[2];
	int i, ret;

	mutex_lock(&chip->fg_lock);
	for (i = 0; i < 3; i++) {
		ret = regmap_bulk_read(chip->regmap, reg, buf, sizeof(buf));
		if (ret)
			goto unlock;
		ret = regmap_bulk_read(chip->regmap, copy_reg, copy,
				       sizeof(copy));
		if (ret)
			goto unlock;
		if (!memcmp(buf, copy, sizeof(buf))) {
			*raw = get_unaligned_le16(buf);
			ret = 0;
			goto unlock;
		}
	}

	ret = -EIO;
unlock:
	mutex_unlock(&chip->fg_lock);
	return ret;
}

static int pm8150b_fg_capacity(struct pm8150b_charger *chip, int *capacity, u8 *soc_raw)
{
	u8 raw[2];
	int i, ret;

	mutex_lock(&chip->fg_lock);
	for (i = 0; i < 3; i++) {
		ret = regmap_bulk_read(chip->regmap, PM8150B_FG_MONOTONIC_SOC,
				       raw, sizeof(raw));
		if (ret)
			goto unlock;
		if (raw[0] == raw[1])
			break;
	}
	if (i == 3) {
		ret = -EIO;
		goto unlock;
	}

	if (soc_raw)
		*soc_raw = raw[0];

	if (raw[0] == 255)
		*capacity = 100;
	else if (!raw[0])
		*capacity = 0;
	else
		*capacity = DIV_ROUND_CLOSEST((raw[0] - 1) * 98, 253) + 1;

	ret = 0;
unlock:
	mutex_unlock(&chip->fg_lock);
	return ret;
}

static int pm8150b_fg_reported_capacity(struct pm8150b_charger *chip, int *capacity)
{
	int override = READ_ONCE(chip->fg_soc_override);

	if (override < 0)
		return pm8150b_fg_capacity(chip, capacity, NULL);

	*capacity = override;
	return 0;
}

static int pm8150b_fg_set_bsoc_irq(struct pm8150b_charger *chip, bool enable)
{
	int ret;

	if (enable == chip->fg_bsoc_enabled)
		return 0;

	if (enable) {
		ret = enable_irq_wake(chip->fg_bsoc_irq);
		if (ret)
			return ret;
		enable_irq(chip->fg_bsoc_irq);
	} else {
		ret = disable_irq_wake(chip->fg_bsoc_irq);
		if (ret)
			return ret;
		disable_irq_nosync(chip->fg_bsoc_irq);
	}
	chip->fg_bsoc_enabled = enable;

	return 0;
}

static int pm8150b_fg_sync_full_soc(struct pm8150b_charger *chip)
{
	unsigned int batt_soc, full_soc, monotonic_soc;
	const __le16 full = cpu_to_le16(U16_MAX);
	__le16 bsoc;
	int ret;

	if (chip->fg_gen4_v1) {
		batt_soc = PM8150B_FG_BATT_SOC_V1;
		full_soc = PM8150B_FG_FULL_SOC_V1;
		monotonic_soc = PM8150B_FG_MONOTONIC_SOC_V1;
	} else {
		batt_soc = PM8150B_FG_BATT_SOC_V2;
		full_soc = PM8150B_FG_FULL_SOC_V2;
		monotonic_soc = PM8150B_FG_MONOTONIC_SOC_V2;
	}

	ret = pm8150b_fg_begin_sram_access(chip);
	if (!ret)
		ret = regmap_bulk_read(chip->regmap, batt_soc + 2, &bsoc, sizeof(bsoc));
	if (!ret)
		ret = regmap_bulk_write(chip->regmap, full_soc, &bsoc, sizeof(bsoc));
	if (!ret)
		ret = regmap_bulk_write(chip->regmap, monotonic_soc, &full, sizeof(full));

	return pm8150b_fg_end_sram_access(chip, ret);
}

static int pm8150b_fg_update_full_soc(struct pm8150b_charger *chip,
				      const struct pm8150b_policy_snapshot *s)
{
	bool done = s->present && (s->phase == PM8150B_TERMINATE_CHARGE ||
				   chip->termination_blocked);
	int msoc = s->battery_capacity;
	int rounded_soc = DIV_ROUND_CLOSEST(s->battery_soc_raw * 100, 255);
	int ret;

	if (!chip->fg_profile)
		return 0;

	ret = pm8150b_fg_set_bsoc_irq(chip, done && !s->battery_missing);
	if (ret)
		return ret;
	if (s->battery_missing)
		return 0;

	if (chip->fg_vbatt_low &&
	    s->battery_voltage_uv >= PM8150B_FG_VBATT_RECOVER_MV * 1000 &&
	    (s->present || msoc > 0))
		chip->fg_vbatt_low = false;

	if (done && !chip->fg_charge_full && rounded_soc >= 99 &&
	    !s->battery_temp_limited && !s->battery_overvoltage &&
	    chip->temp_zone == PM8150B_TEMP_NORMAL)
		chip->fg_charge_full = true;

	if (chip->fg_charge_full) {
		if (done) {
			WRITE_ONCE(chip->fg_soc_override, chip->fg_vbatt_low ? 0 : 100);
			return 0;
		}

		ret = pm8150b_fg_sync_full_soc(chip);
		if (ret)
			return ret;

		chip->fg_charge_full = false;
		chip->fg_delta_soc = rounded_soc >= 91 ? 100 - rounded_soc : 0;
		chip->fg_maint_soc = 100;
	} else if (chip->fg_delta_soc > 0) {
		if (msoc >= chip->fg_maint_soc) {
			chip->fg_delta_soc = 0;
		} else if (msoc < chip->fg_last_msoc && chip->fg_maint_soc > 0) {
			/* Spread the offset over subsequent 10% boundaries. */
			chip->fg_maint_soc--;
			if (!(msoc % 10) && chip->fg_maint_soc > 0) {
				chip->fg_maint_soc--;
				chip->fg_delta_soc--;
			}
			if (chip->fg_maint_soc <= msoc)
				chip->fg_delta_soc = 0;
		}
	}
	chip->fg_last_msoc = msoc;
	WRITE_ONCE(chip->fg_soc_override, chip->fg_vbatt_low ? 0 :
		   chip->fg_delta_soc > 0 ? chip->fg_maint_soc : -1);

	return 0;
}

static int pm8150b_fg_voltage(struct pm8150b_charger *chip, int *voltage)
{
	u16 raw;
	int ret;

	ret = pm8150b_fg_read_shadow(chip, PM8150B_FG_VBATT,
				     PM8150B_FG_VBATT_COPY, &raw);
	if (!ret)
		*voltage = div_u64((u64)raw * 122070, 1000);

	return ret;
}

static int pm8150b_fg_current(struct pm8150b_charger *chip, int *current_ua)
{
	u16 raw;
	int ret;

	ret = pm8150b_fg_read_shadow(chip, PM8150B_FG_IBATT,
				     PM8150B_FG_IBATT_COPY, &raw);
	if (!ret) {
		/* The FG sign is opposite to the power-supply ABI convention. */
		*current_ua = -div_s64((s64)(s16)raw * 488281, 1000);
	}

	return ret;
}

static int pm8150b_fg_compensate_temp(struct pm8150b_charger *chip, int raw, bool charging)
{
	const typeof(*pm8150b_alphaplus_temp_offsets) *table = pm8150b_alphaplus_temp_offsets;
	const unsigned int count = ARRAY_SIZE(pm8150b_alphaplus_temp_offsets);
	unsigned int i;
	int temp = raw, current_ua, current_ma;

	if (!chip->alphaplus)
		return raw;

	if (READ_ONCE(chip->fg_skip_boot_temp)) {
		if (raw <= -300)
			return 250;
		WRITE_ONCE(chip->fg_skip_boot_temp, false);
	}

	for (i = 0; i < count && raw >= table[i].temp; i++)
		;
	if (!i)
		temp += table[0].offset;
	else if (i == count)
		temp += table[count - 1].offset;
	else
		temp += table[i - 1].offset +
			(raw - table[i - 1].temp) * (table[i].offset - table[i - 1].offset) /
			(table[i].temp - table[i - 1].temp);

	if (charging && !pm8150b_fg_current(chip, &current_ua) && current_ua > 0) {
		current_ma = current_ua / 1000;
		temp -= div_s64((s64)current_ma * current_ma * 30, 10000000);
	}

	return temp;
}

static int pm8150b_fg_power(struct pm8150b_charger *chip, int *power_uw)
{
	int voltage_uv, current_ua, ret;

	ret = pm8150b_fg_voltage(chip, &voltage_uv);
	if (ret)
		return ret;

	ret = pm8150b_fg_current(chip, &current_ua);
	if (!ret)
		*power_uw = div_s64((s64)voltage_uv * current_ua, 1000000);

	return ret;
}

static int pm8150b_usb_present(struct pm8150b_charger *chip, int *present)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_USB_INT_RT_STS, &val);
	if (!ret)
		*present = !!(val & PM8150B_USB_PLUGIN);

	return ret;
}

static int pm8150b_usb_online(struct pm8150b_charger *chip, int *online)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_POWER_PATH_STATUS, &val);
	if (!ret)
		*online = (val & PM8150B_USE_USBIN) &&
			  (val & PM8150B_VALID_INPUT);

	return ret;
}

static int pm8150b_dc_present(struct pm8150b_charger *chip, int *present)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_DC_INT_RT_STS, &val);
	if (!ret)
		*present = !!(val & PM8150B_DC_PLUGIN);

	return ret;
}

static int pm8150b_dc_online(struct pm8150b_charger *chip, int *online)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_POWER_PATH_STATUS, &val);
	if (!ret)
		*online = (val & PM8150B_USE_DCIN) &&
			  (val & PM8150B_VALID_INPUT);

	return ret;
}

static int pm8150b_set_dc_input(struct pm8150b_charger *chip, bool suspend,
				 int limit_ua)
{
	int ret;

	if (!suspend) {
		ret = regmap_write(chip->regmap, PM8150B_DCDC_DC_ICL_CFG,
				   limit_ua / PM8150B_DC_ICL_STEP_UA);
		if (ret)
			return ret;
	}

	return regmap_update_bits(chip->regmap, PM8150B_DCIN_CMD_IL,
				  PM8150B_DCIN_SUSPEND,
				  suspend ? PM8150B_DCIN_SUSPEND : 0);
}

static int pm8150b_read_adc(struct pm8150b_charger *chip,
			    struct iio_channel *channel, int *value)
{
	int ret;

	mutex_lock(&chip->adc_lock);
	ret = iio_read_channel_processed(channel, value);
	mutex_unlock(&chip->adc_lock);

	return ret;
}

static int pm8150b_read_board_temperature(struct pm8150b_charger *chip,
					  bool wired, int *temperature_mc)
{
	bool display_on = backlight_get_brightness(chip->backlight) > 0;
	int xo_mc, skin_mc, ret;

	ret = pm8150b_read_adc(chip, chip->xo_therm, &xo_mc);
	if (ret)
		return ret;
	ret = pm8150b_read_adc(chip, chip->skin_therm, &skin_mc);
	if (ret)
		return ret;
	*temperature_mc = pm8150b_board_temperature(chip->board_thermal,
						    xo_mc, skin_mc, wired, display_on);

	return 0;
}

static int pm8150b_read_mid_voltage(struct pm8150b_charger *chip, int *value)
{
	int present, ret;

	mutex_lock(&chip->adc_lock);
	ret = pm8150b_usb_present(chip, &present);
	if (ret)
		goto unlock;
	if (!present) {
		*value = 0;
		ret = 0;
		goto unlock;
	}

	ret = iio_read_channel_processed(chip->mid_chg, value);

unlock:
	mutex_unlock(&chip->adc_lock);

	return ret;
}

static int pm8150b_usb_source(struct pm8150b_charger *chip, int *type,
			      int *current_max_ua)
{
	unsigned int apsd_status, val;
	int present, ret;

	/* Availability must not depend on our own USBIN suspend state. */
	ret = pm8150b_usb_present(chip, &present);
	if (ret || !present) {
		*type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		*current_max_ua = PM8150B_USB_ICL_UNKNOWN_UA;
		return ret;
	}
	if (chip->pd_active) {
		*type = POWER_SUPPLY_USB_TYPE_PD;
		*current_max_ua = chip->typec_current_max_ua;
		return 0;
	}

	ret = regmap_read(chip->regmap, PM8150B_APSD_STATUS, &apsd_status);
	if (ret)
		return ret;
	if (!(apsd_status & PM8150B_APSD_DONE)) {
		*type = chip->typec_online ? POWER_SUPPLY_USB_TYPE_C :
			POWER_SUPPLY_USB_TYPE_UNKNOWN;
		*current_max_ua = chip->typec_online ?
			chip->typec_current_max_ua : PM8150B_USB_ICL_UNKNOWN_UA;
		return 0;
	}

	ret = regmap_read(chip->regmap, PM8150B_APSD_RESULT, &val);
	if (ret)
		return ret;
	if (val & PM8150B_APSD_CDP) {
		*type = POWER_SUPPLY_USB_TYPE_CDP;
		*current_max_ua = PM8150B_USB_ICL_CDP_UA;
	} else if (val & (PM8150B_APSD_DCP | PM8150B_APSD_OCP)) {
		*type = POWER_SUPPLY_USB_TYPE_DCP;
		*current_max_ua = PM8150B_USB_ICL_DCP_UA;
	} else if (val & PM8150B_APSD_SDP) {
		*type = POWER_SUPPLY_USB_TYPE_SDP;
		/* The gadget supplies the speed-specific limit for default Rp. */
		*current_max_ua = PM8150B_USB_ICL_USB3_MAX_UA;
	} else {
		*type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		*current_max_ua = PM8150B_USB_ICL_UNKNOWN_UA;
	}
	/*
	 * A Type-C source advertising Rp med/high may supply more than the
	 * BC1.2 result, so take the higher of the two.
	 */
	if (chip->typec_online)
		*current_max_ua = max(*current_max_ua,
				      chip->typec_current_max_ua);
	return 0;
}

static int pm8150b_rerun_aicl(struct pm8150b_charger *chip);

/*
 * USB51 mode only encodes the four BC1.2 SDP steps. Any other limit has to use
 * high-current mode, where USBIN_MODE_CHG keeps USB_ICL_CFG in control.
 */
static bool pm8150b_icl_is_usb51_step(int current_ua, unsigned int *icl_options)
{
	switch (current_ua) {
	case PM8150B_USB_ICL_UNKNOWN_UA:
		*icl_options = 0;
		return true;
	case PM8150B_USB_ICL_USB3_MIN_UA:
		*icl_options = PM8150B_USB3P0_SEL;
		return true;
	case PM8150B_USB_ICL_SDP_UA:
		*icl_options = PM8150B_USB51_MODE;
		return true;
	case PM8150B_USB_ICL_USB3_MAX_UA:
		*icl_options = PM8150B_USB3P0_SEL | PM8150B_USB51_MODE;
		return true;
	default:
		return false;
	}
}

static int pm8150b_set_usb_icl(struct pm8150b_charger *chip, int current_ua,
			       bool usb_present)
{
	unsigned int icl_options = PM8150B_USBIN_MODE_CHG;
	unsigned int icl_mask = PM8150B_USBIN_MODE_CHG;
	int old_icl_ua = chip->applied_icl_ua;
	bool cacheable = usb_present == chip->input_present;
	bool usb51;
	int ret;

	current_ua = clamp(current_ua, 0, PM8150B_USB_ICL_FAST_5V_UA);
	current_ua = rounddown(current_ua, PM8150B_USB_ICL_STEP_UA);
	if (cacheable && current_ua == old_icl_ua)
		return 0;
	/* Invalidate the cached limit before changing the input mode. */
	chip->applied_icl_ua = -1;
	ret = regmap_write(chip->regmap, PM8150B_USB_ICL_CFG,
			   current_ua / PM8150B_USB_ICL_STEP_UA);
	if (ret)
		return ret;

	usb51 = usb_present && pm8150b_icl_is_usb51_step(current_ua, &icl_options);
	if (usb51)
		icl_mask |= PM8150B_USB3P0_SEL | PM8150B_USB51_MODE;

	ret = regmap_update_bits(chip->regmap, PM8150B_USB_ICL_OPTIONS,
				 icl_mask, icl_options);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_CMD_ICL_OVERRIDE,
				 PM8150B_ICL_OVERRIDE, usb51 ? PM8150B_ICL_OVERRIDE : 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_USB_LOAD_CFG,
				 PM8150B_ICL_OVERRIDE_AFTER_APSD,
				 usb_present && !usb51 ? PM8150B_ICL_OVERRIDE_AFTER_APSD : 0);
	if (ret)
		return ret;
	/* Re-evaluate a USB51 step or a settled input below the new limit. */
	if (usb_present && (usb51 || current_ua > old_icl_ua))
		ret = pm8150b_rerun_aicl(chip);
	/* A policy fallback can select HW_AUTO while USB is still attached. */
	if (!ret && cacheable)
		chip->applied_icl_ua = current_ua;

	return ret;
}

static int pm8150b_aicl_cont_from_raw(unsigned int raw)
{
	if (raw >= 16)
		return 5600 + (raw - 16) * 200;

	return PM8150B_AICL_CONT_MIN_MV + raw * 100;
}

static unsigned int pm8150b_aicl_cont_to_raw(int threshold_mv)
{
	if (threshold_mv >= 5600)
		return 16 + (threshold_mv - 5600) / 200;

	return (threshold_mv - PM8150B_AICL_CONT_MIN_MV) / 100;
}

static int pm8150b_set_aicl_thresholds(struct pm8150b_charger *chip,
				       int threshold_5v_mv,
				       int threshold_cont_mv)
{
	int reg_5v_mv, reg_cont_mv;
	int ret;

	reg_5v_mv = clamp(threshold_5v_mv, PM8150B_AICL_5V_MIN_MV,
			  PM8150B_AICL_5V_MAX_MV);
	reg_cont_mv = clamp(threshold_cont_mv, PM8150B_AICL_CONT_MIN_MV,
			    PM8150B_AICL_CONT_MAX_MV);
	ret = regmap_write(chip->regmap, PM8150B_AICL_5V_THRESHOLD,
			   (reg_5v_mv - PM8150B_AICL_5V_MIN_MV) / 100);
	if (ret)
		return ret;
	ret = regmap_write(chip->regmap, PM8150B_AICL_CONT_THRESHOLD,
			   pm8150b_aicl_cont_to_raw(reg_cont_mv));
	if (!ret) {
		/*
		 * Track the requested value, not the register clamp, so the UV
		 * storm walk terminates after the same number of steps as the
		 * hardware allows.
		 */
		chip->aicl_5v_threshold_mv = threshold_5v_mv;
		chip->aicl_cont_threshold_mv = threshold_cont_mv;
	}

	return ret;
}

static int pm8150b_read_aicl_thresholds(struct pm8150b_charger *chip)
{
	unsigned int raw_5v, raw_cont;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_AICL_5V_THRESHOLD,
			  &raw_5v);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, PM8150B_AICL_CONT_THRESHOLD,
			  &raw_cont);
	if (ret)
		return ret;

	chip->default_aicl_5v_threshold_mv =
		clamp(PM8150B_AICL_5V_MIN_MV + (int)raw_5v * 100,
		      PM8150B_AICL_5V_MIN_MV, PM8150B_AICL_5V_MAX_MV);
	chip->default_aicl_cont_threshold_mv =
		clamp(pm8150b_aicl_cont_from_raw(raw_cont),
		      PM8150B_AICL_CONT_MIN_MV, PM8150B_AICL_CONT_MAX_MV);
	chip->aicl_5v_threshold_mv = chip->default_aicl_5v_threshold_mv;
	chip->aicl_cont_threshold_mv = chip->default_aicl_cont_threshold_mv;

	return 0;
}

static void pm8150b_reset_aicl_state(struct pm8150b_charger *chip)
{
	int ret;

	chip->usbin_uv_count = 0;
	chip->usbin_uv_last = 0;
	chip->aicl_max_reached = false;
	ret = pm8150b_set_aicl_thresholds(chip,
					  chip->default_aicl_5v_threshold_mv,
					  chip->default_aicl_cont_threshold_mv);
	if (ret)
		dev_warn(chip->dev, "Failed to restore AICL thresholds: %d\n", ret);
}

static int pm8150b_set_fcc(struct pm8150b_charger *chip, int current_ua)
{
	int ret;

	current_ua = clamp(current_ua, PM8150B_FCC_STEP_UA,
			   chip->profile_fcc_ua);
	current_ua = rounddown(current_ua, PM8150B_FCC_STEP_UA);
	if (current_ua == chip->applied_fcc_ua)
		return 0;
	chip->applied_fcc_ua = -1;
	ret = regmap_write(chip->regmap, PM8150B_CHGR_FCC_CFG,
			   current_ua / PM8150B_FCC_STEP_UA);
	if (!ret)
		chip->applied_fcc_ua = current_ua;

	return ret;
}

static int pm8150b_set_fv(struct pm8150b_charger *chip, int voltage_uv)
{
	int ret;

	voltage_uv = clamp(voltage_uv, PM8150B_FV_MIN_UV,
			   chip->profile_fv_uv);
	voltage_uv = rounddown(voltage_uv - PM8150B_FV_MIN_UV,
			       PM8150B_FV_STEP_UV) + PM8150B_FV_MIN_UV;
	if (voltage_uv == chip->applied_fv_uv)
		return 0;
	chip->applied_fv_uv = -1;
	ret = regmap_write(chip->regmap, PM8150B_CHGR_FV_CFG,
			   (voltage_uv - PM8150B_FV_MIN_UV) /
			   PM8150B_FV_STEP_UV);
	if (!ret)
		chip->applied_fv_uv = voltage_uv;

	return ret;
}

static int pm8150b_rerun_aicl(struct pm8150b_charger *chip)
{
	unsigned int val;
	int ret;

	/* Rerunning AICL while the input is suspended latches a zero limit. */
	ret = regmap_read(chip->regmap, PM8150B_POWER_PATH_STATUS, &val);
	if (ret)
		return ret;
	if (val & PM8150B_USBIN_SUSPEND_STS)
		return 0;

	return regmap_write(chip->regmap, PM8150B_AICL_CMD,
			    PM8150B_RERUN_AICL);
}

static unsigned int pm8150b_input_fsw(int voltage_uv)
{
	if (voltage_uv <= PM8150B_USB_VOLTAGE_5V_UV)
		return PM8150B_FSW_5V;
	if (voltage_uv < PM8150B_USB_VOLTAGE_9V_UV)
		return PM8150B_FSW_6V_8V;

	return PM8150B_FSW_9V;
}

static int pm8150b_configure_recharge(struct pm8150b_charger *chip)
{
	unsigned int cfg2, samples, soc;
	unsigned int raw_soc = DIV_ROUND_CLOSEST(chip->auto_recharge_soc * 255,
						 100);
	int ret;

	ret = regmap_update_bits(chip->regmap, PM8150B_CHGR_CFG2,
				 PM8150B_RECHG_MASK, PM8150B_SOC_BASED_RECHG);
	if (ret)
		return ret;
	ret = regmap_write(chip->regmap, PM8150B_CHGR_RCHG_SOC_CFG, raw_soc);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_CHGR_TERM_RCHG_CFG,
				 PM8150B_RCHG_SAMPLE_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_read(chip->regmap, PM8150B_CHGR_CFG2, &cfg2);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, PM8150B_CHGR_RCHG_SOC_CFG, &soc);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, PM8150B_CHGR_TERM_RCHG_CFG, &samples);
	if (ret)
		return ret;
	if ((cfg2 & PM8150B_RECHG_MASK) != PM8150B_SOC_BASED_RECHG ||
	    soc != raw_soc || (samples & PM8150B_RCHG_SAMPLE_MASK))
		return -EIO;

	return 0;
}

static int pm8150b_parallel_set(struct pm8150b_charger *chip,
				enum power_supply_property property, int value)
{
	union power_supply_propval val = { .intval = value };

	return power_supply_set_property(chip->parallel, property, &val);
}

static int pm8150b_set_esr_fcc_control(struct pm8150b_charger *chip,
				       bool parallel)
{
	int ret;

	mutex_lock(&chip->fg_lock);
	ret = regmap_update_bits(chip->regmap, PM8150B_FG_ESR_FAST_CRG_CFG,
				 PM8150B_FG_ESR_FCC_MASK,
				 parallel ? PM8150B_FG_ESR_FCC_PARALLEL :
				 PM8150B_FG_ESR_FCC_SINGLE);
	mutex_unlock(&chip->fg_lock);

	return ret;
}

static int pm8150b_disable_parallel(struct pm8150b_charger *chip)
{
	int ret;

	if (!chip->parallel_enabled && !chip->parallel_uncertain)
		return pm8150b_set_esr_fcc_control(chip, false);

	ret = pm8150b_parallel_set(chip, POWER_SUPPLY_PROP_ONLINE, 0);
	if (!ret) {
		chip->parallel_enabled = false;
		chip->parallel_uncertain = false;
		chip->parallel_fcc_ua = 0;
		chip->parallel_fv_uv = 0;
		if (chip->input_present)
			chip->parallel_enable_after = jiffies +
				msecs_to_jiffies(PM8150B_PARALLEL_AICL_SETTLE_MS);
	} else {
		chip->parallel_uncertain = true;
	}
	if (!ret)
		ret = pm8150b_set_esr_fcc_control(chip, false);

	return ret;
}

static int pm8150b_set_charging(struct pm8150b_charger *chip, bool enable)
{
	unsigned int cmd;
	int ret;

	ret = regmap_update_bits(chip->regmap, PM8150B_CHGR_ENABLE_CMD,
				 PM8150B_CHARGING_ENABLE,
				 enable ? PM8150B_CHARGING_ENABLE : 0);
	if (!ret) {
		ret = regmap_read(chip->regmap, PM8150B_CHGR_ENABLE_CMD, &cmd);
		if (!ret && !!(cmd & PM8150B_CHARGING_ENABLE) != enable)
			ret = -EIO;
	}
	chip->charging_state_valid = !ret;
	if (!ret)
		chip->charging_enabled = enable;
	return ret;
}

static void pm8150b_stop_charging(struct pm8150b_charger *chip)
{
	int main_ret, parallel_ret, input_ret, dc_ret = 0;

	main_ret = pm8150b_set_charging(chip, false);
	parallel_ret = pm8150b_disable_parallel(chip);
	input_ret = pm8150b_set_usb_icl(chip, PM8150B_USB_ICL_UNKNOWN_UA, false);
	if (chip->receiver)
		dc_ret = pm8150b_set_dc_input(chip, true, 0);
	if (main_ret || parallel_ret || input_ret || dc_ret)
		dev_err_ratelimited(chip->dev,
			"Failed to stop charging: main=%d parallel=%d USB=%d DC=%d\n",
			main_ret, parallel_ret, input_ret, dc_ret);
}

static void pm8150b_reset_taper(struct pm8150b_charger *chip)
{
	chip->taper_active = false;
	chip->taper_step_pending = false;
	chip->taper_entry_fv_uv = 0;
	chip->taper_fcc_ua = 0;
	chip->taper_next_step = 0;
}

static void pm8150b_apply_taper(struct pm8150b_charger *chip,
				const struct pm8150b_policy_snapshot *s,
				struct pm8150b_policy_target *target)
{
	int parallel_fcc_ua;

	chip->taper_step_pending = false;
	if (!s->present) {
		pm8150b_reset_taper(chip);
		return;
	}

	if (chip->taper_active && target->fv_uv > chip->taper_entry_fv_uv) {
		pm8150b_reset_taper(chip);
		return;
	}

	/* Hardware controls single-path CV; software taper only sheds parallel FCC. */
	if (!chip->parallel_enabled && !chip->taper_active)
		return;
	if (s->phase == PM8150B_TAPER_CHARGE) {
		if (!chip->taper_active) {
			chip->taper_active = true;
			chip->taper_entry_fv_uv = target->fv_uv;
			chip->taper_fcc_ua = chip->profile_fcc_ua;
			chip->taper_next_step = jiffies;
		}
		if (chip->parallel_enabled &&
		    time_after_eq(jiffies, chip->taper_next_step)) {
			chip->taper_fcc_ua = max(chip->taper_fcc_ua -
						    PM8150B_TAPER_STEP_UA, 0);
			chip->taper_next_step = jiffies +
				msecs_to_jiffies(PM8150B_TAPER_STEP_MS);
		}
	} else if (!chip->taper_active) {
		return;
	} else if (s->phase == PM8150B_FULLON_CHARGE) {
		chip->taper_next_step = 0;
	} else {
		if (!chip->taper_next_step)
			chip->taper_next_step = jiffies +
				msecs_to_jiffies(PM8150B_TAPER_STEP_MS);
		if (time_after_eq(jiffies, chip->taper_next_step)) {
			pm8150b_reset_taper(chip);
			return;
		}
		chip->taper_step_pending = true;
	}

	target->fcc_ua = min(target->fcc_ua,
			     max(chip->taper_fcc_ua, PM8150B_FCC_STEP_UA));
	parallel_fcc_ua = target->fcc_ua * chip->parallel_percent / 100;
	if (s->phase == PM8150B_TAPER_CHARGE)
		chip->taper_step_pending =
			chip->parallel_enabled &&
			parallel_fcc_ua >= PM8150B_PARALLEL_MIN_FCC_UA;
}

static int pm8150b_apply_limits(struct pm8150b_charger *chip,
				const struct pm8150b_policy_snapshot *s,
				const struct pm8150b_policy_target *target,
				bool allow_parallel)
{
	union power_supply_propval val;
	bool usb_input = s->usb_present || chip->typec_online;
	unsigned int settled_icl_raw;
	unsigned int allowance = 0;
	unsigned int otg_cmd = 0;
	int main_fcc_ua, parallel_fcc_ua;
	int settled_icl_ua, settled_voltage_uv;
	int total_fcc_ua, total_icl_ua, fv_uv;
	int ret;

	/* Apply the resolved USB source limit before changing its input voltage. */
	ret = pm8150b_set_usb_icl(chip, s->wireless ? PM8150B_USB_ICL_UNKNOWN_UA :
						    target->input_current_ua,
				  s->usb_present && !s->wireless);
	if (ret)
		return ret;
	if (chip->alphaplus || !usb_input) {
		ret = regmap_read(chip->regmap, PM8150B_DCDC_CMD_OTG, &otg_cmd);
		if (ret)
			return ret;
	}

	/* Leave the switcher frequency under OTG control while sourcing VBUS. */
	if (!(chip->alphaplus && (otg_cmd & PM8150B_OTG_EN))) {
		unsigned int fsw;

		if (s->wireless) {
			fsw = pm8150b_input_fsw(chip->qi_profile.voltage_uv);
		} else if (chip->pd_active) {
			fsw = pm8150b_input_fsw(chip->usb_voltage_max_uv);
			allowance = chip->usb_voltage_max_uv > PM8150B_USB_VOLTAGE_5V_UV ?
				    PM8150B_FORCE_9V : PM8150B_FORCE_5V;
		} else {
			fsw = s->usb_present ? PM8150B_FSW_5V : PM8150B_FSW_REMOVAL;
		}
		ret = regmap_write(chip->regmap, PM8150B_DCDC_FSW_SEL, fsw);
		if (ret)
			return ret;
	}
	ret = regmap_write(chip->regmap, PM8150B_USB_ADAPTER_ALLOW_OVERRIDE,
			   allowance);
	if (ret)
		return ret;
	/* Discharge floating USBIN when neither Sink nor OTG Source is active. */
	ret = regmap_update_bits(chip->regmap, PM8150B_USB_CMD_PULLDOWN,
				 PM8150B_EN_PULLDOWN_USB_IN,
				 usb_input || (otg_cmd & PM8150B_OTG_EN) ?
				 0 : PM8150B_EN_PULLDOWN_USB_IN);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_USBIN_CMD_IL,
				 PM8150B_USBIN_SUSPEND,
				 target->suspend_input || s->wireless ? PM8150B_USBIN_SUSPEND : 0);
	if (ret)
		return ret;
	if (target->disable_charging) {
		ret = pm8150b_set_charging(chip, false);
		if (ret)
			return ret;
	}

	total_fcc_ua = target->fcc_ua;
	total_icl_ua = target->input_current_ua;
	fv_uv = target->fv_uv;

	allow_parallel = allow_parallel && !s->wireless && !target->disable_charging &&
		!target->suspend_input && s->present && s->online &&
		time_after_eq(jiffies, chip->parallel_enable_after) &&
		(s->phase == PM8150B_FULLON_CHARGE ||
		 s->phase == PM8150B_TAPER_CHARGE) &&
		!s->battery_temp_limited &&
		!chip->parallel_uncertain &&
		total_icl_ua > PM8150B_PARALLEL_MIN_TOTAL_ICL_UA;
	if (!allow_parallel)
		goto single;

	if (chip->parallel_enabled) {
		ret = power_supply_get_property(chip->parallel,
						POWER_SUPPLY_PROP_ONLINE, &val);
		if (ret)
			goto parallel_failed;
		if (!val.intval)
			goto single;
		ret = power_supply_get_property(chip->parallel,
						POWER_SUPPLY_PROP_HEALTH, &val);
		if (ret)
			goto parallel_failed;
		if (val.intval == POWER_SUPPLY_HEALTH_OVERHEAT)
			goto single;
	}

	ret = regmap_read(chip->regmap, PM8150B_AICL_ICL_STATUS,
			  &settled_icl_raw);
	if (ret)
		goto parallel_failed;
	settled_icl_ua = settled_icl_raw * PM8150B_USB_ICL_STEP_UA;
	/* Without a settled input there is no power budget to split. */
	if (!settled_icl_ua)
		goto single;
	ret = pm8150b_read_mid_voltage(chip, &settled_voltage_uv);
	if (ret)
		goto parallel_failed;
	if (settled_voltage_uv <= 0)
		goto single;

	/*
	 * SMB1355 shares the MID node with the main path, so the whole input
	 * limit stays on PM8150B and only FCC is split. The settled input
	 * power, derated for converter efficiency, bounds the battery current
	 * the parallel path may take.
	 */
	parallel_fcc_ua = pm8150b_parallel_fcc(total_fcc_ua, settled_icl_ua,
					    total_icl_ua, settled_voltage_uv,
					    fv_uv, chip->parallel_percent);
	if (parallel_fcc_ua < PM8150B_PARALLEL_MIN_FCC_UA)
		goto single;

	main_fcc_ua = total_fcc_ua - parallel_fcc_ua;

	ret = pm8150b_set_fv(chip, fv_uv);
	if (ret)
		goto parallel_failed;
	if (!chip->parallel_enabled || fv_uv != chip->parallel_fv_uv) {
		/*
		 * Bias the parallel float voltage above the main path so the
		 * main charger, not SMB1355, decides when CV starts.
		 */
		ret = pm8150b_parallel_set(chip,
					   POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
					   fv_uv + PM8150B_PARALLEL_FV_DELTA_UV);
		if (ret)
			goto parallel_failed;
		chip->parallel_fv_uv = fv_uv;
	}

	/*
	 * Lower the shrinking side first so the combined FCC never exceeds the
	 * total: main FCC before a growing parallel share, parallel FCC before
	 * a growing main share.
	 */
	if (!chip->parallel_enabled ||
	    parallel_fcc_ua > chip->parallel_fcc_ua) {
		ret = pm8150b_set_fcc(chip, main_fcc_ua);
		if (ret)
			goto parallel_failed;
		ret = pm8150b_parallel_set(chip,
					   POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
					   parallel_fcc_ua);
		if (ret)
			goto parallel_failed;
	} else {
		ret = pm8150b_parallel_set(chip,
					   POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
					   parallel_fcc_ua);
		if (ret)
			goto parallel_failed;
		ret = pm8150b_set_fcc(chip, main_fcc_ua);
		if (ret)
			goto parallel_failed;
	}
	ret = pm8150b_set_usb_icl(chip, total_icl_ua, true);
	if (ret)
		goto parallel_failed;
	/* Renew the secondary watchdog lease after programming charge limits. */
	ret = pm8150b_parallel_set(chip, POWER_SUPPLY_PROP_ONLINE, 1);
	if (ret)
		goto parallel_failed;
	/* The fuel gauge needs the override only while both chargers are active. */
	ret = pm8150b_set_esr_fcc_control(chip, true);
	if (ret)
		goto parallel_failed;

	chip->parallel_enabled = true;
	chip->parallel_fcc_ua = parallel_fcc_ua;
	chip->policy_fcc_ua = total_fcc_ua;
	return pm8150b_set_charging(chip, true);

parallel_failed:
	dev_warn_ratelimited(chip->dev, "Parallel path failed: %d\n",
		 ret);
	chip->parallel_uncertain = true;

single:
	/* Full main FCC is allowed only after confirming the secondary gate. */
	ret = pm8150b_disable_parallel(chip);
	if (ret)
		return ret;
	ret = pm8150b_set_fcc(chip, total_fcc_ua);
	if (ret)
		return ret;
	ret = pm8150b_set_fv(chip, fv_uv);
	if (ret)
		return ret;
	if (s->wireless) {
		ret = pm8150b_set_dc_input(chip, target->suspend_input, total_icl_ua);
		if (ret)
			return ret;
	}
	chip->policy_fcc_ua = total_fcc_ua;
	/* Program limits before reopening the charging gate. */
	return pm8150b_set_charging(chip, !target->disable_charging);
}

static int pm8150b_read_wireless_input(struct pm8150b_charger *chip,
				      struct pm8150b_policy_snapshot *s)
{
	struct idtp9222_profile profile;
	unsigned int status;
	int online, ret;
	bool disable, hot, present;

	ret = regmap_read(chip->regmap, PM8150B_DC_INT_RT_STS, &status);
	if (ret)
		return ret;
	present = status & PM8150B_DC_PLUGIN;

	disable = s->usb_present ||
		  chip->charge_behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	hot = !disable && present &&
	      s->battery_temp_decic >= PM8150B_WIRELESS_HOT_DECIC;
	if (hot) {
		if (!chip->wireless_ept_after || time_after_eq(jiffies, chip->wireless_ept_after)) {
			ret = idtp9222_end_overheat(chip->receiver);
			if (ret)
				dev_warn_ratelimited(chip->dev,
						     "Failed to send Qi overheat notification: %d\n",
						     ret);
			chip->wireless_ept_after = jiffies +
				msecs_to_jiffies(PM8150B_WIRELESS_EPT_RETRY_MS);
		}
	} else {
		chip->wireless_ept_after = 0;
	}

	if (disable || hot || !present) {
		ret = pm8150b_set_dc_input(chip, disable || hot, PM8150B_DC_ICL_MIN_UA);
		if (ret)
			return ret;
		chip->qi_profile.current_ua = 0;
		chip->wireless_reported_full = false;
	}
	ret = idtp9222_set_disabled(chip->receiver, disable);
	if (ret || disable || hot)
		return ret;
	if (status == PM8150B_DC_REVERSE_VOLTAGE &&
	    idtp9222_reverse_voltage(chip->receiver))
		return regmap_set_bits(chip->regmap, PM8150B_DCIN_CMD_IL,
				       PM8150B_DCIN_EN_OVERRIDE);
	if (!present)
		return 0;

	ret = pm8150b_dc_online(chip, &online);
	if (ret)
		return ret;

	if (online && !chip->qi_profile.current_ua) {
		ret = idtp9222_configure(chip->receiver, &profile);
		/* The Qi field can disappear before the DCIN status catches up. */
		if (ret && ret != -ENXIO)
			return ret;
		if (!ret)
			chip->qi_profile = profile;
	}
	if (s->battery_soc_raw < PM8150B_WIRELESS_CS100_SOC) {
		chip->wireless_reported_full = false;
	} else if (online && chip->qi_profile.current_ua &&
		   !chip->wireless_reported_full) {
		ret = idtp9222_report_full(chip->receiver);
		if (!ret)
			chip->wireless_reported_full = true;
	}

	s->present = true;
	s->wireless = true;
	s->online = online;
	s->dc_vashdn = status & PM8150B_DC_VASHDN;
	s->source_current_max_ua = chip->qi_profile.current_ua ?: PM8150B_DC_ICL_MIN_UA;
	if (s->battery_soc_raw == U8_MAX)
		s->source_current_max_ua = min(s->source_current_max_ua,
					      PM8150B_WIRELESS_FULL_ICL_UA);
	return 0;
}

static int pm8150b_read_charge_phase(struct pm8150b_charger *chip, int *phase)
{
	unsigned int status;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_CHGR_STATUS_1, &status);
	if (!ret)
		*phase = status & PM8150B_CHGR_STATUS_MASK;

	return ret;
}

static int pm8150b_read_policy_snapshot(struct pm8150b_charger *chip,
					struct pm8150b_policy_snapshot *s)
{
	unsigned int status7, status2, batif, die_temp;
	int online, present, ret;

	memset(s, 0, sizeof(*s));
	ret = pm8150b_usb_present(chip, &present);
	if (ret)
		return ret;
	s->usb_present = present;
	s->present = present;
	ret = pm8150b_usb_online(chip, &online);
	if (ret)
		return ret;
	s->online = online;
	ret = pm8150b_usb_source(chip, &s->usb_type,
				 &s->source_current_max_ua);
	if (ret)
		return ret;
	ret = pm8150b_fg_read_temp(chip, &s->battery_raw_temp_decic);
	if (ret)
		return ret;
	ret = pm8150b_read_charge_phase(chip, &s->phase);
	if (ret)
		return ret;
	s->battery_temp_decic = pm8150b_fg_compensate_temp(chip, s->battery_raw_temp_decic,
						s->phase >= PM8150B_TRICKLE_CHARGE &&
						s->phase <= PM8150B_TAPER_CHARGE);
	ret = pm8150b_fg_voltage(chip, &s->battery_voltage_uv);
	if (ret)
		return ret;
	ret = pm8150b_fg_capacity(chip, &s->battery_capacity, &s->battery_soc_raw);
	if (ret)
		return ret;
	if (chip->receiver) {
		ret = pm8150b_read_wireless_input(chip, s);
		if (ret)
			return ret;
	}
	if (chip->board_thermal && s->present) {
		bool wired = !s->wireless &&
			     (s->usb_type == POWER_SUPPLY_USB_TYPE_DCP ||
			     s->usb_type == POWER_SUPPLY_USB_TYPE_CDP ||
			     s->usb_type == POWER_SUPPLY_USB_TYPE_PD);

		ret = pm8150b_read_board_temperature(chip, wired, &s->board_temperature_mc);
		if (ret)
			return ret;
	}

	s->aicl_max_reached = chip->aicl_max_reached;

	ret = regmap_read(chip->regmap, PM8150B_CHGR_STATUS_7, &status7);
	if (ret)
		return ret;
	s->battery_temp_limited = status7 &
		(PM8150B_BAT_TEMP_TOO_HOT | PM8150B_BAT_TEMP_TOO_COLD);
	ret = regmap_read(chip->regmap, PM8150B_CHGR_STATUS_2, &status2);
	if (ret)
		return ret;
	s->battery_overvoltage = status2 & PM8150B_CHGR_BAT_OV;
	ret = regmap_read(chip->regmap, PM8150B_BATIF_INT_RT_STS, &batif);
	if (ret)
		return ret;
	s->battery_missing = batif & (PM8150B_BAT_TERMINAL_MISSING |
				     PM8150B_BAT_THERM_MISSING);
	if (chip->hw_die_temp_mitigation) {
		ret = regmap_read(chip->regmap, PM8150B_MISC_DIE_TEMP_STATUS,
				  &die_temp);
		if (ret)
			return ret;
		s->die_temp_rst = die_temp & PM8150B_DIE_TEMP_RST_BIT;
	}

	return 0;
}

static void pm8150b_calculate_policy(struct pm8150b_charger *chip,
				     const struct pm8150b_policy_snapshot *s,
				     struct pm8150b_policy_target *target)
{
	int batvolt_threshold_ua;

	target->disable_charging = false;
	/*
	 * Match downstream smb5 behavior when unplugged: keep USBIN_SUSPEND=0,
	 * CHGR_ENABLE=1, and a 100 mA standby ICL rather than asserting
	 * USBIN_SUSPEND and turning off the charging gate on battery discharge.
	 */
	target->suspend_input = s->present && !s->wireless && !chip->typec_online;
	chip->temp_zone = pm8150b_next_temp_zone(chip->temp_zone,
						 s->battery_temp_decic);
	target->fcc_ua = chip->profile_fcc_ua;
	target->fv_uv = chip->profile_fv_uv;

	switch (chip->temp_zone) {
	case PM8150B_TEMP_COLD:
	case PM8150B_TEMP_HOT:
		target->disable_charging = true;
		break;
	case PM8150B_TEMP_COOL:
		target->fcc_ua = min(target->fcc_ua,
				     s->battery_voltage_uv >= 4000000 ? 500000 :
				     chip->charge_full_design_uah * 30 / 100);
		break;
	case PM8150B_TEMP_WARM:
		target->fcc_ua = min(target->fcc_ua,
				     chip->charge_full_design_uah / 2);
		target->fv_uv = min(target->fv_uv, 4000000);
		break;
	case PM8150B_TEMP_NORMAL:
		break;
	}
	if (target->suspend_input || s->battery_temp_limited ||
	    s->battery_missing || s->battery_overvoltage)
		target->disable_charging = true;
	if (s->wireless && !chip->qi_profile.current_ua)
		target->disable_charging = true;

	if (s->battery_temp_decic >= 0 && s->battery_temp_decic < 150)
		target->fcc_ua = min(target->fcc_ua,
				     s->battery_voltage_uv >= 4000000 ? 1000000 :
				     chip->charge_full_design_uah / 2);
	if (chip->board_thermal) {
		int board_fcc_ua;

		if (!s->present) {
			chip->board_thermal_level = 0;
		} else {
			board_fcc_ua = pm8150b_board_fcc(chip->board_thermal,
							 &chip->board_thermal_level,
							 s->board_temperature_mc);
			if (board_fcc_ua)
				target->fcc_ua = min(target->fcc_ua, board_fcc_ua);
		}
	}
	if (chip->bvp_next_step &&
	    time_after_eq(jiffies, chip->bvp_next_step)) {
		batvolt_threshold_ua = chip->charge_full_design_uah *
			(s->phase == PM8150B_TAPER_CHARGE ?
			 PM8150B_BATVOLT_CV_IBAT_PERCENT :
			 PM8150B_BATVOLT_IBAT_PERCENT) / 100;
		if (s->battery_voltage_uv <= PM8150B_BATVOLT_LIMIT_UV) {
			if (chip->bvp_fcc_ua &&
			    s->battery_voltage_uv <= PM8150B_BATVOLT_CLEAR_UV)
				chip->bvp_fcc_ua = 0;
		} else if (chip->policy_fcc_ua > batvolt_threshold_ua) {
			chip->bvp_fcc_ua = rounddown(chip->policy_fcc_ua -
						     PM8150B_POLICY_FCC_STEP_UA,
						     PM8150B_POLICY_FCC_STEP_UA);
		}
		chip->bvp_next_step = jiffies +
			msecs_to_jiffies(PM8150B_POLICY_NORMAL_MS);
	}
	if (chip->bvp_fcc_ua)
		target->fcc_ua = min(target->fcc_ua, chip->bvp_fcc_ua);

	if (!s->present) {
		target->input_current_ua = PM8150B_USB_ICL_UNKNOWN_UA;
	} else {
		target->input_current_ua = s->source_current_max_ua;
		if (!s->wireless && s->usb_type == POWER_SUPPLY_USB_TYPE_SDP &&
		    pm8150b_use_gadget_limit(chip->typec_online, chip->typec_current_max_ua)) {
			int gadget_limit = chip->gadget_current_limit_ua;

			/* USB 2.0 SDP is limited to 100 mA until configuration completes. */
			if (!chip->gadget_current_limit_valid)
				gadget_limit = PM8150B_USB_ICL_SDP_INITIAL_UA;
			target->input_current_ua = min(target->input_current_ua, gadget_limit);
		}
		target->input_current_ua = clamp(target->input_current_ua, 0,
						 PM8150B_USB_ICL_FAST_5V_UA);
		target->input_current_ua = rounddown(target->input_current_ua,
						     PM8150B_USB_ICL_STEP_UA);
		if (!s->wireless && s->aicl_max_reached)
			target->input_current_ua = min(target->input_current_ua,
						     PM8150B_USB_ICL_UNKNOWN_UA);
		if (s->die_temp_rst)
			target->input_current_ua = min(target->input_current_ua,
						     PM8150B_DIE_TEMP_ICL_LIMIT_UA);
		if (target->input_current_ua < PM8150B_USB_ICL_UNKNOWN_UA) {
			target->suspend_input = true;
			target->disable_charging = true;
		}
	}

	if (chip->charge_end_threshold >= 100) {
		chip->charge_limit_inhibited = false;
	} else {
		int resume_soc = chip->charge_start_threshold > 0 ?
			chip->charge_start_threshold :
			chip->charge_end_threshold - 1;

		if (s->battery_capacity >= chip->charge_end_threshold)
			chip->charge_limit_inhibited = true;
		else if (chip->charge_limit_inhibited &&
			 s->battery_capacity <= resume_soc)
			chip->charge_limit_inhibited = false;
	}

	switch (chip->charge_behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		target->disable_charging = true;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		target->suspend_input = true;
		target->disable_charging = true;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
	default:
		if (chip->charge_limit_inhibited)
			target->disable_charging = true;
		break;
	}

	pm8150b_apply_taper(chip, s, target);
}

static void pm8150b_limit_dc_current(struct pm8150b_charger *chip,
				     const struct pm8150b_policy_snapshot *s,
				     struct pm8150b_policy_target *target)
{
	if (!s->wireless || target->suspend_input) {
		chip->dc_icl_ua = 0;
		chip->dc_icl_next_step = 0;
		chip->dcin_uv_count = 0;
		chip->dcin_uv_last = 0;
		return;
	}

	if (!chip->dc_icl_ua)
		return;
	if (time_after_eq(jiffies, chip->dc_icl_next_step)) {
		chip->dc_icl_ua += PM8150B_DC_ICL_STEP_UA;
		if (chip->dc_icl_ua >= s->source_current_max_ua) {
			chip->dc_icl_ua = 0;
			chip->dc_icl_next_step = 0;
			return;
		}
		chip->dc_icl_next_step = jiffies + msecs_to_jiffies(PM8150B_DC_ICL_RETRY_MS);
	}

	target->input_current_ua = min(target->input_current_ua, chip->dc_icl_ua);
}

static int pm8150b_wireless_recover(struct pm8150b_charger *chip,
				   const struct pm8150b_policy_snapshot *s)
{
	int ret;

	if (!s->wireless) {
		chip->dc_recover_after = 0;
		return 0;
	}
	if (!chip->dc_recover_after || time_before(jiffies, chip->dc_recover_after))
		return 0;

	chip->dc_recover_after = 0;
	if (s->online || !s->dc_vashdn || s->phase != PM8150B_PAUSE_CHARGE)
		return 0;

	ret = idtp9222_restart(chip->receiver);
	if (!ret) {
		chip->qi_profile.current_ua = 0;
		chip->wireless_reported_full = false;
	}

	return ret;
}

static int pm8150b_sync_typec_supply(struct pm8150b_charger *chip);

static void pm8150b_termination_alarm(struct alarm *alarm, ktime_t now)
{
	struct pm8150b_charger *chip = container_of(alarm, struct pm8150b_charger,
						   termination_alarm);

	WRITE_ONCE(chip->termination_pending, true);
	__pm_stay_awake(chip->termination_ws);
	mod_delayed_work(system_dfl_wq, &chip->policy_work, 0);
}

static void pm8150b_update_termination(struct pm8150b_charger *chip,
				       const struct pm8150b_policy_snapshot *s,
				       struct pm8150b_policy_target *target)
{
	int override = READ_ONCE(chip->fg_soc_override);
	int capacity = override >= 0 ? override : s->battery_capacity;
	ktime_t now;
	int vmax = chip->voltage_max_design_uv;
	int upper_limit, delay;

	WRITE_ONCE(chip->termination_pending, false);
	now = ktime_get_boottime();

	if (!s->present || capacity < 100) {
		if (chip->termination_deadline)
			alarm_cancel(&chip->termination_alarm);
		chip->termination_deadline = 0;
		chip->termination_blocked = false;
		return;
	}

	if (!chip->termination_deadline && s->phase == PM8150B_TERMINATE_CHARGE) {
		chip->termination_deadline = ktime_add_ms(now, PM8150B_TERM_ENTRY_SECS * 1000);
		alarm_start_timer(&chip->termination_alarm, chip->termination_deadline, false);
	}

	if (chip->termination_deadline && now >= chip->termination_deadline) {
		upper_limit = vmax + ((s->phase == PM8150B_FULLON_CHARGE ||
				       s->phase == PM8150B_TAPER_CHARGE) ? 20000 : 10000);
		if (s->battery_voltage_uv < vmax - 50000)
			chip->termination_blocked = false;
		else if (s->battery_voltage_uv >= upper_limit)
			chip->termination_blocked = true;

		delay = chip->termination_blocked ? PM8150B_TERM_EXIT_SECS :
						   PM8150B_TERM_ENTRY_SECS;
		chip->termination_deadline = ktime_add_ms(now, delay * 1000);
		alarm_start_timer(&chip->termination_alarm, chip->termination_deadline, false);
	}

	if (chip->termination_blocked)
		target->suspend_input = true;
}

static int pm8150b_update_input(struct pm8150b_charger *chip)
{
	struct pm8150b_policy_snapshot s;
	struct pm8150b_policy_target target;
	int ret;

	ret = pm8150b_sync_typec_supply(chip);
	if (ret)
		return ret;
	ret = pm8150b_read_policy_snapshot(chip, &s);
	if (ret)
		return ret;
	if (s.usb_present != chip->input_present) {
		chip->input_present = s.usb_present;
		chip->applied_icl_ua = -1;
		chip->gadget_current_limit_ua = -1;
		chip->gadget_current_limit_valid = false;
		chip->parallel_enable_after = s.usb_present ?
			jiffies + msecs_to_jiffies(PM8150B_PARALLEL_ENABLE_DELAY_MS) : 0;
		pm8150b_reset_taper(chip);
	}
	if (s.wireless != chip->wireless_present) {
		chip->wireless_present = s.wireless;
		pm8150b_reset_taper(chip);
	}
	if (s.present && !chip->bvp_next_step) {
		chip->bvp_next_step = jiffies;
	} else if (!s.present) {
		chip->bvp_next_step = 0;
		chip->bvp_fcc_ua = 0;
	}
	chip->charge_phase = s.phase;
	ret = pm8150b_fg_update_rslow(chip, s.battery_raw_temp_decic);
	if (ret)
		dev_err_ratelimited(chip->dev, "Failed to update FG Rslow coefficients: %d\n", ret);
	ret = pm8150b_fg_update_cutoff_ki(chip, &s);
	if (ret)
		dev_err_ratelimited(chip->dev, "Failed to update FG cutoff coefficient: %d\n",
				    ret);
	ret = pm8150b_fg_set_smb_measure(chip,
					 s.present &&
					 s.phase != PM8150B_TERMINATE_CHARGE);
	if (ret)
		return ret;
	pm8150b_calculate_policy(chip, &s, &target);
	if (chip->alphaplus) {
		ret = pm8150b_fg_update_full_soc(chip, &s);
		if (ret)
			dev_err_ratelimited(chip->dev, "Failed to update FG full SOC: %d\n", ret);
		pm8150b_update_termination(chip, &s, &target);
	}
	pm8150b_limit_dc_current(chip, &s, &target);

	if (!s.usb_present) {
		chip->gadget_current_limit_ua = -1;
		chip->gadget_current_limit_valid = false;
		pm8150b_reset_aicl_state(chip);
		/* Fall back to the BC1.2 unknown-charger limit until APSD runs. */
		if (!s.wireless)
			target.input_current_ua = PM8150B_USB_ICL_UNKNOWN_UA;
	}
	if (s.usb_type != POWER_SUPPLY_USB_TYPE_PD)
		chip->usb_voltage_max_uv = PM8150B_USB_VOLTAGE_5V_UV;

	ret = pm8150b_apply_limits(chip, &s, &target, true);
	if (!ret)
		ret = pm8150b_wireless_recover(chip, &s);
	if (!ret && !chip->shutting_down)
		pm8150b_fg_update_learning(chip, &s, &target);

	return ret;
}

static void pm8150b_run_policy(struct pm8150b_charger *chip)
{
	unsigned long delay_ms = PM8150B_POLICY_NORMAL_MS;
	int present = 0, ret;

	lockdep_assert_held(&chip->usb_lock);

	ret = pm8150b_update_input(chip);
	if (ret) {
		chip->fg_learn_base_uah = 0;
		pm8150b_stop_charging(chip);
	}
	if (chip->taper_step_pending) {
		if (time_after_eq(jiffies, chip->taper_next_step))
			delay_ms = 0;
		else
			delay_ms = jiffies_to_msecs(chip->taper_next_step -
						   jiffies);
	}
	if (chip->input_present &&
	    time_before(jiffies, chip->parallel_enable_after))
		delay_ms = min_t(unsigned long, delay_ms,
				 jiffies_to_msecs(chip->parallel_enable_after -
						   jiffies));
	if (chip->bvp_next_step) {
		if (time_after_eq(jiffies, chip->bvp_next_step))
			delay_ms = 0;
		else
			delay_ms = min_t(unsigned long, delay_ms,
					 jiffies_to_msecs(chip->bvp_next_step -
							   jiffies));
	}
	if (chip->dc_icl_next_step) {
		if (time_after_eq(jiffies, chip->dc_icl_next_step))
			delay_ms = 0;
		else
			delay_ms = min_t(unsigned long, delay_ms,
					 jiffies_to_msecs(chip->dc_icl_next_step - jiffies));
	}
	if (chip->dc_recover_after && time_before(jiffies, chip->dc_recover_after))
		delay_ms = min_t(unsigned long, delay_ms,
				 jiffies_to_msecs(chip->dc_recover_after - jiffies));
	if (chip->wireless_ept_after && time_before(jiffies, chip->wireless_ept_after))
		delay_ms = min_t(unsigned long, delay_ms,
				 jiffies_to_msecs(chip->wireless_ept_after - jiffies));
	if (ret) {
		delay_ms = PM8150B_POLICY_NORMAL_MS;
		dev_err_ratelimited(chip->dev, "Failed to update charging policy: %d\n", ret);
	}
	present = chip->input_present || chip->wireless_present || chip->wireless_ept_after;

	if (READ_ONCE(chip->termination_pending))
		delay_ms = 0;

	power_supply_changed(chip->usb);
	if (chip->wireless)
		power_supply_changed(chip->wireless);
	power_supply_changed(chip->battery);
	if (!READ_ONCE(chip->shutting_down) &&
	    (ret || present || READ_ONCE(chip->termination_pending)))
		mod_delayed_work(system_dfl_wq, &chip->policy_work,
				 msecs_to_jiffies(delay_ms));
	if (!READ_ONCE(chip->termination_pending))
		__pm_relax(chip->termination_ws);
}

static void pm8150b_policy_work(struct work_struct *work)
{
	struct pm8150b_charger *chip =
		container_of(work, struct pm8150b_charger, policy_work.work);

	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down && !chip->suspended)
		pm8150b_run_policy(chip);
	mutex_unlock(&chip->usb_lock);
}

static int pm8150b_init_protocols(struct pm8150b_charger *chip)
{
	unsigned int aicl_mask = PM8150B_SUSPEND_ON_COLLAPSE |
		PM8150B_AICL_PERIODIC_RERUN | PM8150B_AICL_ADC_ENABLE |
		PM8150B_AICL_ENABLE;
	unsigned int aicl_value = PM8150B_SUSPEND_ON_COLLAPSE |
		PM8150B_AICL_PERIODIC_RERUN | PM8150B_AICL_ENABLE;
	int ret;

	ret = regmap_update_bits(chip->regmap, PM8150B_USB_AICL_OPTIONS,
				 aicl_mask, aicl_value);
	if (ret)
		return ret;
	ret = regmap_write(chip->regmap, PM8150B_AICL_RERUN_TIME_CFG,
			   PM8150B_AICL_RERUN_12S);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_USB_OPTIONS_1_CFG,
				 PM8150B_HVDCP_MASK, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_USB_OPTIONS_2_CFG,
				 PM8150B_DCD_TIMEOUT_SEL |
				 PM8150B_FLOAT_OPTIONS_MASK, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_TYPE_C_CFG,
				 PM8150B_BC1P2_START_ON_CC, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_USB_LOAD_CFG,
				 PM8150B_USB_LOAD_TIMING_MASK, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_CHGR_FAST_SAFETY_TIMER,
				 PM8150B_FAST_SAFETY_TIMER_MASK,
				 PM8150B_FAST_SAFETY_768_MIN);
	if (ret)
		return ret;
	ret = regmap_write(chip->regmap,
			   PM8150B_USB_ADAPTER_ALLOW_OVERRIDE, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_SMB_CFG,
				 PM8150B_SMB_EN_SEL, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_SMB_EN_CMD,
				 PM8150B_EN_STAT_CMD |
				 PM8150B_SMB_EN_OVERRIDE_VALUE |
				 PM8150B_SMB_EN_OVERRIDE,
				 PM8150B_EN_STAT_CMD);
	if (ret)
		return ret;
	return regmap_write(chip->regmap, PM8150B_USB_ADAPTER_ALLOW_CFG,
			    PM8150B_ALLOW_5V_OR_9V);
}

static bool pm8150b_is_pd_type(int type)
{
	return type == POWER_SUPPLY_USB_TYPE_PD ||
	       type == POWER_SUPPLY_USB_TYPE_PD_DRP ||
	       type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
	       type == POWER_SUPPLY_USB_TYPE_PD_SPR_AVS ||
	       type == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS;
}

static int pm8150b_read_typec_supply(struct pm8150b_charger *chip,
				    struct power_supply *psy)
{
	union power_supply_propval online, type, voltage, current_max;
	int current_ua, ret;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE,
					&online);
	if (ret)
		return ret;
	if (!online.intval) {
		chip->typec_online = false;
		chip->pd_active = false;
		chip->typec_current_max_ua = 0;
		chip->usb_voltage_max_uv = PM8150B_USB_VOLTAGE_5V_UV;
		return 0;
	}

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE, &type);
	if (ret)
		return ret;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_NOW,
					&current_max);
	if (ret)
		return ret;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					&voltage);
	if (ret)
		return ret;

	current_ua = clamp(current_max.intval, 0,
			   PM8150B_USB_ICL_FAST_5V_UA);
	if (voltage.intval > PM8150B_USB_VOLTAGE_5V_UV)
		current_ua = min(current_ua, PM8150B_USB_ICL_FAST_9V_UA);
	/* Resolve BC1.2 and gadget limits before applying this TCPM snapshot. */
	chip->typec_online = true;
	chip->typec_current_max_ua = current_ua;
	chip->pd_active = pm8150b_is_pd_type(type.intval);
	if (chip->pd_active) {
		if (voltage.intval != PM8150B_USB_VOLTAGE_5V_UV &&
		    voltage.intval != PM8150B_USB_VOLTAGE_9V_UV)
			return -ERANGE;
		chip->usb_voltage_max_uv = voltage.intval;
	} else {
		chip->usb_voltage_max_uv = PM8150B_USB_VOLTAGE_5V_UV;
	}
	return 0;
}

static int pm8150b_typec_notifier(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	struct pm8150b_charger *chip = container_of(nb, struct pm8150b_charger, psy_nb);
	struct power_supply *psy = data;

	if (event != PSY_EVENT_PROP_CHANGED || !psy->dev.parent ||
	    dev_fwnode(psy->dev.parent) != chip->typec_fwnode)
		return NOTIFY_DONE;
	/* The worker owns hardware writes and reads a fresh TCPM snapshot. */
	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down && !chip->suspended)
		mod_delayed_work(system_dfl_wq, &chip->policy_work, 0);
	mutex_unlock(&chip->usb_lock);
	return NOTIFY_OK;
}

static void pm8150b_unregister_typec_notifier(void *data)
{
	struct pm8150b_charger *chip = data;

	mutex_lock(&chip->usb_lock);
	chip->shutting_down = true;
	mutex_unlock(&chip->usb_lock);
	power_supply_unreg_notifier(&chip->psy_nb);
	cancel_delayed_work_sync(&chip->policy_work);
}

static void pm8150b_put_typec_fwnode(void *data)
{
	fwnode_handle_put(data);
}

static int pm8150b_sync_typec_supply(struct pm8150b_charger *chip)
{
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_reference(dev_fwnode(chip->dev),
					    "qcom,usb-c-port");
	if (IS_ERR(psy))
		return PTR_ERR(psy);
	if (!psy) {
		/* Type-C may probe after the charger because DWC3 consumes usb. */
		chip->typec_online = false;
		chip->pd_active = false;
		chip->typec_current_max_ua = 0;
		return 0;
	}

	ret = pm8150b_read_typec_supply(chip, psy);
	power_supply_put(psy);

	return ret;
}

static int pm8150b_battery_status(struct pm8150b_charger *chip, int *status)
{
	unsigned int val;
	int online, ret;

	ret = pm8150b_usb_online(chip, &online);
	if (ret)
		return ret;
	if (!online && chip->receiver) {
		ret = pm8150b_dc_online(chip, &online);
		if (ret)
			return ret;
	}
	ret = regmap_read(chip->regmap, PM8150B_CHGR_STATUS_1, &val);
	if (ret)
		return ret;
	val &= PM8150B_CHGR_STATUS_MASK;

	if (!online) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	switch (val) {
	case PM8150B_TRICKLE_CHARGE:
	case PM8150B_PRE_CHARGE:
	case PM8150B_FULLON_CHARGE:
	case PM8150B_TAPER_CHARGE:
		*status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case PM8150B_TERMINATE_CHARGE:
	case PM8150B_INHIBIT_CHARGE:
		*status = READ_ONCE(chip->charge_behaviour) ==
			  POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE ||
			  READ_ONCE(chip->charge_limit_inhibited) ?
			    POWER_SUPPLY_STATUS_NOT_CHARGING : POWER_SUPPLY_STATUS_FULL;
		break;
	case PM8150B_PAUSE_CHARGE:
	case PM8150B_DISABLE_CHARGE:
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}

	return 0;
}

static int pm8150b_battery_health(struct pm8150b_charger *chip, int *health)
{
	enum pm8150b_temp_zone zone;
	unsigned int val;
	int voltage, ret;

	ret = regmap_read(chip->regmap, PM8150B_CHGR_STATUS_2, &val);
	if (ret)
		return ret;
	if (val & PM8150B_CHGR_BAT_OV) {
		ret = pm8150b_fg_voltage(chip, &voltage);
		if (ret)
			return ret;
		if (voltage >= chip->constant_charge_voltage_max_uv + 40000) {
			*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
			return 0;
		}
	}

	ret = regmap_read(chip->regmap, PM8150B_CHGR_STATUS_7, &val);
	if (ret)
		return ret;
	if (val & PM8150B_BAT_TEMP_TOO_COLD) {
		*health = POWER_SUPPLY_HEALTH_COLD;
	} else if (val & PM8150B_BAT_TEMP_TOO_HOT) {
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	} else {
		zone = READ_ONCE(chip->temp_zone);
		switch (zone) {
		case PM8150B_TEMP_COLD:
			*health = POWER_SUPPLY_HEALTH_COLD;
			break;
		case PM8150B_TEMP_COOL:
			*health = POWER_SUPPLY_HEALTH_COOL;
			break;
		case PM8150B_TEMP_WARM:
			*health = POWER_SUPPLY_HEALTH_WARM;
			break;
		case PM8150B_TEMP_HOT:
			*health = POWER_SUPPLY_HEALTH_OVERHEAT;
			break;
		case PM8150B_TEMP_NORMAL:
			*health = POWER_SUPPLY_HEALTH_GOOD;
			break;
		}
	}

	return 0;
}

static enum power_supply_property pm8150b_battery_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
};

static int pm8150b_battery_get_property(struct power_supply *psy,
					enum power_supply_property psp,
					union power_supply_propval *val)
{
	struct pm8150b_charger *chip = power_supply_get_drvdata(psy);
	unsigned int reg;
	int full, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return pm8150b_battery_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = regmap_read(chip->regmap, PM8150B_CHGR_STATUS_1, &reg);
		if (ret)
			return ret;
		switch (reg & PM8150B_CHGR_STATUS_MASK) {
		case PM8150B_TRICKLE_CHARGE:
		case PM8150B_PRE_CHARGE:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case PM8150B_FULLON_CHARGE:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case PM8150B_TAPER_CHARGE:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
		}
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		return pm8150b_battery_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(chip->regmap, PM8150B_BATIF_INT_RT_STS, &reg);
		if (!ret)
			val->intval = !(reg & (PM8150B_BAT_TERMINAL_MISSING |
						 PM8150B_BAT_THERM_MISSING));
		return ret;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		if (!chip->battery_model)
			return -ENODATA;
		val->strval = chip->battery_model;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = chip->technology;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		return pm8150b_fg_reported_capacity(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return pm8150b_fg_voltage(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return pm8150b_fg_current(chip, &val->intval);
	case POWER_SUPPLY_PROP_POWER_NOW:
		return pm8150b_fg_power(chip, &val->intval);
	case POWER_SUPPLY_PROP_TEMP: {
		int status, temp;

		ret = pm8150b_fg_read_temp(chip, &temp);
		if (ret)
			return ret;
		status = POWER_SUPPLY_STATUS_UNKNOWN;
		if (chip->alphaplus)
			pm8150b_battery_status(chip, &status);
		val->intval = pm8150b_fg_compensate_temp(chip, temp,
						       status == POWER_SUPPLY_STATUS_CHARGING);
		return 0;
	}
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return pm8150b_fg_charge_counter(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_ENERGY_NOW:
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		full = READ_ONCE(chip->charge_full_uah);
		if (!full)
			return -ENODATA;
		if (psp == POWER_SUPPLY_PROP_ENERGY_NOW ||
		    psp == POWER_SUPPLY_PROP_ENERGY_FULL) {
			if (chip->energy_full_design_uwh <= 0)
				return -ENODATA;
			full = DIV_ROUND_CLOSEST_ULL((u64)full * chip->energy_full_design_uwh,
						     chip->charge_full_design_uah);
		}
		if (psp == POWER_SUPPLY_PROP_CHARGE_NOW ||
		    psp == POWER_SUPPLY_PROP_ENERGY_NOW) {
			int capacity;

			ret = pm8150b_fg_reported_capacity(chip, &capacity);
			if (ret)
				return ret;
			val->intval = DIV_ROUND_CLOSEST_ULL((u64)capacity * full, 100);
			return 0;
		}
		val->intval = full;
		return 0;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		val->intval = chip->energy_full_design_uwh;
		return val->intval > 0 ? 0 : -ENODATA;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		if (chip->cycle_count < 0)
			return chip->cycle_count;
		val->intval = chip->cycle_count;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = chip->charge_full_design_uah;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = chip->voltage_max_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = regmap_read(chip->regmap, PM8150B_CHGR_FCC_CFG, &reg);
		if (!ret)
			val->intval = reg * PM8150B_FCC_STEP_UA;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = regmap_read(chip->regmap, PM8150B_CHGR_FV_CFG, &reg);
		if (!ret)
			val->intval = PM8150B_FV_MIN_UV + reg * PM8150B_FV_STEP_UV;
		return ret;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		val->intval = READ_ONCE(chip->policy_fcc_ua);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX:
		val->intval = chip->constant_charge_current_max_ua;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = READ_ONCE(chip->charge_start_threshold);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = READ_ONCE(chip->charge_end_threshold);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = READ_ONCE(chip->charge_behaviour);
		return 0;
	default:
		return -EINVAL;
	}
}

static int pm8150b_battery_set_property(struct power_supply *psy,
					enum power_supply_property psp,
					const union power_supply_propval *val)
{
	struct pm8150b_charger *chip = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&chip->usb_lock);
	if (chip->shutting_down) {
		mutex_unlock(&chip->usb_lock);
		return -ESHUTDOWN;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval >= 100 ||
		    val->intval >= chip->charge_end_threshold) {
			ret = -EINVAL;
			break;
		}
		WRITE_ONCE(chip->charge_start_threshold, val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100 ||
		    val->intval <= chip->charge_start_threshold) {
			ret = -EINVAL;
			break;
		}
		if (val->intval > chip->charge_end_threshold ||
		    val->intval == 100)
			chip->charge_limit_inhibited = false;
		WRITE_ONCE(chip->charge_end_threshold, val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
			WRITE_ONCE(chip->charge_behaviour, val->intval);
			break;
		default:
			ret = -EINVAL;
			break;
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}

	if (!ret && !chip->suspended)
		mod_delayed_work(system_dfl_wq, &chip->policy_work, 0);
	mutex_unlock(&chip->usb_lock);

	if (!ret)
		power_supply_changed(chip->battery);

	return ret;
}

static int pm8150b_battery_property_is_writeable(struct power_supply *psy,
						 enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;
}

static const struct power_supply_desc pm8150b_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
	.properties = pm8150b_battery_properties,
	.num_properties = ARRAY_SIZE(pm8150b_battery_properties),
	.get_property = pm8150b_battery_get_property,
	.set_property = pm8150b_battery_set_property,
	.property_is_writeable = pm8150b_battery_property_is_writeable,
};

static enum power_supply_property pm8150b_usb_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int pm8150b_usb_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct pm8150b_charger *chip = power_supply_get_drvdata(psy);
	unsigned int reg;
	int present, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		return pm8150b_usb_present(chip, &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		return pm8150b_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return pm8150b_read_mid_voltage(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = pm8150b_usb_present(chip, &present);
		if (ret || !present) {
			val->intval = 0;
			return ret;
		}
		ret = pm8150b_read_adc(chip, chip->usb_in_i, &val->intval);
		if (!ret)
			val->intval *= 5;
		return ret;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		mutex_lock(&chip->usb_lock);
		val->intval = chip->usb_voltage_max_uv;
		mutex_unlock(&chip->usb_lock);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		ret = regmap_read(chip->regmap, PM8150B_USB_ICL_CFG, &reg);
		if (!ret)
			val->intval = reg * PM8150B_USB_ICL_STEP_UA;
		return ret;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(chip->regmap, PM8150B_USB_ICL_CFG, &reg);
		if (!ret)
			val->intval = reg * PM8150B_USB_ICL_STEP_UA;
		return ret;
	case POWER_SUPPLY_PROP_USB_TYPE:
		mutex_lock(&chip->usb_lock);
		ret = pm8150b_usb_source(chip, &val->intval, &present);
		mutex_unlock(&chip->usb_lock);
		return ret;
	default:
		return -EINVAL;
	}
}

static int pm8150b_usb_set_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct pm8150b_charger *chip = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT || val->intval < 0)
		return -EINVAL;

	mutex_lock(&chip->usb_lock);
	if (chip->shutting_down) {
		mutex_unlock(&chip->usb_lock);
		return -ESHUTDOWN;
	}
	chip->gadget_current_limit_ua = min(val->intval,
						PM8150B_USB_ICL_FAST_5V_UA);
	chip->gadget_current_limit_valid = true;
	/* Gadget teardown also updates the limit during system sleep. Apply
	 * the latest request after every device has finished resuming.
	 */
	if (!chip->suspended)
		mod_delayed_work(system_dfl_wq, &chip->policy_work, 0);
	mutex_unlock(&chip->usb_lock);

	return 0;
}

static int pm8150b_usb_property_is_writeable(struct power_supply *psy,
					     enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

static const struct power_supply_desc pm8150b_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD),
	.properties = pm8150b_usb_properties,
	.num_properties = ARRAY_SIZE(pm8150b_usb_properties),
	.get_property = pm8150b_usb_get_property,
	.set_property = pm8150b_usb_set_property,
	.property_is_writeable = pm8150b_usb_property_is_writeable,
};

static enum power_supply_property pm8150b_wireless_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static int pm8150b_wireless_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct pm8150b_charger *chip = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		return pm8150b_dc_present(chip, &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		return pm8150b_dc_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(chip->regmap, PM8150B_DCDC_DC_ICL_CFG, &reg);
		if (!ret)
			val->intval = reg * PM8150B_DC_ICL_STEP_UA;
		return ret;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		ret = pm8150b_dc_online(chip, &val->intval);
		if (ret || !val->intval)
			return ret;
		mutex_lock(&chip->usb_lock);
		val->intval = psp == POWER_SUPPLY_PROP_CURRENT_MAX ?
			chip->qi_profile.current_ua : chip->qi_profile.voltage_uv;
		mutex_unlock(&chip->usb_lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc pm8150b_wireless_desc = {
	.name = "wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = pm8150b_wireless_properties,
	.num_properties = ARRAY_SIZE(pm8150b_wireless_properties),
	.get_property = pm8150b_wireless_get_property,
};

static int pm8150b_load_battery_info(struct pm8150b_charger *chip)
{
	struct power_supply_battery_info *info;
	int ret;

	ret = power_supply_get_battery_info(chip->usb, &info);
	if (ret)
		return ret;

	chip->technology = info->technology;
	chip->charge_full_design_uah = info->charge_full_design_uah;
	chip->energy_full_design_uwh = info->energy_full_design_uwh;
	chip->voltage_max_design_uv = info->voltage_max_design_uv;
	chip->constant_charge_current_max_ua =
		info->constant_charge_current_max_ua;
	chip->constant_charge_voltage_max_uv =
		info->constant_charge_voltage_max_uv;
	power_supply_put_battery_info(chip->usb, info);

	if (chip->charge_full_design_uah <= 0 ||
	    chip->charge_full_design_uah > INT_MAX / 100 ||
	    (chip->energy_full_design_uwh != -EINVAL &&
	     (chip->energy_full_design_uwh <= 0 ||
	      chip->energy_full_design_uwh > INT_MAX / 2)) ||
	    chip->constant_charge_current_max_ua < PM8150B_FCC_STEP_UA ||
	    chip->constant_charge_current_max_ua > 8000000 ||
	    chip->constant_charge_voltage_max_uv < PM8150B_FV_MIN_UV ||
	    chip->constant_charge_voltage_max_uv > 4790000)
		return -EINVAL;

	return 0;
}

static int pm8150b_clamp_profile(struct pm8150b_charger *chip)
{
	unsigned int raw, limit;
	int ret;

	ret = regmap_read(chip->regmap, PM8150B_CHGR_FCC_CFG, &raw);
	if (ret)
		return ret;
	limit = chip->constant_charge_current_max_ua / PM8150B_FCC_STEP_UA;
	if (raw > limit) {
		ret = regmap_write(chip->regmap, PM8150B_CHGR_FCC_CFG, limit);
		if (ret)
			return ret;
		dev_warn(chip->dev, "Charging current clamped from %u uA to %u uA\n",
			 raw * PM8150B_FCC_STEP_UA,
			 limit * PM8150B_FCC_STEP_UA);
		raw = limit;
	}
	/* Runtime limit registers survive warm reset; they are not the battery profile. */
	chip->profile_fcc_ua = chip->constant_charge_current_max_ua;
	chip->applied_fcc_ua = raw * PM8150B_FCC_STEP_UA;

	ret = regmap_read(chip->regmap, PM8150B_CHGR_FV_CFG, &raw);
	if (ret)
		return ret;
	limit = (chip->constant_charge_voltage_max_uv - PM8150B_FV_MIN_UV) /
		 PM8150B_FV_STEP_UV;
	if (raw > limit) {
		ret = regmap_write(chip->regmap, PM8150B_CHGR_FV_CFG, limit);
		if (ret)
			return ret;
		dev_warn(chip->dev, "Charging voltage clamped from %u uV to %u uV\n",
			 PM8150B_FV_MIN_UV + raw * PM8150B_FV_STEP_UV,
			 PM8150B_FV_MIN_UV + limit * PM8150B_FV_STEP_UV);
		raw = limit;
	}
	chip->profile_fv_uv = chip->constant_charge_voltage_max_uv;
	chip->applied_fv_uv = PM8150B_FV_MIN_UV +
		raw * PM8150B_FV_STEP_UV;

	return 0;
}

static void pm8150b_parse_watchdog_config(struct pm8150b_charger *chip)
{
	unsigned int value;

	chip->wd_bark_time_secs = PM8150B_WDOG_DEFAULT_BARK_SECS;
	if (!device_property_read_u32(chip->dev, "qcom,wd-bark-time-secs",
				      &value)) {
		switch (value) {
		case 16:
		case 32:
		case 64:
		case 128:
			chip->wd_bark_time_secs = value;
			break;
		}
	}

	chip->wd_snarl_time_cfg = PM8150B_WDOG_DEFAULT_SNARL_CFG;
	if (!device_property_read_u32(chip->dev, "qcom,wd-snarl-time-config",
				      &value))
		chip->wd_snarl_time_cfg = value;
}

static int pm8150b_configure_mitigation(struct pm8150b_charger *chip)
{
	u8 chan = 0, src_cfg = 0;
	int ret;

	/*
	 * Only enable the temperature channels declared by the board, clearing
	 * inherited sources. SMB1355 owns its temperature protection and may
	 * power down its measurement circuitry when the parallel path is off.
	 */
	if (chip->hw_die_temp_mitigation) {
		chan |= PM8150B_DIE_TEMP_CHANNEL_EN;
		src_cfg |= PM8150B_THERMREG_DIE_ADC_SRC_EN |
			   PM8150B_THERMREG_DIE_CMP_SRC_EN;
	}
	if (chip->hw_connector_mitigation) {
		chan |= PM8150B_CONN_THM_CHANNEL_EN;
		src_cfg |= PM8150B_THERMREG_CONNECTOR_ADC_SRC_EN;
	}
	if (chip->hw_skin_temp_mitigation) {
		chan |= PM8150B_MISC_THM_CHANNEL_EN;
		src_cfg |= PM8150B_THERMREG_SKIN_ADC_SRC_EN;
	}
	if (!src_cfg)
		src_cfg = PM8150B_THERMREG_SW_ICL_ADJUST;

	if (chan) {
		ret = regmap_update_bits(chip->regmap, PM8150B_BATIF_ADC_CHANNEL_EN,
					 PM8150B_CONN_THM_CHANNEL_EN |
					 PM8150B_DIE_TEMP_CHANNEL_EN |
					 PM8150B_MISC_THM_CHANNEL_EN, chan);
		if (ret)
			return ret;
	}

	return regmap_update_bits(chip->regmap, PM8150B_THERMREG_SRC_CFG,
				  PM8150B_THERMREG_MITIGATION_MASK, src_cfg);
}

static void pm8150b_parse_mitigation(struct pm8150b_charger *chip)
{
	chip->hw_die_temp_mitigation =
		device_property_read_bool(chip->dev, "qcom,hw-die-temp-mitigation");
	chip->hw_connector_mitigation =
		device_property_read_bool(chip->dev, "qcom,hw-connector-mitigation");
	chip->hw_skin_temp_mitigation =
		device_property_read_bool(chip->dev, "qcom,hw-skin-temp-mitigation");
}

static int pm8150b_enable_safety(struct pm8150b_charger *chip)
{
	u8 threshold[4];
	u8 wdog_timeout;
	u16 hot, cold;
	int ret;

	wdog_timeout = (ilog2(chip->wd_bark_time_secs /
				     PM8150B_WDOG_MIN_BARK_SECS) << 2) &
			       PM8150B_WDOG_BARK_TIMEOUT_MASK;
	wdog_timeout |= (chip->wd_snarl_time_cfg << 4) &
				PM8150B_WDOG_SNARL_TIMEOUT_MASK;
	wdog_timeout |= PM8150B_WDOG_BITE_TIMEOUT_8S;

	ret = regmap_bulk_read(chip->regmap, PM8150B_CHGR_HARD_JEITA_THR,
			       threshold, sizeof(threshold));
	if (ret)
		return ret;
	hot = get_unaligned_be16(threshold);
	cold = get_unaligned_be16(threshold + 2);
	if (!hot || hot == U16_MAX || !cold || cold == U16_MAX || hot >= cold)
		return dev_err_probe(chip->dev, -EINVAL,
				     "Invalid ABL hard JEITA thresholds: hot=%u cold=%u\n",
				     hot, cold);

	/*
	 * Hard JEITA keeps the ABL thresholds as the last-resort cutoff, while
	 * the soft JEITA FCC/FV compensation is left to the software policy.
	 */
	ret = regmap_update_bits(chip->regmap, PM8150B_CHGR_JEITA_CFG,
				 PM8150B_HARD_JEITA_ENABLE |
				 PM8150B_SOFT_JEITA_MASK,
				 PM8150B_HARD_JEITA_ENABLE);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_CHGR_ADC_TERM_CFG,
				 PM8150B_CHGR_ADC_TERM_SAMPLE_COUNT,
				 PM8150B_CHGR_ADC_TERM_SAMPLE_COUNT);
	if (ret)
		return ret;
	ret = pm8150b_configure_mitigation(chip);
	if (ret)
		return ret;

	if (chip->alphaplus) {
		ret = regmap_update_bits(chip->regmap, PM8150B_DCDC_ENG_SDCDC_CFG5,
					 PM8150B_DCDC_BOOST_THRESH,
					 PM8150B_DCDC_BOOST_THRESH_3P6V);
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(chip->regmap, PM8150B_WDOG_TIMEOUT_CFG,
				 PM8150B_WDOG_BITE_DISABLE_CHARGING |
				 PM8150B_WDOG_SNARL_TIMEOUT_MASK |
				 PM8150B_WDOG_BARK_TIMEOUT_MASK |
				 PM8150B_WDOG_BITE_TIMEOUT_MASK,
				 wdog_timeout);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, PM8150B_WDOG_CFG,
				 PM8150B_WDOG_TRIGGER_AFP |
				 PM8150B_WDOG_BARK_IRQ_ENABLE |
				 PM8150B_WDOG_ENABLE_ON_PLUGIN,
				 PM8150B_WDOG_BARK_IRQ_ENABLE |
				 PM8150B_WDOG_ENABLE_ON_PLUGIN);
	if (ret)
		return ret;

	/* Clear any latched bark state before enabling the rising-edge IRQ. */
	return regmap_write(chip->regmap, PM8150B_WDOG_PET, PM8150B_WDOG_PET_BIT);
}

static void pm8150b_schedule_policy_locked(struct pm8150b_charger *chip,
					   unsigned long delay_ms)
{
	lockdep_assert_held(&chip->usb_lock);

	if (chip->shutting_down)
		return;
	if (chip->suspended) {
		chip->policy_pending = true;
		pm_system_wakeup();
		return;
	}
	mod_delayed_work(system_dfl_wq, &chip->policy_work,
			 msecs_to_jiffies(delay_ms));
}

static irqreturn_t pm8150b_changed_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	if (!READ_ONCE(chip->shutting_down)) {
		power_supply_changed(chip->battery);
		power_supply_changed(chip->usb);
	}
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_soc_delta_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	int ret;

	/* Evaluate end/resume charge thresholds as soon as SOC changes. */
	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down && !chip->suspended && chip->fg_profile &&
	    !chip->fg_esr_fast && !chip->fg_esr_retried && chip->fg_esr_samples < 3) {
		ret = pm8150b_fg_configure_esr(chip, true);
		if (!ret)
			chip->fg_esr_retried = true;
		else
			dev_err_ratelimited(chip->dev, "Failed to retry fast ESR calibration: %d\n",
					    ret);
	}
	if (chip->input_present || chip->wireless_present || chip->fg_delta_soc > 0)
		pm8150b_schedule_policy_locked(chip, 0);
	mutex_unlock(&chip->usb_lock);
	if (!READ_ONCE(chip->shutting_down))
		power_supply_changed(chip->battery);
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_usb_update_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	mutex_lock(&chip->usb_lock);
	pm8150b_schedule_policy_locked(chip, 0);
	mutex_unlock(&chip->usb_lock);

	return pm8150b_changed_irq(irq, data);
}

static irqreturn_t pm8150b_batt_temp_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	WRITE_ONCE(chip->fg_skip_boot_temp, false);
	mutex_lock(&chip->usb_lock);
	if (chip->input_present || chip->wireless_present)
		pm8150b_schedule_policy_locked(chip, 0);
	mutex_unlock(&chip->usb_lock);

	return pm8150b_changed_irq(irq, data);
}

static irqreturn_t pm8150b_temp_change_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down) {
		/* Complete the policy update before prepare can quiesce it. */
		if (!chip->suspended) {
			pm8150b_run_policy(chip);
		} else {
			chip->policy_pending = true;
			pm_system_wakeup();
		}
	}
	mutex_unlock(&chip->usb_lock);

	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_wireless_detect_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	int ret;

	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down && idtp9222_detected(chip->receiver)) {
		ret = regmap_clear_bits(chip->regmap, PM8150B_DCIN_CMD_IL,
					PM8150B_DCIN_EN_OVERRIDE);
		if (ret)
			dev_err_ratelimited(chip->dev, "Failed to clear DC input override: %d\n",
					    ret);
	}
	pm8150b_schedule_policy_locked(chip, 0);
	mutex_unlock(&chip->usb_lock);

	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_dcin_uv_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	unsigned int raw;
	ktime_t now;
	int ret;

	mutex_lock(&chip->usb_lock);
	if (chip->shutting_down || !chip->wireless_present)
		goto out;

	now = ktime_get_boottime();
	if (chip->dcin_uv_last &&
	    ktime_ms_delta(now, chip->dcin_uv_last) < PM8150B_DC_UV_STORM_MS)
		chip->dcin_uv_count++;
	else
		chip->dcin_uv_count = 0;
	chip->dcin_uv_last = now;
	if (chip->dcin_uv_count <= PM8150B_DC_UV_STORM_COUNT)
		goto out;

	chip->dcin_uv_count = 0;
	ret = regmap_read(chip->regmap, PM8150B_DCDC_DC_ICL_CFG, &raw);
	if (ret)
		goto out;

	chip->dc_icl_ua = max_t(int, ((int)raw - 1) * PM8150B_DC_ICL_STEP_UA,
				 PM8150B_DC_ICL_MIN_UA);
	chip->dc_icl_next_step = jiffies + msecs_to_jiffies(PM8150B_DC_ICL_RETRY_MS);
	pm8150b_schedule_policy_locked(chip, 0);
out:
	mutex_unlock(&chip->usb_lock);
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_dcin_vashdn_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down) {
		chip->dc_recover_after = jiffies + msecs_to_jiffies(PM8150B_DC_VASHDN_DELAY_MS);
		pm8150b_schedule_policy_locked(chip, 0);
	}
	mutex_unlock(&chip->usb_lock);

	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_charge_state_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	mutex_lock(&chip->usb_lock);
	pm8150b_schedule_policy_locked(chip, 0);
	mutex_unlock(&chip->usb_lock);
	if (!READ_ONCE(chip->shutting_down))
		power_supply_changed(chip->battery);

	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_icl_change_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	mutex_lock(&chip->usb_lock);
	pm8150b_schedule_policy_locked(chip, PM8150B_ICL_CHANGE_DELAY_MS);
	mutex_unlock(&chip->usb_lock);

	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_usbin_uv_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	ktime_t now;
	int present, ret = 0, ret2;

	if (READ_ONCE(chip->shutting_down))
		return IRQ_HANDLED;
	mutex_lock(&chip->usb_lock);
	if (chip->shutting_down ||
	    chip->charge_behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE)
		goto out;
	ret = pm8150b_usb_present(chip, &present);
	if (ret)
		goto out;
	if (!present) {
		pm8150b_reset_aicl_state(chip);
		goto out;
	}
	now = ktime_get_boottime();
	if (chip->usbin_uv_last &&
	    ktime_to_ms(ktime_sub(now, chip->usbin_uv_last)) <
	    PM8150B_UV_STORM_PERIOD_MS)
		chip->usbin_uv_count++;
	else
		chip->usbin_uv_count = 0;
	chip->usbin_uv_last = now;
	if (chip->usbin_uv_count <= PM8150B_UV_STORM_COUNT)
		goto out;

	chip->usbin_uv_count = 0;
	/* Suspend the input while the AICL thresholds are moved. */
	ret = regmap_update_bits(chip->regmap, PM8150B_USBIN_CMD_IL,
				 PM8150B_USBIN_SUSPEND, PM8150B_USBIN_SUSPEND);
	if (ret)
		goto out;
	/* Let VASHDN deglitch before touching the thresholds. */
	msleep(20);
	if (chip->aicl_5v_threshold_mv > PM8150B_AICL_STORM_MAX_MV) {
		chip->aicl_max_reached = true;
	} else {
		ret = pm8150b_set_aicl_thresholds(chip,
						  chip->aicl_5v_threshold_mv +
						  PM8150B_AICL_STORM_STEP_MV,
						  chip->aicl_cont_threshold_mv +
						  PM8150B_AICL_STORM_STEP_MV);
	}
	if (!ret && chip->aicl_max_reached)
		ret = pm8150b_set_usb_icl(chip, PM8150B_USB_ICL_UNKNOWN_UA, true);
	/* AICL only reruns on a live input, so resume before restarting it. */
	ret2 = regmap_update_bits(chip->regmap, PM8150B_USBIN_CMD_IL,
				  PM8150B_USBIN_SUSPEND, 0);
	if (!ret)
		ret = ret2;
	if (!ret)
		ret = pm8150b_rerun_aicl(chip);
	if (ret)
		dev_warn(chip->dev, "Failed to handle USBIN UV storm: %d\n", ret);

	pm8150b_schedule_policy_locked(chip, 0);
out:
	mutex_unlock(&chip->usb_lock);
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_wdog_snarl_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	if (!READ_ONCE(chip->shutting_down))
		power_supply_changed(chip->battery);

	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_wdog_bark_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	int ret;

	/* Service bark independently of the policy's ADC and fuel gauge accesses. */
	ret = regmap_write(chip->regmap, PM8150B_WDOG_PET, PM8150B_WDOG_PET_BIT);
	if (ret)
		dev_err_ratelimited(chip->dev, "Failed to pet charger watchdog: %d\n", ret);

	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_fg_soc_ready_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	unsigned int status;

	/* soc-ready is EDGE_BOTH; ignore the falling edge at restart entry. */
	if (!regmap_read(chip->regmap, PM8150B_FG_BATT_SOC_INT_RT_STS, &status) &&
	    (status & PM8150B_FG_SOC_READY_BIT))
		complete(&chip->fg_soc_ready);
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_fg_vbatt_low_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	int voltage;

	mutex_lock(&chip->usb_lock);
	if (!chip->shutting_down && chip->fg_profile &&
	    (!chip->fg_last_restart ||
	     ktime_ms_delta(ktime_get(), chip->fg_last_restart) >=
	     PM8150B_FG_RESTART_SETTLE_MS) &&
	    !pm8150b_fg_voltage(chip, &voltage) &&
	    voltage < PM8150B_FG_CUTOFF_MV * 1000) {
		chip->fg_vbatt_low = true;
		WRITE_ONCE(chip->fg_soc_override, 0);
	}
	mutex_unlock(&chip->usb_lock);

	if (!READ_ONCE(chip->shutting_down))
		power_supply_changed(chip->battery);
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_fg_mem_attn_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;

	complete(&chip->fg_mem_attn);
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_fg_dma_xcp_irq(int irq, void *data)
{
	/* Match downstream qpnp-fg-gen4: DMA errors are cleared synchronously. */
	return IRQ_HANDLED;
}

static irqreturn_t pm8150b_fg_mem_xcp_irq(int irq, void *data)
{
	struct pm8150b_charger *chip = data;
	unsigned int status;
	int ret, status_ret;

	mutex_lock(&chip->fg_lock);
	if (READ_ONCE(chip->suspended)) {
		mutex_unlock(&chip->fg_lock);
		return IRQ_HANDLED;
	}
	pm_stay_awake(chip->dev);
	/* Keep CPUs out of cluster CXSD while recovering FG DMA/IMA errors. */
	cpu_latency_qos_update_request(&chip->fg_qos, PM8150B_CXSD_BLOCK_LATENCY_US);

	status_ret = regmap_read(chip->regmap, PM8150B_FG_MEM_INT_RT_STS, &status);
	ret = pm8150b_fg_clear_dma_errors(chip);
	if (ret)
		dev_err_ratelimited(chip->dev, "Failed to clear FG DMA errors: %d\n", ret);

	ret = status_ret;
	if (!ret && (status & PM8150B_FG_IMA_XCP))
		ret = pm8150b_fg_clear_ima_errors(chip);
	if (ret)
		dev_err_ratelimited(chip->dev, "Failed to recover FG IMA interface: %d\n", ret);

	cpu_latency_qos_update_request(&chip->fg_qos, PM_QOS_DEFAULT_VALUE);
	pm_relax(chip->dev);
	mutex_unlock(&chip->fg_lock);

	return IRQ_HANDLED;
}

static void pm8150b_disable_irq_wake(void *data)
{
	disable_irq_wake((unsigned long)data);
}

static int pm8150b_setup_irq(struct platform_device *pdev, int irq, const char *name,
			     irq_handler_t handler, unsigned long flags, bool wake)
{
	int ret;

	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, handler,
					IRQF_ONESHOT | flags, name,
					platform_get_drvdata(pdev));
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to request %s IRQ\n", name);
	if (flags & IRQF_NO_AUTOEN)
		irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
	if (!wake)
		return 0;

	ret = enable_irq_wake(irq);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to enable %s IRQ wake\n", name);

	return devm_add_action_or_reset(&pdev->dev,
					pm8150b_disable_irq_wake,
					(void *)(unsigned long)irq);
}

static int pm8150b_fg_request_soc_ready_irq(struct platform_device *pdev,
					    struct pm8150b_charger *chip)
{
	chip->fg_soc_ready_irq = platform_get_irq_byname(pdev, "soc-ready");
	if (chip->fg_soc_ready_irq < 0)
		return chip->fg_soc_ready_irq;

	return pm8150b_setup_irq(pdev, chip->fg_soc_ready_irq, "soc-ready",
				 pm8150b_fg_soc_ready_irq, IRQF_NO_AUTOEN, false);
}

static int pm8150b_fg_request_runtime_irqs(struct platform_device *pdev,
					   struct pm8150b_charger *chip)
{
	int ret;

	chip->fg_esr_irq = platform_get_irq_byname(pdev, "esr-delta");
	if (chip->fg_esr_irq < 0)
		return chip->fg_esr_irq;

	ret = pm8150b_setup_irq(pdev, chip->fg_esr_irq, "esr-delta",
				pm8150b_fg_esr_irq, IRQF_NO_AUTOEN, false);
	if (ret)
		return ret;

	chip->fg_bsoc_irq = platform_get_irq_byname(pdev, "bsoc-delta");
	if (chip->fg_bsoc_irq < 0)
		return chip->fg_bsoc_irq;

	return pm8150b_setup_irq(pdev, chip->fg_bsoc_irq, "bsoc-delta",
				 pm8150b_charge_state_irq, IRQF_NO_AUTOEN, false);
}

static int pm8150b_request_irq(struct platform_device *pdev, const char *name,
			       irq_handler_t handler, bool wake)
{
	int irq = platform_get_irq_byname(pdev, name);

	if (irq < 0)
		return irq;

	return pm8150b_setup_irq(pdev, irq, name, handler, 0, wake);
}

static void pm8150b_stop(void *data)
{
	struct pm8150b_charger *chip = data;
	int ret;

	mutex_lock(&chip->usb_lock);
	chip->shutting_down = true;
	mutex_unlock(&chip->usb_lock);
	alarm_cancel(&chip->termination_alarm);
	alarm_cancel(&chip->fg_esr_alarm);
	cancel_work_sync(&chip->fg_esr_work);
	cancel_delayed_work_sync(&chip->policy_work);
	__pm_relax(chip->fg_esr_ws);
	__pm_relax(chip->termination_ws);

	mutex_lock(&chip->usb_lock);
	if (chip->fg_bsoc_enabled)
		pm8150b_fg_set_bsoc_irq(chip, false);
	if (chip->fg_esr_fast) {
		ret = pm8150b_fg_configure_esr(chip, false);
		if (ret) {
			dev_warn(chip->dev, "Failed to restore slow ESR calibration: %d\n", ret);
			disable_irq_wake(chip->fg_esr_irq);
			disable_irq_nosync(chip->fg_esr_irq);
			chip->fg_esr_fast = false;
		}
	}
	ret = pm8150b_fg_set_bsoc_irq(chip, false);
	if (ret)
		dev_warn(chip->dev, "Failed to disable FG BSOC wake IRQ: %d\n", ret);
	if (chip->fg_charge_full) {
		ret = pm8150b_fg_sync_full_soc(chip);
		if (ret)
			dev_warn(chip->dev, "Failed to save FG full SOC: %d\n", ret);
		chip->fg_charge_full = false;
	}
	pm8150b_stop_charging(chip);
	if (chip->charging_state_valid && !chip->charging_enabled) {
		ret = regmap_update_bits(chip->regmap, PM8150B_WDOG_CFG,
			PM8150B_WDOG_TRIGGER_AFP | PM8150B_WDOG_BARK_IRQ_ENABLE |
			PM8150B_WDOG_ENABLE_ON_PLUGIN, 0);
		if (ret)
			dev_err(chip->dev, "Failed to stop charger watchdog: %d\n", ret);
	}
	mutex_unlock(&chip->usb_lock);
}

static int pm8150b_init_board_thermal(struct pm8150b_charger *chip)
{
	if (!chip->board_thermal)
		return 0;
	if (!IS_REACHABLE(CONFIG_BACKLIGHT_CLASS_DEVICE))
		return dev_err_probe(chip->dev, -ENODEV, "Backlight support is required\n");

	chip->xo_therm = devm_iio_channel_get(chip->dev, "xo_therm");
	if (IS_ERR(chip->xo_therm))
		return dev_err_probe(chip->dev, PTR_ERR(chip->xo_therm),
				     "Failed to get XO thermistor\n");
	chip->skin_therm = devm_iio_channel_get(chip->dev, "skin_therm");
	if (IS_ERR(chip->skin_therm))
		return dev_err_probe(chip->dev, PTR_ERR(chip->skin_therm),
				     "Failed to get skin thermistor\n");
	chip->backlight = devm_of_find_backlight(chip->dev);
	if (IS_ERR(chip->backlight))
		return dev_err_probe(chip->dev, PTR_ERR(chip->backlight),
				     "Failed to get display backlight\n");
	if (!chip->backlight)
		return dev_err_probe(chip->dev, -ENODEV, "Display backlight is required\n");

	if (!device_link_add(chip->dev, chip->backlight->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return -ENOMEM;

	return 0;
}

static int pm8150b_init_wireless(struct platform_device *pdev,
				 struct pm8150b_charger *chip)
{
	struct power_supply_config config = {
		.drv_data = chip,
		.fwnode = dev_fwnode(chip->dev),
	};
	int ret;

	if (!chip->receiver)
		return 0;

	ret = pm8150b_set_dc_input(chip, true, 0);
	if (ret)
		return ret;
	ret = regmap_write(chip->regmap, PM8150B_DCDC_DC_ICL_CFG,
			   PM8150B_DC_ICL_MIN_UA / PM8150B_DC_ICL_STEP_UA);
	if (ret)
		return ret;
	/* The receiver controls removal of the DC source. */
	ret = regmap_clear_bits(chip->regmap, PM8150B_DCIN_LOAD_CFG,
				PM8150B_DC_INPUT_MISS_POLL);
	if (ret)
		return ret;

	chip->wireless = devm_power_supply_register(chip->dev,
						    &pm8150b_wireless_desc, &config);
	if (IS_ERR(chip->wireless))
		return dev_err_probe(chip->dev, PTR_ERR(chip->wireless),
				     "Failed to register wireless power supply\n");

	ret = pm8150b_request_irq(pdev, "dcin-plugin", pm8150b_usb_update_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "dcin-uv", pm8150b_dcin_uv_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "dcin-vashdn", pm8150b_dcin_vashdn_irq, false);
	if (ret)
		return ret;

	return pm8150b_setup_irq(pdev, idtp9222_detect_irq(chip->receiver),
				 "wireless-detect", pm8150b_wireless_detect_irq,
				 IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, true);
}

static void pm8150b_unregister_wakeup_source(void *data)
{
	wakeup_source_unregister(data);
}

static int pm8150b_register_wakeup_source(struct device *dev, const char *name,
					  struct wakeup_source **ws)
{
	*ws = wakeup_source_register(dev, name);
	if (!*ws)
		return -ENOMEM;

	return devm_add_action_or_reset(dev, pm8150b_unregister_wakeup_source, *ws);
}

static int pm8150b_probe(struct platform_device *pdev)
{
	const struct pm8150b_board_data *board;
	struct power_supply_config config = {};
	struct pm8150b_charger *chip;
	unsigned int raw;
	int ret;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = &pdev->dev;
	board = of_device_get_match_data(chip->dev);
	if (board) {
		if (!alarmtimer_get_rtcdev())
			return dev_err_probe(chip->dev, -EPROBE_DEFER, "RTC alarm unavailable\n");
		chip->alphaplus = true;
		chip->board_thermal = board->thermal;
		chip->battery_model = board->battery_model;
		ret = pm8150b_register_wakeup_source(chip->dev, "pm8150b-esr", &chip->fg_esr_ws);
		if (ret)
			return ret;
		ret = pm8150b_register_wakeup_source(chip->dev, "pm8150b-termination",
						     &chip->termination_ws);
		if (ret)
			return ret;
	}
	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV, "PMIC regmap not found\n");
	if (chip->alphaplus) {
		/* The factory Qnovo driver starts with its pulse train disabled. */
		ret = regmap_clear_bits(chip->regmap, PM8150B_QNOVO_PE_CTRL,
					PM8150B_QNOVO_PTRAIN_EN);
		if (ret)
			dev_warn(chip->dev, "Failed to disable Qnovo pulse train: %d\n", ret);
	}

	mutex_init(&chip->fg_lock);
	cpu_latency_qos_add_request(&chip->fg_qos, PM_QOS_DEFAULT_VALUE);
	ret = devm_add_action_or_reset(chip->dev, pm8150b_remove_fg_qos,
				       &chip->fg_qos);
	if (ret)
		return ret;
	init_completion(&chip->fg_mem_attn);
	init_completion(&chip->fg_soc_ready);
	INIT_WORK(&chip->fg_esr_work, pm8150b_fg_esr_work);
	alarm_init(&chip->fg_esr_alarm, ALARM_BOOTTIME, pm8150b_fg_esr_alarm);
	alarm_init(&chip->termination_alarm, ALARM_BOOTTIME, pm8150b_termination_alarm);
	mutex_init(&chip->adc_lock);
	mutex_init(&chip->usb_lock);
	INIT_DELAYED_WORK(&chip->policy_work, pm8150b_policy_work);
	/* Published supplies and IRQs must not schedule policy during probe. */
	chip->shutting_down = true;
	chip->usb_voltage_max_uv = PM8150B_USB_VOLTAGE_5V_UV;
	chip->applied_icl_ua = -1;
	chip->gadget_current_limit_ua = -1;
	chip->gadget_current_limit_valid = false;
	chip->fg_soc_override = -1;
	chip->temp_zone = PM8150B_TEMP_NORMAL;
	chip->charge_start_threshold = 0;
	chip->charge_end_threshold = 100;
	chip->charge_behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	chip->charge_limit_inhibited = false;
	platform_set_drvdata(pdev, chip);

	/* Keep this IRQ alive until policy work has been stopped. */
	chip->fg_mem_attn_irq = platform_get_irq_byname(pdev, "mem-attn");
	if (chip->fg_mem_attn_irq < 0)
		return chip->fg_mem_attn_irq;
	ret = devm_request_irq(chip->dev, chip->fg_mem_attn_irq,
			       pm8150b_fg_mem_attn_irq, IRQF_NO_AUTOEN,
			       "mem-attn", chip);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Failed to request mem-attn IRQ\n");
	irq_set_status_flags(chip->fg_mem_attn_irq, IRQ_DISABLE_UNLAZY);

	pm8150b_parse_watchdog_config(chip);
	pm8150b_parse_mitigation(chip);

	chip->typec_fwnode = fwnode_find_reference(dev_fwnode(chip->dev),
						   "qcom,usb-c-port", 0);
	if (IS_ERR(chip->typec_fwnode))
		return dev_err_probe(chip->dev, PTR_ERR(chip->typec_fwnode),
				     "USB-C port not found\n");
	ret = devm_add_action_or_reset(chip->dev, pm8150b_put_typec_fwnode,
				       chip->typec_fwnode);
	if (ret)
		return ret;

	chip->usb_in_i = devm_iio_channel_get(chip->dev, "usbin_i");
	if (IS_ERR(chip->usb_in_i))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_i),
				     "Failed to get usbin_i IIO channel\n");
	chip->mid_chg = devm_iio_channel_get(chip->dev, "mid_chg");
	if (IS_ERR(chip->mid_chg))
		return dev_err_probe(chip->dev, PTR_ERR(chip->mid_chg),
				     "Failed to get mid_chg IIO channel\n");
	ret = pm8150b_init_board_thermal(chip);
	if (ret)
		return ret;
	chip->parallel = devm_power_supply_get_by_reference(chip->dev,
							    "qcom,parallel-charger");
	if (IS_ERR(chip->parallel))
		return dev_err_probe(chip->dev, PTR_ERR(chip->parallel),
				     "Failed to get SMB1355 power_supply\n");
	if (!chip->parallel)
		return dev_err_probe(chip->dev, -EPROBE_DEFER,
				     "SMB1355 power_supply not registered\n");
	if (!device_link_add(chip->dev, chip->parallel->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return -ENOMEM;
	ret = device_property_read_u32(chip->dev, "qcom,parallel-percent", &raw);
	if (ret || raw < 1 || raw > 99)
		return dev_err_probe(chip->dev, ret ?: -EINVAL,
				     "Invalid qcom,parallel-percent\n");
	chip->parallel_percent = raw;
	ret = device_property_read_u32(chip->dev, "qcom,auto-recharge-soc",
				       &raw);
	if (ret || raw > 100)
		return dev_err_probe(chip->dev, ret ?: -EINVAL,
				     "Invalid qcom,auto-recharge-soc\n");
	chip->auto_recharge_soc = raw;

	ret = devm_device_init_wakeup(chip->dev);
	if (ret)
		return ret;

	ret = pm8150b_fg_init(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to initialize fuel gauge\n");

	ret = pm8150b_request_irq(pdev, "ima-xcp", pm8150b_fg_mem_xcp_irq, false);
	if (ret)
		return ret;

	if (chip->alphaplus) {
		ret = pm8150b_fg_request_soc_ready_irq(pdev, chip);
		if (ret)
			return ret;
		ret = pm8150b_fg_init_profile(chip);
		if (ret)
			return dev_err_probe(chip->dev, ret, "Failed to load battery profile\n");
	}
	ret = pm8150b_request_irq(pdev, "dma-xcp", pm8150b_fg_dma_xcp_irq, false);
	if (ret)
		return ret;

	/*
	 * Resolve all deferrable dependencies before registering power supplies;
	 * otherwise dwc3/tcpm can grab a reference to chip->usb before a deferred
	 * rollback unregisters it.
	 */
	ret = pm8150b_fg_read_saved_health(chip);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_warn(chip->dev, "Failed to read saved fuel gauge data: %d\n", ret);

	if (device_property_present(chip->dev, "qcom,wireless-receiver")) {
		struct idtp9222 *receiver;

		receiver = devm_idtp9222_get(chip->dev, "qcom,wireless-receiver");
		if (IS_ERR(receiver))
			return dev_err_probe(chip->dev, PTR_ERR(receiver),
					     "Failed to get wireless power receiver\n");
		chip->receiver = receiver;
	}

	config.drv_data = chip;
	config.fwnode = dev_fwnode(chip->dev);
	chip->usb = devm_power_supply_register(chip->dev, &pm8150b_usb_desc,
					       &config);
	if (IS_ERR(chip->usb))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb),
				     "Failed to register USB power_supply\n");

	ret = pm8150b_load_battery_info(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to read battery parameters\n");
	/* Validate fuel gauge capacity against the battery's design capacity. */
	ret = pm8150b_fg_read_health(chip);
	if (ret)
		dev_warn(chip->dev, "Failed to read battery health data: %d\n", ret);
	ret = pm8150b_clamp_profile(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Failed to clamp battery charging limits\n");
	chip->policy_fcc_ua = chip->applied_fcc_ua;

	chip->parallel_uncertain = true;
	ret = pm8150b_disable_parallel(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to disable parallel charger\n");
	ret = pm8150b_configure_recharge(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Failed to configure automatic recharge\n");
	ret = pm8150b_init_protocols(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to initialize USB input\n");
	ret = pm8150b_read_aicl_thresholds(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to read AICL thresholds\n");

	chip->battery = devm_power_supply_register(chip->dev,
						   &pm8150b_battery_desc,
						   &config);
	if (IS_ERR(chip->battery))
		return dev_err_probe(chip->dev, PTR_ERR(chip->battery),
				     "Failed to register battery power_supply\n");

	ret = pm8150b_init_wireless(pdev, chip);
	if (ret)
		return ret;

	/*
	 * Register the stop action after all power supplies (including
	 * chip->wireless) and before enabling the charger watchdog so devm
	 * LIFO teardown always disables safety timers and cancels policy_work
	 * before any power_supply is unregistered.
	 */
	ret = devm_add_action_or_reset(chip->dev, pm8150b_stop, chip);
	if (ret)
		return ret;

	ret = pm8150b_enable_safety(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Failed to enable charger safety configuration\n");

	ret = pm8150b_request_irq(pdev, "chg-state-change",
				  pm8150b_charge_state_irq, chip->alphaplus);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "usbin-plugin",
				  pm8150b_usb_update_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "usbin-src-change",
				  pm8150b_usb_update_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "usbin-uv",
				  pm8150b_usbin_uv_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "msoc-delta", pm8150b_soc_delta_irq, chip->alphaplus);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "batt-temp-delta",
				  pm8150b_batt_temp_irq, false);
	if (ret)
		return ret;
	if (chip->alphaplus) {
		ret = pm8150b_fg_request_runtime_irqs(pdev, chip);
		if (ret)
			return ret;
		ret = pm8150b_request_irq(pdev, "vbatt-low", pm8150b_fg_vbatt_low_irq, true);
		if (ret)
			return ret;
	}
	ret = pm8150b_request_irq(pdev, "wdog-bark",
				  pm8150b_wdog_bark_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "wdog-snarl",
				  pm8150b_wdog_snarl_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "temp-change",
				  pm8150b_temp_change_irq, true);
	if (ret)
		return ret;
	ret = pm8150b_request_irq(pdev, "usbin-icl-change",
				  pm8150b_icl_change_irq, true);
	if (ret)
		return ret;

	chip->psy_nb.notifier_call = pm8150b_typec_notifier;
	ret = power_supply_reg_notifier(&chip->psy_nb);
	if (ret)
		return dev_err_probe(chip->dev, ret,
					     "Failed to register USB-C power_supply notifier\n");
	ret = devm_add_action_or_reset(chip->dev,
				       pm8150b_unregister_typec_notifier, chip);
	if (ret)
		return ret;
	mutex_lock(&chip->usb_lock);
	ret = pm8150b_update_input(chip);
	if (!ret && chip->fg_profile)
		ret = pm8150b_fg_init_esr(chip);
	if (!ret) {
		chip->shutting_down = false;
		mod_delayed_work(system_dfl_wq, &chip->policy_work,
				 msecs_to_jiffies(PM8150B_POLICY_NORMAL_MS));
	}
	mutex_unlock(&chip->usb_lock);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Failed to configure charging input limits\n");

	dev_info(chip->dev,
		 "PM8150B power_supply enabled, battery limits %d uA/%d uV, %d%% recharge\n",
		 chip->constant_charge_current_max_ua,
		 chip->constant_charge_voltage_max_uv,
		 chip->auto_recharge_soc);
	return 0;
}

static void pm8150b_shutdown(struct platform_device *pdev)
{
	pm8150b_stop(platform_get_drvdata(pdev));
}

static int pm8150b_prepare(struct device *dev)
{
	struct pm8150b_charger *chip = dev_get_drvdata(dev);

	mutex_lock(&chip->usb_lock);
	chip->policy_pending = false;
	WRITE_ONCE(chip->suspended, true);
	mutex_unlock(&chip->usb_lock);
	cancel_work_sync(&chip->fg_esr_work);
	/* Relax in case fg_esr_alarm armed the wakeup source right before cancel. */
	__pm_relax(chip->fg_esr_ws);
	cancel_delayed_work_sync(&chip->policy_work);

	return 0;
}

static void pm8150b_complete(struct device *dev)
{
	struct pm8150b_charger *chip = dev_get_drvdata(dev);
	bool run_policy = false;

	mutex_lock(&chip->usb_lock);
	WRITE_ONCE(chip->suspended, false);
	if (!chip->shutting_down) {
		if (chip->fg_esr_fast && ktime_get_boottime() >= chip->fg_esr_deadline)
			schedule_work(&chip->fg_esr_work);
		if (chip->input_present || chip->wireless_present ||
		    chip->policy_pending || READ_ONCE(chip->termination_pending)) {
			chip->policy_pending = false;
			mod_delayed_work(system_dfl_wq, &chip->policy_work, 0);
			run_policy = true;
		}
	}
	mutex_unlock(&chip->usb_lock);
	if (run_policy)
		flush_delayed_work(&chip->policy_work);
}

static const struct dev_pm_ops pm8150b_pm_ops = {
	.prepare = pm8150b_prepare,
	.complete = pm8150b_complete,
};

static const struct of_device_id pm8150b_match_table[] = {
	{ .compatible = "lg,alphaplus-charger", .data = &pm8150b_alphaplus_board },
	{ .compatible = "qcom,pm8150b-charger" },
	{}
};
MODULE_DEVICE_TABLE(of, pm8150b_match_table);

static struct platform_driver pm8150b_driver = {
	.probe = pm8150b_probe,
	.shutdown = pm8150b_shutdown,
	.driver = {
		.name = "qcom-pm8150b-charger",
		.of_match_table = pm8150b_match_table,
		.pm = pm_sleep_ptr(&pm8150b_pm_ops),
	},
};
module_platform_driver(pm8150b_driver);

MODULE_DESCRIPTION("Qualcomm PM8150B charger and fuel gauge driver");
MODULE_LICENSE("GPL");
#if IS_REACHABLE(CONFIG_CHARGER_IDTP9222)
MODULE_IMPORT_NS("IDTP9222");
#endif
