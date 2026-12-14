// SPDX-License-Identifier: GPL-2.0-only
/*
 * LG SW43410 MIPI DSI panel used by the LM-G820N.
 *
 * Initialization tables come from the stock SW43410 MP panel definition.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/thermal.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

static const struct regulator_bulk_data sw43410_supplies[] = {
	{ .supply = "vddi", .init_load_uA = 62000 },
	{ .supply = "vpnl", .init_load_uA = 857000 },
};

struct sw43410_panel {
	struct drm_panel base;
	struct mipi_dsi_device *link;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	struct drm_dsc_config dsc;
	/* Backlight update_lock nests outside this lock; never call backlight core. */
	struct mutex lock;
	u16 applied_brightness;
	bool ready;
	bool first_frame_received;
	bool dim_enabled;
	bool sunlight_enabled;
	bool hbm_limited;
	bool removing;
	bool vddi_enabled;
	bool vpnl_enabled;
};

static int sw43410_power_on(struct sw43410_panel *ctx)
{
	int ret;
	int cleanup_ret;

	ret = pinctrl_pm_select_default_state(&ctx->link->dev);
	if (ret < 0)
		return ret;
	usleep_range(5000, 6000);

	ret = regulator_set_load(ctx->supplies[0].consumer,
				 ctx->supplies[0].init_load_uA);
	if (ret < 0)
		goto sleep_pinctrl;

	if (!ctx->vddi_enabled) {
		ret = regulator_enable(ctx->supplies[0].consumer);
		if (ret < 0)
			goto reset_vddi_load;
		ctx->vddi_enabled = true;
	}

	msleep(20);
	ret = regulator_set_load(ctx->supplies[1].consumer,
				 ctx->supplies[1].init_load_uA);
	if (ret < 0)
		goto disable_vddi;

	if (!ctx->vpnl_enabled) {
		ret = regulator_enable(ctx->supplies[1].consumer);
		if (ret < 0)
			goto disable_vddi;
		ctx->vpnl_enabled = true;
	}

	usleep_range(5000, 6000);
	return 0;

disable_vddi:
	/* Keep VDDI on if VPNL could not be disabled in the previous cycle. */
	if (ctx->vpnl_enabled)
		goto sleep_pinctrl;
	regulator_set_load(ctx->supplies[1].consumer, 0);
	regulator_set_load(ctx->supplies[0].consumer, 80);
	cleanup_ret = regulator_disable(ctx->supplies[0].consumer);
	if (!cleanup_ret)
		ctx->vddi_enabled = false;
	else
		dev_err(&ctx->link->dev, "Failed to disable VDDI: %d\n", cleanup_ret);
	goto sleep_pinctrl;

reset_vddi_load:
	regulator_set_load(ctx->supplies[0].consumer, 80);
sleep_pinctrl:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	cleanup_ret = pinctrl_pm_select_sleep_state(&ctx->link->dev);
	if (cleanup_ret)
		dev_err(&ctx->link->dev,
			"Failed to select sleep pinctrl state: %d\n", cleanup_ret);
	return ret;
}

static int sw43410_power_off(struct sw43410_panel *ctx)
{
	int ret = 0;
	int vddi_ret = 0;

	regulator_set_load(ctx->supplies[1].consumer, 0);
	if (ctx->vpnl_enabled) {
		ret = regulator_disable(ctx->supplies[1].consumer);
		if (ret)
			goto out;
		ctx->vpnl_enabled = false;
	}

	regulator_set_load(ctx->supplies[0].consumer, 80);
	if (ctx->vddi_enabled) {
		vddi_ret = regulator_disable(ctx->supplies[0].consumer);
		if (!vddi_ret)
			ctx->vddi_enabled = false;
	}

out:
	usleep_range(5000, 6000);

	return ret ? : vddi_ret;
}

static inline struct sw43410_panel *to_sw43410(struct drm_panel *panel)
{
	return container_of(panel, struct sw43410_panel, base);
}

static const u8 sw43410_dsc_config[] = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x0c,
	0x30, 0x05, 0xa0, 0x00, 0x10, 0x02, 0xd0, 0x02,
	0xd0, 0x02, 0x00, 0x02, 0x68, 0x00, 0x20, 0x01,
	0xbb, 0x00, 0x0a, 0x00, 0x0c, 0x06, 0x67, 0x04,
	0xc5, 0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20,
	0x00, 0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a,
	0x38, 0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79,
	0x7b, 0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09,
	0x40, 0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19,
	0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a,
	0xf6, 0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b,
	0xf4,
};

static void sw43410_write_dsc_config(struct mipi_dsi_multi_context *dsi_ctx,
				     u8 command)
{
	u8 data[1 + ARRAY_SIZE(sw43410_dsc_config)];

	data[0] = command;
	memcpy(&data[1], sw43410_dsc_config, ARRAY_SIZE(sw43410_dsc_config));
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, data, ARRAY_SIZE(data));
}

static const u8 sw43410_cc[] = {
	0xcc, 0x88, 0x0a, 0x4b, 0x6c, 0xff, 0x58, 0x60,
	0x60, 0x80, 0x60, 0x60, 0x80, 0x7a, 0x74, 0x6e,
	0x60, 0x79, 0x65, 0x60, 0x60, 0x68, 0x70, 0x58,
	0x87, 0x7a, 0x74, 0x6a, 0x60, 0x7a, 0x7a, 0x5c,
	0x6c,
};

static const u8 sw43410_cd[] = {
	0xcd, 0x6c, 0x74, 0x80, 0x7a, 0x79, 0x75, 0x6a,
	0x68, 0x7c, 0x83, 0x83, 0x83, 0x83, 0x8a, 0x8a,
	0x83, 0x83, 0x83, 0x83, 0x83, 0x83, 0x83, 0x83,
	0x83, 0x83, 0x83, 0x83, 0x83, 0x83, 0x83, 0x83,
	0x83,
};

static const u8 sw43410_ce[] = {
	0xce, 0x83, 0x83, 0x83, 0x83, 0x83, 0x83, 0x83,
	0x7a, 0x83, 0x83, 0x83, 0x83, 0x83, 0x7f, 0x7f,
	0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7e, 0x7e, 0x7e,
	0x7f, 0x7f, 0xf4, 0x00, 0x06, 0x02, 0x06, 0x11,
	0xe4,
};

static const u8 sw43410_cf[] = {
	0xcf, 0xef, 0xef, 0xef, 0xf6, 0x06, 0x00, 0x0a,
	0x81, 0xd3, 0xff, 0x4c, 0x50, 0x48, 0x48, 0x4c,
	0x50, 0x50, 0x4a, 0x45, 0x4e, 0x4c, 0x52, 0x54,
	0x54, 0x54, 0x58, 0x58, 0x68, 0x65, 0x6b, 0x53,
	0x5b,
};

static const u8 sw43410_d0[] = {
	0xd0, 0x50, 0x56, 0x62, 0x70, 0x72, 0x74, 0x7b,
	0x7b, 0x7f, 0x80, 0x7b, 0x70, 0x6c, 0x6c, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80,
};

static const u8 sw43410_d1[] = {
	0xd1, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f,
	0x7d, 0x7f, 0x7d, 0x7f, 0x7f, 0x7f, 0x7f, 0xfd,
	0x03,
};

static const u8 sw43410_d2[] = {
	0xd2, 0xff, 0xfd, 0x05, 0x13, 0xff, 0xe7, 0xf6,
	0x06, 0xf6, 0xf6, 0x00, 0x0a, 0x81, 0xd3, 0xff,
	0x48, 0x44, 0x44, 0x4e, 0x53, 0x52, 0x50, 0x50,
	0x4c, 0x60, 0x54, 0x50, 0x4c, 0x50, 0x4c, 0x56,
	0x5a,
};

static const u8 sw43410_d3[] = {
	0xd3, 0x62, 0x5f, 0x60, 0x5d, 0x64, 0x60, 0x70,
	0x63, 0x64, 0x65, 0x6f, 0x6d, 0x7e, 0x78, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80,
};

static const u8 sw43410_d4[] = {
	0xd4, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x7f, 0x7e, 0x7e, 0x7e, 0x7e, 0x7f, 0x7f, 0x7f,
	0x7f,
};

static const u8 sw43410_d5[] = {
	0xd5, 0x7f, 0x7f, 0x7d, 0xfd, 0x0c, 0x11, 0x0c,
	0x04, 0x06, 0xff, 0x08, 0x08, 0x08, 0xfb, 0xe9,
	0x00, 0x0a, 0x81, 0xd3, 0xff, 0x48, 0x46, 0x40,
	0x3a, 0x42, 0x42, 0x4c, 0x4c, 0x3c, 0x38, 0x38,
	0x44,
};

static const u8 sw43410_d6[] = {
	0xd6, 0x4d, 0x54, 0x46, 0x4a, 0x49, 0x58, 0x59,
	0x5d, 0x42, 0x38, 0x3a, 0x4a, 0x62, 0x74, 0x6c,
	0x68, 0x6d, 0x66, 0x74, 0x70, 0x60, 0x54, 0x54,
	0x64, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80,
};

static const u8 sw43410_d7[] = {
	0xd7, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x7f, 0x7f, 0x7f,
	0x7f,
};

static const u8 sw43410_d8[] = {
	0xd8, 0x7f, 0x7e, 0x7f, 0x7b, 0x7d, 0x7e, 0x7f,
	0x7f, 0xfd, 0xfb, 0xf4, 0xfb, 0x04, 0x11, 0xfd,
	0xe0, 0xe7, 0xed, 0xfd, 0x01,
};

static const u8 sw43410_ec[] = {
	0xec, 0x3f, 0x03, 0x01, 0x56, 0xab, 0xfc, 0x03,
	0x00, 0x55, 0xaa, 0xfc, 0x03, 0x00, 0x55, 0xaa,
	0xfc, 0x00, 0xff, 0x40, 0x80, 0xc0, 0x00, 0x40,
	0x80, 0xc0, 0x00, 0x40, 0x80, 0xc0, 0x00, 0x40,
	0x80,
};

static const u8 sw43410_ed[] = {
	0xed, 0xc0, 0x00, 0xed, 0x3f, 0x7e, 0xbd, 0xfb,
	0x3a, 0x79, 0xb8, 0xf7, 0x36, 0x75, 0xb4, 0xf2,
	0x31, 0x70, 0xaf, 0x00, 0xd0, 0x3d, 0x7a, 0xb7,
	0xf4, 0x31, 0x6e, 0xab, 0xe8, 0x26, 0x63, 0xa0,
	0xdd,
};

static const u8 sw43410_ee[] = { 0xee, 0x1a, 0x57, 0x94 };

static void sw43410_disable_locked(struct sw43410_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->link };
	int pinctrl_ret;

	lockdep_assert_held(&ctx->lock);
	ctx->ready = false;
	ctx->sunlight_enabled = false;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x0c, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca, 0x08, 0x88, 0x10, 0x0f);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 150);

	usleep_range(5000, 6000);
	pinctrl_ret = pinctrl_pm_select_sleep_state(&ctx->link->dev);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);

	if (dsi_ctx.accum_err)
		dev_err(&ctx->link->dev, "Failed to disable panel: %d\n",
			dsi_ctx.accum_err);
	if (pinctrl_ret)
		dev_err(&ctx->link->dev,
			"Failed to select sleep pinctrl state: %d\n",
			pinctrl_ret);
}

static int sw43410_disable(struct drm_panel *panel)
{
	struct sw43410_panel *ctx = to_sw43410(panel);

	mutex_lock(&ctx->lock);
	if (ctx->ready)
		sw43410_disable_locked(ctx);
	mutex_unlock(&ctx->lock);

	return 0;
}

static int sw43410_unprepare(struct drm_panel *panel)
{
	struct sw43410_panel *ctx = to_sw43410(panel);
	int ret;

	mutex_lock(&ctx->lock);
	ctx->ready = false;
	if (ctx->removing)
		goto unlock;

	ret = sw43410_power_off(ctx);
	if (ret)
		dev_err(&ctx->link->dev, "Failed to power off panel: %d\n", ret);

unlock:
	mutex_unlock(&ctx->lock);
	return 0;
}

static int sw43410_program(struct sw43410_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->link };
	struct drm_dsc_picture_parameter_set pps;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xac);
	mipi_dsi_compression_mode_ext_multi(&dsi_ctx, true,
					    MIPI_DSI_COMPRESSION_DSC, 1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0x08);
	sw43410_write_dsc_config(&dsi_ctx, 0xb9);
	sw43410_write_dsc_config(&dsi_ctx, 0xba);
	sw43410_write_dsc_config(&dsi_ctx, 0xbb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x01, 0x49, 0x0c,
				     0xff, 0x7f, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x0c, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x16, 0x29, 0xc0,
				     0x04, 0x78, 0xdf);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0x00, 0x00, 0x0c, 0x2f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x00, 0x00, 0x05, 0x9f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x00, 0x00, 0x0c, 0x2f);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xca);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x55);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_cc, ARRAY_SIZE(sw43410_cc));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_cd, ARRAY_SIZE(sw43410_cd));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_ce, ARRAY_SIZE(sw43410_ce));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_cf, ARRAY_SIZE(sw43410_cf));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d0, ARRAY_SIZE(sw43410_d0));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d1, ARRAY_SIZE(sw43410_d1));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d2, ARRAY_SIZE(sw43410_d2));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d3, ARRAY_SIZE(sw43410_d3));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d4, ARRAY_SIZE(sw43410_d4));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d5, ARRAY_SIZE(sw43410_d5));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d6, ARRAY_SIZE(sw43410_d6));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d7, ARRAY_SIZE(sw43410_d7));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_d8, ARRAY_SIZE(sw43410_d8));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_ec, ARRAY_SIZE(sw43410_ec));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_ed, ARRAY_SIZE(sw43410_ed));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, sw43410_ee, ARRAY_SIZE(sw43410_ee));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xac);

	ctx->link->mode_flags &= ~MIPI_DSI_MODE_LPM;
	drm_dsc_pps_payload_pack(&pps, ctx->link->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	ctx->link->mode_flags |= MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

static void sw43410_reset(struct sw43410_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	usleep_range(5000, 6000);
}

static int sw43410_enable(struct drm_panel *panel)
{
	struct sw43410_panel *ctx = to_sw43410(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->link };
	int ret;

	mutex_lock(&ctx->lock);
	if (ctx->removing) {
		ret = -ENODEV;
		goto unlock;
	}
	if (!panel->prepared) {
		ret = -EIO;
		goto unlock;
	}

	ctx->ready = false;
	sw43410_reset(ctx);
	ctx->first_frame_received = false;
	ctx->dim_enabled = false;

	ret = sw43410_program(ctx);
	if (ret < 0)
		goto disable;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xac);
	mipi_dsi_msleep(&dsi_ctx, 30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb8, 0x3d, 0x01, 0x1f,
				     0x01, 0xff, 0x3c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbf, 0x30, 0x0f, 0x06,
				     0x11, 0x22, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x03, 0x03,
				     0x33, 0x00, 0x01, 0x00, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0xec, 0x21, 0x23,
				     0x1f, 0x21, 0x24, 0x00, 0x00, 0x00,
				     0x6c, 0x26, 0x00, 0x00, 0x00, 0x08,
				     0x00, 0x84, 0x91, 0x91, 0x1d, 0x1d,
				     0x06, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe2, 0xfc, 0x0c, 0x30,
				     0x00, 0x00, 0x0a, 0xaa, 0x3b, 0xfc,
				     0x40, 0x44, 0x8e, 0x00, 0x00, 0xa4,
				     0x00, 0xb0, 0x01, 0x00, 0x10, 0x00,
				     0x10, 0x60, 0xb0, 0x00, 0x00, 0x00,
				     0x11, 0x23, 0x34, 0x46, 0x58);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe3, 0x02, 0x54, 0xf2,
				     0xad, 0xb2, 0xb4, 0xb0, 0xa8, 0xaf,
				     0xb8, 0x01, 0x20);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xac);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	ret = dsi_ctx.accum_err;
	if (ret < 0)
		goto disable;

	/* Keep the initialization brightness until the first image is complete. */
	ctx->applied_brightness = 1;
	ctx->ready = true;
	goto unlock;

disable:
	/* The panel core skips disable() when enable() fails. */
	sw43410_disable_locked(ctx);
unlock:
	mutex_unlock(&ctx->lock);
	return ret;
}

static int sw43410_prepare(struct drm_panel *panel)
{
	struct sw43410_panel *ctx = to_sw43410(panel);
	int ret;

	mutex_lock(&ctx->lock);
	ret = ctx->removing ? -ENODEV : sw43410_power_on(ctx);
	mutex_unlock(&ctx->lock);

	return ret;
}

static const struct drm_display_mode sw43410_mode = {
	.clock = (1440 + 168 + 4 + 88) * (3120 + 9 + 1 + 10) * 60 / 1000,
	.hdisplay = 1440,
	.hsync_start = 1440 + 168,
	.hsync_end = 1440 + 168 + 4,
	.htotal = 1440 + 168 + 4 + 88,
	.vdisplay = 3120,
	.vsync_start = 3120 + 9,
	.vsync_end = 3120 + 9 + 1,
	.vtotal = 3120 + 9 + 1 + 10,
	.width_mm = 65,
	.height_mm = 140,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int sw43410_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &sw43410_mode);
}

static void sw43410_write_display_control(struct mipi_dsi_multi_context *dsi_ctx,
					  bool dim_enabled, bool sunlight_enabled)
{
	u8 command[] = { 0x53, dim_enabled ? 0x4c : 0x0c,
			 sunlight_enabled ? 0x00 : 0x30 };

	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, command, sizeof(command));
}

static void sw43410_write_ace(struct mipi_dsi_multi_context *dsi_ctx, bool enable)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x55);
	if (enable) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0xc0, 0x05, 0x00,
					     0xc0, 0x05, 0x00, 0xc0, 0x05, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc2, 0x98,
					     0xff, 0xf9, 0xf3, 0xee, 0xe8, 0xe3, 0xdd, 0xd8,
					     0xd2, 0xcd, 0xc7, 0xc2, 0xbc, 0xb7, 0xb1, 0xac,
					     0xa6, 0xa1, 0x9b, 0x96, 0x90, 0x8b, 0x85, 0x80,
					     0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80);
	} else {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0xff, 0x07, 0x00,
					     0xff, 0x07, 0x00, 0xff, 0x07, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc2, 0xb8,
					     0xa6, 0xa6, 0xa6, 0xa5, 0xa4, 0xa1, 0x9f, 0x9c,
					     0x98, 0x94, 0x92, 0x8f, 0x8d, 0x8a, 0x88, 0x85,
					     0x84, 0x83, 0x82, 0x81, 0x81, 0x80, 0x80, 0x80,
					     0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80);
	}
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0xca);
}

static int sw43410_set_sunlight_locked(struct sw43410_panel *ctx, bool enable)
{
	struct mipi_dsi_device *dsi = ctx->link;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 control[] = { 0x55, enable ? 0x17 : 0x16, 0x29, 0xc0 };

	lockdep_assert_held(&ctx->lock);
	if (ctx->sunlight_enabled == enable)
		return 0;
	if (!ctx->ready || !ctx->first_frame_received || !ctx->applied_brightness)
		return -EAGAIN;
	if (enable && ctx->hbm_limited)
		return -EBUSY;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	/*
	 * Load the factory ACE curve before selecting it, and deselect it
	 * before restoring the default curve. Keep IRC compensation enabled
	 * as in the factory SDR path.
	 */
	if (enable)
		sw43410_write_ace(&dsi_ctx, true);
	sw43410_write_display_control(&dsi_ctx, ctx->dim_enabled, enable);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, control, sizeof(control));
	if (!enable)
		sw43410_write_ace(&dsi_ctx, false);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	if (!dsi_ctx.accum_err)
		ctx->sunlight_enabled = enable;
	return dsi_ctx.accum_err;
}

static ssize_t sunlight_enhancement_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct sw43410_panel *ctx = dev_get_drvdata(dev);
	bool enabled;

	mutex_lock(&ctx->lock);
	enabled = ctx->sunlight_enabled;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", enabled);
}

static ssize_t sunlight_enhancement_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct sw43410_panel *ctx = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ret = sw43410_set_sunlight_locked(ctx, enable);
	mutex_unlock(&ctx->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(sunlight_enhancement);

static struct attribute *sw43410_attrs[] = {
	&dev_attr_sunlight_enhancement.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sw43410);

static int sw43410_backlight_update_status(struct backlight_device *backlight)
{
	struct sw43410_panel *ctx = bl_get_data(backlight);
	struct mipi_dsi_device *dsi = ctx->link;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	bool blank = backlight_is_blank(backlight);
	u16 brightness;
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (!ctx->ready)
		goto unlock;
	if (!blank && !ctx->first_frame_received)
		goto unlock;

	if (blank && ctx->sunlight_enabled) {
		ret = sw43410_set_sunlight_locked(ctx, false);
		if (ret)
			dev_warn(&dsi->dev, "Failed to restore default ACE settings: %d\n", ret);
	}

	brightness = backlight_get_brightness(backlight);
	/* Stock MP blmap uses 7 for its lowest nonzero brightness indices. */
	if (!blank)
		brightness = max_t(u16, brightness, 7);
	if (ctx->hbm_limited)
		brightness = min_t(u16, brightness, 777);
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	/* Blanking must be immediate, rather than a hardware brightness ramp. */
	if (blank && ctx->dim_enabled) {
		sw43410_write_display_control(&dsi_ctx, false, ctx->sunlight_enabled);
		if (dsi_ctx.accum_err) {
			ret = dsi_ctx.accum_err;
			goto restore_mode;
		}
		ctx->dim_enabled = false;
	}
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	if (ret)
		goto restore_mode;
	ctx->applied_brightness = brightness;
	if (!blank && !ctx->dim_enabled) {
		/* Restore the initial target without a ramp, then enable BC DIM. */
		sw43410_write_display_control(&dsi_ctx, true, ctx->sunlight_enabled);
		ret = dsi_ctx.accum_err;
		if (!ret)
			ctx->dim_enabled = true;
	}

restore_mode:
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
unlock:
	mutex_unlock(&ctx->lock);
	return ret;
}

static int sw43410_first_frame(struct drm_panel *panel)
{
	struct sw43410_panel *ctx = to_sw43410(panel);

	mutex_lock(&ctx->lock);
	if (!ctx->ready || ctx->removing) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ctx->first_frame_received = true;
	mutex_unlock(&ctx->lock);

	/* Backlight core serializes the latest request before taking ctx->lock. */
	return backlight_update_status(panel->backlight);
}

static int sw43410_backlight_get_brightness(struct backlight_device *backlight)
{
	struct sw43410_panel *ctx = bl_get_data(backlight);
	int brightness;

	mutex_lock(&ctx->lock);
	brightness = ctx->ready ? ctx->applied_brightness : 0;
	mutex_unlock(&ctx->lock);

	return brightness;
}

static const struct backlight_ops sw43410_backlight_ops = {
	.update_status = sw43410_backlight_update_status,
	.get_brightness = sw43410_backlight_get_brightness,
};

static int sw43410_get_max_cooling_state(struct thermal_cooling_device *cdev,
					 unsigned long *state)
{
	*state = 1;
	return 0;
}

static int sw43410_get_cooling_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct sw43410_panel *ctx = cdev->devdata;

	mutex_lock(&ctx->lock);
	*state = ctx->hbm_limited;
	mutex_unlock(&ctx->lock);

	return 0;
}

static int sw43410_set_cooling_state(struct thermal_cooling_device *cdev,
				     unsigned long state)
{
	struct sw43410_panel *ctx = cdev->devdata;
	int ret;

	if (state > 1)
		return -EINVAL;

	mutex_lock(&ctx->lock);
	ctx->hbm_limited = state;
	if (state && ctx->sunlight_enabled) {
		ret = sw43410_set_sunlight_locked(ctx, false);
		if (ret)
			dev_warn(&ctx->link->dev, "Failed to disable ACE while hot: %d\n", ret);
	}
	mutex_unlock(&ctx->lock);

	return backlight_update_status(ctx->base.backlight);
}

static const struct thermal_cooling_device_ops sw43410_cooling_ops = {
	.get_max_state = sw43410_get_max_cooling_state,
	.get_cur_state = sw43410_get_cooling_state,
	.set_cur_state = sw43410_set_cooling_state,
};

static int sw43410_backlight_init(struct sw43410_panel *ctx)
{
	struct device *dev = &ctx->link->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		/* Stock MP blmap maps the default index 158 to 252. */
		.brightness = 252,
		.max_brightness = 1023,
	};

	ctx->base.backlight = devm_backlight_device_register(dev, dev_name(dev),
							     dev, ctx,
							     &sw43410_backlight_ops,
							     &props);
	if (IS_ERR(ctx->base.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->base.backlight),
				     "Failed to create backlight\n");

	return 0;
}

static const struct drm_panel_funcs sw43410_panel_funcs = {
	.prepare = sw43410_prepare,
	.enable = sw43410_enable,
	.first_frame = sw43410_first_frame,
	.disable = sw43410_disable,
	.unprepare = sw43410_unprepare,
	.get_modes = sw43410_get_modes,
};

static const struct of_device_id sw43410_of_match[] = {
	{ .compatible = "lg,sw43410" },
	{}
};
MODULE_DEVICE_TABLE(of, sw43410_of_match);

static int sw43410_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct sw43410_panel *ctx;
	struct thermal_cooling_device *cdev;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct sw43410_panel, base,
				   &sw43410_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(sw43410_supplies),
					    sw43410_supplies, &ctx->supplies);
	if (ret < 0)
		return ret;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->link = dsi;
	mutex_init(&ctx->lock);
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* The stock command-mode configuration does not force the clock lane HS. */
	dsi->mode_flags = MIPI_DSI_MODE_LPM |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT |
			  MIPI_DSI_MODE_FIXED_HS_RATE;
	dsi->hs_rate = 920145600;

	ret = sw43410_backlight_init(ctx);
	if (ret < 0)
		return ret;

	if (IS_ENABLED(CONFIG_THERMAL_OF) &&
	    of_property_present(dev->of_node, "#cooling-cells")) {
		cdev = devm_thermal_of_cooling_device_register(dev, 0, "sw43410-hbm",
							      ctx, &sw43410_cooling_ops);
		if (IS_ERR(cdev))
			return dev_err_probe(dev, PTR_ERR(cdev),
					     "Failed to register cooling device\n");
	}

	drm_panel_add(&ctx->base);

	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.scr_rev = 1;
	ctx->dsc.slice_height = 60;
	ctx->dsc.slice_width = 720;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->base);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void sw43410_remove(struct mipi_dsi_device *dsi)
{
	struct sw43410_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	mutex_lock(&ctx->lock);
	ctx->removing = true;
	ctx->ready = false;
	if (ctx->vpnl_enabled || ctx->vddi_enabled) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		ret = sw43410_power_off(ctx);
		if (ret)
			dev_err(&dsi->dev, "Failed to power off panel: %d\n", ret);
	}
	mutex_unlock(&ctx->lock);

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->base);
}

static struct mipi_dsi_driver sw43410_driver = {
	.probe = sw43410_probe,
	.remove = sw43410_remove,
	.driver = {
		.name = "panel-lg-sw43410",
		.of_match_table = sw43410_of_match,
		.dev_groups = sw43410_groups,
	},
};
module_mipi_dsi_driver(sw43410_driver);

MODULE_DESCRIPTION("LG SW43410 MIPI-DSI DSC panel");
MODULE_LICENSE("GPL");
