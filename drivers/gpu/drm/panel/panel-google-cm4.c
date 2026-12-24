// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google CM4 DSI command-mode AMOLED panel (Google Pixel 9 Pro)
 *
 * Brightness commands from Google's MIT-licensed panel driver
 * (google-modules/display/panels/caimito/panel-gs-cm4.c).
 *
 * The bootloader powers the panel on, initialises it (DSC, TE, gamma) and
 * leaves it running at 60 Hz. The driver takes it over as it is and only
 * sets its brightness: it never resets it, sleeps it or touches its
 * supplies, and nothing is sent at probe. Without the bootloader's
 * initialisation a panel stays dark; that is not handled.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * Google's normal range is 176..3271 (about 2 to 1250 nits); the levels up
 * to 4095 are high brightness mode (up to 2050 nits) and are left alone.
 */
#define CM4_MAX_BRIGHTNESS	3271
#define CM4_DEFAULT_BRIGHTNESS	1209
#define CM4_MIN_DBV_DEFAULT	176
/* Write Control Display: brightness control on, no HBM, no dimming */
#define CM4_WRCTRLD_BCTRL	0x20
/* time the panel needs after display off, as in Google's disable */
#define CM4_DISPLAY_OFF_MS	20

static unsigned int min_dbv = CM4_MIN_DBV_DEFAULT;
module_param(min_dbv, uint, 0644);
MODULE_PARM_DESC(min_dbv, "Lowest DBV written to the panel, 1..3271 (default 176); applies at the next brightness update");

struct cm4 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	/* serialises the backlight's writes */
	struct mutex lock;
	/* the panel is in display off, which display on (0x29) ends */
	bool display_off;
	/* WRCTRLD goes out before the first brightness write, once */
	bool bctrl_set;
};

static inline struct cm4 *to_cm4(struct drm_panel *panel)
{
	return container_of(panel, struct cm4, panel);
}

/*
 * The bootloader left the panel prepared and enabled, and these must leave
 * it so: nothing is reset, slept or initialised.
 */
static int cm4_prepare(struct drm_panel *panel)
{
	return 0;
}

static int cm4_enable(struct drm_panel *panel)
{
	return 0;
}

/*
 * Refused rather than ignored: a caller that wants the panel off or asleep
 * (gs-decon's sleep modes) is told it did not happen, and the panel stays
 * prepared and enabled.
 */
static int cm4_disable(struct drm_panel *panel)
{
	return -EOPNOTSUPP;
}

static int cm4_unprepare(struct drm_panel *panel)
{
	return -EOPNOTSUPP;
}

/* Google's 60 Hz mode: DRM_MODE_TIMING(60, 1280, 80, 24, 46, 2856, 12, 4, 28) */
static const struct drm_display_mode cm4_mode = {
	.clock = (1280 + 80 + 24 + 46) * (2856 + 12 + 4 + 28) * 60 / 1000,
	.hdisplay = 1280,
	.hsync_start = 1280 + 80,
	.hsync_end = 1280 + 80 + 24,
	.htotal = 1280 + 80 + 24 + 46,
	.vdisplay = 2856,
	.vsync_start = 2856 + 12,
	.vsync_end = 2856 + 12 + 4,
	.vtotal = 2856 + 12 + 4 + 28,
	.width_mm = 66,
	.height_mm = 147,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int cm4_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &cm4_mode);
	if (!mode)
		return 0;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_panel_funcs cm4_panel_funcs = {
	.prepare = cm4_prepare,
	.enable = cm4_enable,
	.disable = cm4_disable,
	.unprepare = cm4_unprepare,
	.get_modes = cm4_get_modes,
};

static int cm4_dcs_write(struct cm4 *ctx, u8 cmd, u8 val)
{
	ssize_t ret;

	ret = mipi_dsi_dcs_write(ctx->dsi, cmd, &val, 1);

	return ret < 0 ? ret : 0;
}

static int cm4_bl_update_status(struct backlight_device *bl)
{
	struct cm4 *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	/* levels below the normal range are as dim as it goes, not off */
	u16 dbv = max_t(u16, bl->props.brightness,
			clamp(READ_ONCE(min_dbv), 1U, (unsigned int)CM4_MAX_BRIGHTNESS));
	ssize_t ret;

	guard(mutex)(&ctx->lock);

	if (backlight_is_blank(bl)) {
		if (ctx->display_off)
			return 0;
		/* DBV 0 first, as pixel off alone left the panel lit */
		ret = mipi_dsi_dcs_set_display_brightness_large(dsi, 0);
		if (ret < 0)
			return ret;
		ret = mipi_dsi_dcs_set_display_off(dsi);
		if (ret < 0)
			return ret;
		msleep(CM4_DISPLAY_OFF_MS);
		ctx->display_off = true;
		return 0;
	}

	if (ctx->display_off) {
		ret = mipi_dsi_dcs_set_display_on(dsi);
		if (ret < 0)
			return ret;
		ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_ENTER_NORMAL_MODE, NULL, 0);
		if (ret < 0)
			return ret;
		ctx->display_off = false;
	}

	if (!ctx->bctrl_set) {
		ret = cm4_dcs_write(ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				    CM4_WRCTRLD_BCTRL);
		if (ret < 0)
			return ret;
		ctx->bctrl_set = true;
	}

	return mipi_dsi_dcs_set_display_brightness_large(dsi, dbv);
}

static const struct backlight_ops cm4_bl_ops = {
	.update_status = cm4_bl_update_status,
};

static int cm4_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = CM4_DEFAULT_BRIGHTNESS,
		.max_brightness = CM4_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct cm4 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct cm4, panel, &cm4_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* the bootloader left it out of sleep with the display on */
	ctx->panel.prepared = true;
	ctx->panel.enabled = true;
	ctx->panel.prepare_prev_first = true;

	/*
	 * Not tied to the drm_panel (panel.backlight): drm_panel_enable() and
	 * drm_panel_disable() would then write the brightness, and a disable
	 * would put the pixels off.
	 */
	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &cm4_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl), "failed to register backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void cm4_remove(struct mipi_dsi_device *dsi)
{
	struct cm4 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id cm4_of_match[] = {
	{ .compatible = "google,cm4" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, cm4_of_match);

static struct mipi_dsi_driver cm4_driver = {
	.probe = cm4_probe,
	.remove = cm4_remove,
	.driver = {
		.name = "panel-google-cm4",
		.of_match_table = cm4_of_match,
	},
};
module_mipi_dsi_driver(cm4_driver);

MODULE_DESCRIPTION("Google CM4 DSI command mode panel");
MODULE_LICENSE("GPL");
