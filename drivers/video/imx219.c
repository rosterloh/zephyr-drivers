/*
 * Copyright (c) 2022-2023 Circuit Valley
 * Copyright (c) 2024-2025 tinyVision.ai Inc.
 * Copyright (c) 2026 Richard Osterloh
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Out-of-tree fork of Zephyr's drivers/video/imx219.c, taken so the register
 * programming can be corrected against Raspberry Pi's kernel driver
 * (drivers/media/i2c/imx219.c) while bringing up the ESP32-P4 CSI-2 receiver.
 * It binds the same "sony,imx219" compatible, so select exactly one of
 * CONFIG_VIDEO_IMX219 (in-tree) and CONFIG_VIDEO_IMX219_OOT (this file).
 *
 * Divergences from the in-tree driver are each marked "OOT FIX:".
 */

#define DT_DRV_COMPAT sony_imx219

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/video.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#if defined(CONFIG_SHELL)
#include <zephyr/shell/shell.h>
#endif
#include <zephyr/sys/byteorder.h>
#include <zephyr/video/video.h>

#include "video_common.h"

LOG_MODULE_REGISTER(imx219, CONFIG_VIDEO_LOG_LEVEL);

#define IMX219_FULL_WIDTH  3280
#define IMX219_FULL_HEIGHT 2464
#define IMX219_CHIP_ID     0x0219

#define IMX219_REG8(addr)  ((addr) | VIDEO_REG_ADDR16_DATA8)
#define IMX219_REG16(addr) ((addr) | VIDEO_REG_ADDR16_DATA16_BE)

#define IMX219_CCI_CHIP_ID              IMX219_REG16(0x0000)
#define IMX219_CCI_SOFTWARE_RESET       IMX219_REG8(0x0103)
#define IMX219_CCI_MODE_SELECT          IMX219_REG8(0x0100)
#define IMX219_MODE_SELECT_STANDBY      0x00
#define IMX219_MODE_SELECT_STREAMING    0x01
#define IMX219_CCI_ANALOG_GAIN          IMX219_REG8(0x0157)
#define IMX219_ANALOG_GAIN_MIN          0
#define IMX219_ANALOG_GAIN_MAX          232
#define IMX219_ANALOG_GAIN_DEFAULT      IMX219_ANALOG_GAIN_MAX
#define IMX219_CCI_DIGITAL_GAIN         IMX219_REG16(0x0158)
#define IMX219_DIGITAL_GAIN_DEFAULT     256
#define IMX219_CCI_INTEGRATION_TIME     IMX219_REG16(0x015A)
#define IMX219_INTEGRATION_TIME_DEFAULT 100
#define IMX219_CCI_TESTPATTERN          IMX219_REG16(0x0600)
#define IMX219_CCI_TP_WINDOW_WIDTH      IMX219_REG16(0x0624)
#define IMX219_CCI_TP_WINDOW_HEIGHT     IMX219_REG16(0x0626)
#define IMX219_CCI_CSI_LANE_MODE        IMX219_REG8(0x0114)
#define IMX219_CCI_DPHY_CTRL            IMX219_REG8(0x0128)
#define IMX219_CCI_EXCK_FREQ            IMX219_REG16(0x012a)
#define IMX219_CCI_PREPLLCK_VT_DIV      IMX219_REG8(0x0304)
#define IMX219_CCI_PREPLLCK_OP_DIV      IMX219_REG8(0x0305)
#define IMX219_CCI_OPPXCK_DIV           IMX219_REG8(0x0309)
#define IMX219_CCI_VTPXCK_DIV           IMX219_REG8(0x0301)
#define IMX219_CCI_VTSYCK_DIV           IMX219_REG8(0x0303)
#define IMX219_CCI_OPSYCK_DIV           IMX219_REG8(0x030b)
#define IMX219_CCI_PLL_VT_MPY           IMX219_REG16(0x0306)
#define IMX219_CCI_PLL_OP_MPY           IMX219_REG16(0x030c)
#define IMX219_CCI_LINE_LENGTH_A        IMX219_REG16(0x0162)
#define IMX219_REG_CSI_DATA_FORMAT_A0   0x018c
#define IMX219_REG_CSI_DATA_FORMAT_A1   0x018d
#define IMX219_CCI_BINNING_MODE_H       IMX219_REG8(0x0174)
#define IMX219_CCI_BINNING_MODE_V       IMX219_REG8(0x0175)
#define IMX219_BINNING_NONE             0x00
#define IMX219_BINNING_X2_ANALOG        0x03
#define IMX219_CCI_ORIENTATION          IMX219_REG8(0x0172)
#define IMX219_CCI_FRM_LENGTH_A         IMX219_REG16(0x0160)
#define IMX219_CCI_X_ADD_STA_A          IMX219_REG16(0x0164)
#define IMX219_CCI_X_ADD_END_A          IMX219_REG16(0x0166)
#define IMX219_CCI_Y_ADD_STA_A          IMX219_REG16(0x0168)
#define IMX219_CCI_Y_ADD_END_A          IMX219_REG16(0x016a)
#define IMX219_CCI_X_OUTPUT_SIZE        IMX219_REG16(0x016c)
#define IMX219_CCI_Y_OUTPUT_SIZE        IMX219_REG16(0x016e)
#define IMX219_CCI_X_ODD_INC_A          IMX219_REG8(0x0170)
#define IMX219_CCI_Y_ODD_INC_A          IMX219_REG8(0x0171)
#define IMX219_CCI_DT_PEDESTAL          IMX219_REG16(0xD1EA)
#define IMX219_DT_PEDESTAL_DEFAULT      40

/*
 * OOT FIX: line and frame length follow Raspberry Pi's kernel driver. The
 * in-tree driver wrote LINE_LENGTH_A = 3448 once and FRM_LENGTH_A = height + 20
 * on every format change, so the frame rate was whatever that happened to give
 * (about 48 fps at 1080p) and set_frmival() changed nothing at all. RPi keeps
 * the line length at 3448 (3560 under analog binning, which needs the longer
 * line) and derives the frame length from the requested rate, never closer
 * than 32 lines to the output height.
 */
#define IMX219_LINE_LENGTH_DEFAULT       3448
#define IMX219_LINE_LENGTH_ANALOG_BINNED 3560
#define IMX219_VBLANK_MIN                32
#define IMX219_FRM_LENGTH_MAX            0xffff

/*
 * Pixel rate out of the VT PLL in imx219_fps_*_regs[]: INCK / PREPLLCK_VT_DIV *
 * PLL_VT_MPY / VTPXCK_DIV, times two for the sensor's two pixel pipelines.
 * 182.4 MHz from a 24 MHz INCK, matching IMX219_PIXEL_RATE in the RPi driver.
 */
#define IMX219_PIXEL_RATE(inck_hz) ((uint64_t)(inck_hz) / 3 * 57 / 5 * 2)

/*
 * OOT FIX: the format the sensor boots in. The in-tree driver used the caps
 * minimums (4x4), so anything that streamed without calling video_set_format()
 * first negotiated a 4x4 frame. 1640x1232 is the 2x2-binned full field of view
 * that the RPi driver and the PLL tables are built around. RAW10 rather than
 * RAW8, because RAW8 does not yet capture on the ESP32-P4 (zephyr-drivers#37).
 */
#define IMX219_DEFAULT_WIDTH       1640
#define IMX219_DEFAULT_HEIGHT      1232
#define IMX219_DEFAULT_PIXELFORMAT VIDEO_PIX_FMT_SBGGR10P

#define IMX219_2DL_LINK_FREQ 456000000
static const int64_t imx219_2dl_link_frequency[] = {
	IMX219_2DL_LINK_FREQ,
};

struct imx219_ctrls {
	struct video_ctrl exposure;
	struct video_ctrl brightness;
	struct video_ctrl analogue_gain;
	struct video_ctrl digital_gain;
	struct video_ctrl linkfreq;
	struct video_ctrl test_pattern;
};

struct imx219_data {
	struct imx219_ctrls ctrls;
	struct video_format fmt;
	bool analog_binning;
	int fps;
};

struct imx219_config {
	struct i2c_dt_spec i2c;
	uint32_t input_clk_hz;
};

/* Undocumented registers */
static const struct video_reg16 imx219_vendor_regs[] = {
	/* Enable access to registers from 0x3000 to 0x5fff */
	{0x30eb, 0x05},
	{0x30eb, 0x0c},
	{0x300a, 0xff},
	{0x300b, 0xff},
	{0x30eb, 0x05},
	{0x30eb, 0x09},

	/* Extra undocumented registers */
	{0x455e, 0x00},
	{0x471e, 0x4b},
	{0x4767, 0x0f},
	{0x4750, 0x14},
	{0x4540, 0x00},
	{0x47b4, 0x14},
	{0x4713, 0x30},
	{0x478b, 0x10},
	{0x478f, 0x10},
	{0x4793, 0x10},
	{0x4797, 0x0e},
	{0x479b, 0x0e},
};

/* Registers to crop down a resolution to a centered width and height */
static const struct video_reg imx219_init_regs[] = {
	/* MIPI configuration registers */
	{IMX219_CCI_CSI_LANE_MODE, 0x01}, /* 2 Lanes */
	{IMX219_CCI_DPHY_CTRL, 0x00},     /* Timing auto */

	/* Timing and format registers; line length and binning follow the format */
	{IMX219_CCI_X_ODD_INC_A, 1},
	{IMX219_CCI_Y_ODD_INC_A, 1},

	/* Custom defaults */
	{IMX219_CCI_DIGITAL_GAIN, IMX219_DIGITAL_GAIN_DEFAULT},
	{IMX219_CCI_ANALOG_GAIN, IMX219_ANALOG_GAIN_DEFAULT},
	{IMX219_CCI_INTEGRATION_TIME, IMX219_INTEGRATION_TIME_DEFAULT},
};

static const struct video_reg16 imx219_fmt_raw8_regs[] = {
	{IMX219_REG_CSI_DATA_FORMAT_A0, 8},
	{IMX219_REG_CSI_DATA_FORMAT_A1, 8},
};

static const struct video_reg16 imx219_fmt_raw10_regs[] = {
	{IMX219_REG_CSI_DATA_FORMAT_A0, 10},
	{IMX219_REG_CSI_DATA_FORMAT_A1, 10},
};

/* TODO the FPS registers are currently tuned for 1920x1080 cropped resolution */

/*
 * OOT FIX: OPPXCK_DIV (the output pixel clock divider) is a function of the CSI
 * payload bit depth, not of the frame rate, and used to be hardcoded to 10 in
 * both of these tables. Since imx219_init() runs set_frmival() after
 * set_fmt(), that silently forced RAW10 timing back on top of a RAW8 format:
 * the sensor then advertised 8-bit payloads while clocking pixels out for 10,
 * and no frame ever reached the receiver. It is written from imx219_set_fmt()
 * instead, next to the CSI_DATA_FORMAT registers it has to agree with.
 *
 * OOT FIX: the PLL table now matches imx219_2lane_regs[] in the Raspberry Pi
 * kernel driver, so the sensor actually transmits at the link frequency this
 * driver advertises.
 *
 * The in-tree table used PLL_OP_MPY = 50 with PREPLLCK_OP_DIV = 3 and
 * OPSYCK_DIV = 1, i.e. 24 MHz / 3 * 50 = 400 Mbps per lane, while
 * VIDEO_CID_LINK_FREQ advertises 456 MHz (= 912 Mbps per lane). Any CSI
 * receiver that trusts the advertised value - as it must, that being the only
 * thing exported - programs its D-PHY for a frequency range the link is
 * nowhere near. PLL_OP_MPY = 114 gives 24 / 3 * 114 = 912 Mbps, which matches.
 *
 * PLL_VT_MPY and VTPXCK_DIV come from the same kernel table (57 and 5); the
 * in-tree values of 30/4 were part of the "tuned for 1920x1080" approximation
 * that its own comment flags as provisional.
 */
/* clang-format off */
static const struct video_reg imx219_fps_30_regs[] = {
	{IMX219_CCI_PREPLLCK_VT_DIV, 0x03},	/* Auto */
	{IMX219_CCI_PREPLLCK_OP_DIV, 0x03},	/* Auto */
	{IMX219_CCI_VTPXCK_DIV, 5},
	{IMX219_CCI_VTSYCK_DIV, 1},
	{IMX219_CCI_OPSYCK_DIV, 1},
	{IMX219_CCI_PLL_VT_MPY, 57},
	{IMX219_CCI_PLL_OP_MPY, 114},		/* 24/3*114 = 912 Mbps/lane */
};
/* clang-format on */

/* clang-format off */
static const struct video_reg imx219_fps_15_regs[] = {
	{IMX219_CCI_PREPLLCK_VT_DIV, 0x03},	/* Auto */
	{IMX219_CCI_PREPLLCK_OP_DIV, 0x03},	/* Auto */
	{IMX219_CCI_VTPXCK_DIV, 5},
	{IMX219_CCI_VTSYCK_DIV, 1},
	{IMX219_CCI_OPSYCK_DIV, 1},
	{IMX219_CCI_PLL_VT_MPY, 57},
	{IMX219_CCI_PLL_OP_MPY, 114},		/* 24/3*114 = 912 Mbps/lane */
};
/* clang-format on */

enum {
	IMX219_RAW8_FULL_FRAME,
	IMX219_RAW10_FULL_FRAME,
};

/* TODO switch to video_set_selection() API for cropping instead */
static const struct video_format_cap imx219_fmts[] = {
	[IMX219_RAW8_FULL_FRAME] =
		{
			.pixelformat = VIDEO_PIX_FMT_SBGGR8,
			.width_min = 4,
			.width_max = IMX219_FULL_WIDTH,
			.width_step = 4,
			.height_min = 4,
			.height_max = IMX219_FULL_HEIGHT,
			.height_step = 4,
		},
	[IMX219_RAW10_FULL_FRAME] =
		{
			.pixelformat = VIDEO_PIX_FMT_SBGGR10P,
			.width_min = 4,
			.width_max = IMX219_FULL_WIDTH,
			.width_step = 4,
			.height_min = 4,
			.height_max = IMX219_FULL_HEIGHT,
			.height_step = 4,
		},
	{0},
};

/*
 * Program LINE_LENGTH_A and FRM_LENGTH_A for the current format and frame rate.
 * Called from both set_fmt() and set_frmival(), since the frame length depends
 * on the output height as well as on the rate.
 */
static int imx219_write_timing(const struct device *dev)
{
	const struct imx219_config *cfg = dev->config;
	struct imx219_data *drv_data = dev->data;
	uint32_t line_length = drv_data->analog_binning ? IMX219_LINE_LENGTH_ANALOG_BINNED
							: IMX219_LINE_LENGTH_DEFAULT;
	uint32_t fll_min = drv_data->fmt.height + IMX219_VBLANK_MIN;
	uint64_t fll = fll_min;
	int ret;

	if (drv_data->fps > 0) {
		fll = IMX219_PIXEL_RATE(cfg->input_clk_hz) /
		      ((uint64_t)line_length * drv_data->fps);
	}

	if (fll < fll_min) {
		LOG_WRN("%d fps is too fast for %u lines, limited by FRM_LENGTH_A = %u",
			drv_data->fps, drv_data->fmt.height, fll_min);
		fll = fll_min;
	}

	fll = MIN(fll, IMX219_FRM_LENGTH_MAX);

	ret = video_write_cci_reg(&cfg->i2c, IMX219_CCI_LINE_LENGTH_A, line_length);
	if (ret < 0) {
		return ret;
	}

	return video_write_cci_reg(&cfg->i2c, IMX219_CCI_FRM_LENGTH_A, (uint32_t)fll);
}

static int imx219_set_fmt(const struct device *dev, struct video_format *fmt)
{
	const struct imx219_config *cfg = dev->config;
	struct imx219_data *drv_data = dev->data;
	uint32_t bin;
	uint32_t crop_w;
	uint32_t crop_h;
	uint8_t bin_mode;
	size_t idx;
	int ret;

	ret = video_format_caps_index(imx219_fmts, fmt, &idx);
	if (ret < 0) {
		LOG_ERR("Format requested '%s' %ux%u not supported",
			VIDEO_FOURCC_TO_STR(fmt->pixelformat), fmt->width, fmt->height);
		return -ENOTSUP;
	}

	if (fmt->width != imx219_fmts[idx].width_min &&
	    (fmt->width - imx219_fmts[idx].width_min) % imx219_fmts[idx].width_step != 0) {
		LOG_ERR("Unsupported width %u requested", fmt->width);
		return -EINVAL;
	}

	if (fmt->height != imx219_fmts[idx].height_min &&
	    (fmt->height - imx219_fmts[idx].height_min) % imx219_fmts[idx].height_step != 0) {
		LOG_ERR("Unsupported height %u requested", fmt->height);
		return -EINVAL;
	}

	/*
	 * OOT FIX: bin 2x2 whenever the output fits in half the array on both
	 * axes, and crop output x binning around the centre, as the RPi driver
	 * does. The in-tree driver never enabled binning, so every mode was a
	 * binning-1 centre crop: its 1640x1232 was the middle quarter of the
	 * sensor rather than the full field of view. Both axes always use the same
	 * factor so pixels stay square: 1920x1080 fits twice into the array's
	 * height but not its width, and binning only the height would squash it.
	 */
	bin = MIN(MIN(IMX219_FULL_WIDTH / fmt->width, IMX219_FULL_HEIGHT / fmt->height), 2U);
	bin_mode = bin == 2 ? IMX219_BINNING_X2_ANALOG : IMX219_BINNING_NONE;
	crop_w = fmt->width * bin;
	crop_h = fmt->height * bin;

	struct video_reg crop_regs[] = {
		/* Image crop size */
		{IMX219_CCI_X_ADD_STA_A, (IMX219_FULL_WIDTH - crop_w) / 2},
		{IMX219_CCI_X_ADD_END_A, (IMX219_FULL_WIDTH + crop_w) / 2 - 1},
		{IMX219_CCI_Y_ADD_STA_A, (IMX219_FULL_HEIGHT - crop_h) / 2},
		{IMX219_CCI_Y_ADD_END_A, (IMX219_FULL_HEIGHT + crop_h) / 2 - 1},

		/* Binning from the crop down to the output size */
		{IMX219_CCI_BINNING_MODE_H, bin_mode},
		{IMX219_CCI_BINNING_MODE_V, bin_mode},

		/* Update the output resolution */
		{IMX219_CCI_X_OUTPUT_SIZE, fmt->width},
		{IMX219_CCI_Y_OUTPUT_SIZE, fmt->height},

		/* Test pattern size */
		{IMX219_CCI_TP_WINDOW_WIDTH, fmt->width},
		{IMX219_CCI_TP_WINDOW_HEIGHT, fmt->height}};

	/* Select the base resolution and imaging mode */
	switch (idx) {
	case IMX219_RAW8_FULL_FRAME:
		ret = video_write_cci_multiregs16(&cfg->i2c, imx219_fmt_raw8_regs,
						  ARRAY_SIZE(imx219_fmt_raw8_regs));
		if (ret == 0) {
			ret = video_write_cci_reg(&cfg->i2c, IMX219_CCI_OPPXCK_DIV, 8);
		}
		break;
	case IMX219_RAW10_FULL_FRAME:
		ret = video_write_cci_multiregs16(&cfg->i2c, imx219_fmt_raw10_regs,
						  ARRAY_SIZE(imx219_fmt_raw10_regs));
		if (ret == 0) {
			ret = video_write_cci_reg(&cfg->i2c, IMX219_CCI_OPPXCK_DIV, 10);
		}
		break;
	default:
		CODE_UNREACHABLE;
		return -EINVAL;
	}
	if (ret < 0) {
		return ret;
	}

	/* Apply a crop window on top of it */
	ret = video_write_cci_multiregs(&cfg->i2c, crop_regs, ARRAY_SIZE(crop_regs));
	if (ret < 0) {
		return ret;
	}

	fmt->pitch = fmt->width * video_bits_per_pixel(fmt->pixelformat) / BITS_PER_BYTE;
	drv_data->fmt = *fmt;
	drv_data->analog_binning = bin_mode == IMX219_BINNING_X2_ANALOG;

	return imx219_write_timing(dev);
}

static int imx219_get_fmt(const struct device *dev, struct video_format *fmt)
{
	struct imx219_data *drv_data = dev->data;

	*fmt = drv_data->fmt;

	return 0;
}

static int imx219_get_caps(const struct device *dev, struct video_caps *caps)
{
	if (caps->type != VIDEO_BUF_TYPE_OUTPUT) {
		LOG_ERR("Only output buffers supported");
		return -EINVAL;
	}

	caps->format_caps = imx219_fmts;

	return 0;
}

enum {
	IMX219_30FPS_IDX,
	IMX219_15FPS_IDX,
};

enum {
	IMX219_30FPS = 30,
	IMX219_15FPS = 15,
};

static const uint32_t imx219_framerates[] = {
	[IMX219_30FPS_IDX] = IMX219_30FPS,
	[IMX219_15FPS_IDX] = IMX219_15FPS,
};

static int imx219_enum_frmival(const struct device *dev, struct video_frmival_enum *fie)
{
	if (fie->index >= ARRAY_SIZE(imx219_framerates)) {
		return -EINVAL;
	}

	fie->type = VIDEO_FRMIVAL_TYPE_DISCRETE;
	fie->discrete.numerator = 1;
	fie->discrete.denominator = imx219_framerates[fie->index];

	return 0;
}

static int imx219_set_frmival(const struct device *dev, struct video_frmival *frmival)
{
	const struct imx219_config *cfg = dev->config;
	struct imx219_data *drv_data = dev->data;
	struct video_frmival_enum fie = {
		.discrete = *frmival,
		.type = VIDEO_FRMIVAL_TYPE_DISCRETE,
		.format = &drv_data->fmt,
	};
	int ret;

	ret = video_closest_frmival(dev, &fie);
	if (ret < 0) {
		return ret;
	}

	switch (fie.index) {
	case IMX219_30FPS_IDX:
		ret = video_write_cci_multiregs(&cfg->i2c, imx219_fps_30_regs,
						ARRAY_SIZE(imx219_fps_30_regs));
		break;
	case IMX219_15FPS_IDX:
		ret = video_write_cci_multiregs(&cfg->i2c, imx219_fps_15_regs,
						ARRAY_SIZE(imx219_fps_15_regs));
		break;
	default:
		CODE_UNREACHABLE;
		return -EINVAL;
	}

	if (ret < 0) {
		return ret;
	}

	drv_data->fps = imx219_framerates[fie.index];

	ret = imx219_write_timing(dev);
	if (ret < 0) {
		return ret;
	}

	frmival->numerator = 1;
	frmival->denominator = drv_data->fps;

	return 0;
}

static int imx219_get_frmival(const struct device *dev, struct video_frmival *frmival)
{
	struct imx219_data *drv_data = dev->data;

	frmival->numerator = 1;
	frmival->denominator = drv_data->fps;

	return 0;
}

static int imx219_set_stream(const struct device *dev, bool on, enum video_buf_type type)
{
	const struct imx219_config *cfg = dev->config;
	int ret;

	if (type != VIDEO_BUF_TYPE_OUTPUT) {
		LOG_ERR("Only output buffers supported");
		return -EINVAL;
	}

	ret = video_write_cci_reg(&cfg->i2c, IMX219_CCI_MODE_SELECT,
				  on ? IMX219_MODE_SELECT_STREAMING : IMX219_MODE_SELECT_STANDBY);
	if (ret < 0 || !on) {
		return ret;
	}

	return 0;
}

static int imx219_set_ctrl(const struct device *dev, unsigned int cid)
{
	const struct imx219_config *cfg = dev->config;
	struct imx219_data *drv_data = dev->data;
	struct imx219_ctrls *ctrls = &drv_data->ctrls;

	switch (cid) {
	case VIDEO_CID_EXPOSURE:
		/* Values for normal frame rate, different range for low frame rate mode */
		return video_write_cci_reg(&cfg->i2c, IMX219_CCI_INTEGRATION_TIME,
					   ctrls->exposure.val);
	case VIDEO_CID_ANALOGUE_GAIN:
		return video_write_cci_reg(&cfg->i2c, IMX219_CCI_ANALOG_GAIN,
					   ctrls->analogue_gain.val);
	case VIDEO_CID_GAIN:
		return video_write_cci_reg(&cfg->i2c, IMX219_CCI_DIGITAL_GAIN,
					   ctrls->digital_gain.val);
	case VIDEO_CID_BRIGHTNESS:
		return video_write_cci_reg(&cfg->i2c, IMX219_CCI_DT_PEDESTAL,
					   ctrls->brightness.val);
	case VIDEO_CID_TEST_PATTERN:
		return video_write_cci_reg(&cfg->i2c, IMX219_CCI_TESTPATTERN,
					   ctrls->test_pattern.val);
	default:
		LOG_WRN("Control not supported");
		return -ENOTSUP;
	}
}

static DEVICE_API(video, imx219_driver_api) = {
	.set_stream = imx219_set_stream,
	.set_ctrl = imx219_set_ctrl,
	.set_format = imx219_set_fmt,
	.get_format = imx219_get_fmt,
	.get_caps = imx219_get_caps,
	.set_frmival = imx219_set_frmival,
	.get_frmival = imx219_get_frmival,
	.enum_frmival = imx219_enum_frmival,
};

static const char *const imx219_test_pattern_menu[] = {
	"Off",
	"Solid color",
	"100% color bars",
	"Fade to grey color bar",
	"PN9",
	"16 split color bar",
	"16 split inverted color bar",
	"Column counter",
	"Inverted column counter",
	"PN31",
	NULL,
};

static int imx219_init_ctrls(const struct device *dev)
{
	struct imx219_data *drv_data = dev->data;
	struct imx219_ctrls *ctrls = &drv_data->ctrls;
	int ret;

	ctrls->exposure = (struct video_ctrl){
		.id = VIDEO_CID_EXPOSURE,
		.range = {.min = 0x0000, .max = 0xffff, .def = IMX219_INTEGRATION_TIME_DEFAULT},
	};
	ret = video_register_ctrl(&ctrls->exposure, dev);
	if (ret < 0) {
		return ret;
	}

	ctrls->brightness = (struct video_ctrl){
		.id = VIDEO_CID_BRIGHTNESS,
		.range = {.min = 0x00, .max = 0x3ff, .def = IMX219_DT_PEDESTAL_DEFAULT},
	};
	ret = video_register_ctrl(&ctrls->brightness, dev);
	if (ret < 0) {
		return ret;
	}

	ctrls->analogue_gain = (struct video_ctrl){
		.id = VIDEO_CID_ANALOGUE_GAIN,
		.range = {.min = IMX219_ANALOG_GAIN_MIN,
			  .max = IMX219_ANALOG_GAIN_MAX,
			  .def = IMX219_ANALOG_GAIN_DEFAULT},
	};
	ret = video_register_ctrl(&ctrls->analogue_gain, dev);
	if (ret < 0) {
		return ret;
	}

	ctrls->digital_gain = (struct video_ctrl){
		.id = VIDEO_CID_DIGITAL_GAIN,
		.range = {.min = 0x000, .max = 0xfff, .def = IMX219_DIGITAL_GAIN_DEFAULT},
	};
	ret = video_register_ctrl(&ctrls->digital_gain, dev);
	if (ret < 0) {
		return ret;
	}

	ctrls->linkfreq = (struct video_ctrl){
		.id = VIDEO_CID_LINK_FREQ,
		.flags = VIDEO_CTRL_FLAG_READ_ONLY,
		.range = {.max = ARRAY_SIZE(imx219_2dl_link_frequency) - 1},
		.int_menu = imx219_2dl_link_frequency,
	};
	ret = video_register_ctrl(&ctrls->linkfreq, dev);
	if (ret < 0) {
		return ret;
	}

	ctrls->test_pattern = (struct video_ctrl){
		.id = VIDEO_CID_TEST_PATTERN,
		.menu = imx219_test_pattern_menu,
	};

	return video_register_ctrl(&ctrls->test_pattern, dev);
}

static int imx219_set_input_clk(const struct device *dev, uint32_t rate_hz)
{
	const struct imx219_config *cfg = dev->config;

	if (rate_hz < MHZ(6) || rate_hz > MHZ(27) || rate_hz % MHZ(1) != 0) {
		LOG_ERR("Unsupported INCK freq (%d Hz)", rate_hz);
		return -EINVAL;
	}

	return video_write_cci_reg(&cfg->i2c, IMX219_CCI_EXCK_FREQ, (rate_hz / MHZ(1)) << 8);
}

static int imx219_init(const struct device *dev)
{
	const struct imx219_config *cfg = dev->config;
	struct video_format fmt = {
		.type = VIDEO_BUF_TYPE_OUTPUT,
		.width = IMX219_DEFAULT_WIDTH,
		.height = IMX219_DEFAULT_HEIGHT,
		.pixelformat = IMX219_DEFAULT_PIXELFORMAT,
	};
	struct video_frmival frmival = {
		.numerator = 1,
		.denominator = IMX219_15FPS,
	};
	uint32_t reg;
	int ret;

	if (!device_is_ready(cfg->i2c.bus)) {
		LOG_ERR("I2C device %s is not ready", cfg->i2c.bus->name);
		return -ENODEV;
	}

	k_sleep(K_MSEC(1));

	ret = video_write_cci_reg(&cfg->i2c, IMX219_CCI_SOFTWARE_RESET, 1);
	if (ret < 0) {
		return ret;
	}

	k_sleep(K_MSEC(6)); /* t5 */

	ret = video_read_cci_reg(&cfg->i2c, IMX219_CCI_CHIP_ID, &reg);
	if (ret < 0) {
		return ret;
	}

	if (reg != IMX219_CHIP_ID) {
		LOG_ERR("Wrong chip ID 0x%04x instead of 0x%04x", reg, IMX219_CHIP_ID);
		return -ENODEV;
	}

	ret = imx219_set_input_clk(dev, cfg->input_clk_hz);
	if (ret < 0) {
		return ret;
	}

	ret = video_write_cci_multiregs16(&cfg->i2c, imx219_vendor_regs,
					  ARRAY_SIZE(imx219_vendor_regs));
	if (ret < 0) {
		return ret;
	}

	ret = video_write_cci_multiregs(&cfg->i2c, imx219_init_regs, ARRAY_SIZE(imx219_init_regs));
	if (ret < 0) {
		return ret;
	}

	ret = imx219_set_fmt(dev, &fmt);
	if (ret < 0) {
		return ret;
	}

	ret = imx219_set_frmival(dev, &frmival);
	if (ret < 0) {
		return ret;
	}

	return imx219_init_ctrls(dev);
}

#if defined(CONFIG_SHELL)
/*
 * Read back what the sensor actually holds, to separate "the sensor is not
 * transmitting" from "the receiver cannot see it". Everything else in this
 * bring-up is inferred; these are the sensor's own registers.
 */
static int cmd_imx219_regs(const struct shell *sh, size_t argc, char **argv)
{
	static const struct i2c_dt_spec i2c = I2C_DT_SPEC_GET(DT_NODELABEL(imx219));
	static const struct {
		const char *name;
		uint32_t reg;
		const char *note;
	} regs[] = {
		{"CHIP_ID", IMX219_CCI_CHIP_ID, "expect 0x0219"},
		{"MODE_SELECT", IMX219_CCI_MODE_SELECT, "1 = streaming, 0 = standby"},
		{"CSI_LANE_MODE", IMX219_CCI_CSI_LANE_MODE, "1 = 2-lane"},
		{"EXCK_FREQ", IMX219_CCI_EXCK_FREQ, "MHz << 8, expect 0x1800"},
		{"PREPLLCK_OP_DIV", IMX219_CCI_PREPLLCK_OP_DIV, "expect 3"},
		{"PLL_OP_MPY", IMX219_CCI_PLL_OP_MPY, "expect 114 for 912 Mbps"},
		{"OPSYCK_DIV", IMX219_CCI_OPSYCK_DIV, "expect 1"},
		{"OPPXCK_DIV", IMX219_CCI_OPPXCK_DIV, "8 for RAW8, 10 for RAW10"},
		{"CSI_DATA_FORMAT_A", IMX219_REG16(0x018c), "expect 0x0a0a for RAW10"},
	};

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	for (size_t i = 0; i < ARRAY_SIZE(regs); i++) {
		uint32_t val = 0;
		int ret = video_read_cci_reg(&i2c, regs[i].reg, &val);

		if (ret < 0) {
			shell_error(sh, "%-18s read failed (%d)", regs[i].name, ret);
		} else {
			shell_print(sh, "%-18s = 0x%04x (%u)   %s", regs[i].name, val, val,
				    regs[i].note);
		}
	}

	return 0;
}
SHELL_CMD_REGISTER(imx219_regs, NULL, "Read back IMX219 configuration over I2C", cmd_imx219_regs);
#endif /* CONFIG_SHELL */

#define IMX219_INIT(n)                                                                             \
	static struct imx219_data imx219_data_##n;                                                 \
                                                                                                   \
	static const struct imx219_config imx219_cfg_##n = {                                       \
		.i2c = I2C_DT_SPEC_INST_GET(n),                                                    \
		.input_clk_hz = DT_INST_PROP_BY_PHANDLE(n, clocks, clock_frequency),               \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, &imx219_init, NULL, &imx219_data_##n, &imx219_cfg_##n,            \
			      POST_KERNEL, CONFIG_VIDEO_INIT_PRIORITY, &imx219_driver_api);        \
                                                                                                   \
	VIDEO_DEVICE_DEFINE(imx219_##n, DEVICE_DT_INST_GET(n), NULL);

DT_INST_FOREACH_STATUS_OKAY(IMX219_INIT)
