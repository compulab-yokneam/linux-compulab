// SPDX-License-Identifier: GPL-2.0-only
/*
 * AR0830 linear RAW10 driver for the i.MX8MP/i.MX95 libcamera pipelines.
 * Copyright 2026 CompuLab Ltd.
 *
 * Uses the board-proven VVCAM linear sequencer, with standard V4L2 controls.
 * The gain register separates coarse analogue (3 dB) and fine digital
 * (0.375 dB) steps, as in Laurent Pinchart's AR0830 development driver.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>

#include "ar0830-libcamera-regs.h"

#define AR0830_CHIP_ID_REG	CCI_REG16(0x0016)
#define AR0830_CHIP_ID		0x0553
#define AR0830_MODE_SELECT	CCI_REG8(0x0100)
#define AR0830_FRAME_LENGTH	CCI_REG16(0x0340)
#define AR0830_EXPOSURE		CCI_REG16(0x0202)
#define AR0830_GAIN		CCI_REG16(0x3062)
#define AR0830_FRAME_LENGTH_MIN	2216
#define AR0830_FRAME_LENGTH_MAX	65535
#define AR0830_EXPOSURE_MARGIN	320
#define AR0830_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10

struct ar0830_mode {
	u32 width;
	u32 height;
	u32 left;
	u32 top;
	u32 line_length;
	u32 op_multiplier;
	u32 link_freq_index;
};

/* Keep the proven crop as default; full-array mode needs the faster link. */
static const struct ar0830_mode ar0830_modes[] = {
	{ 1920, 1080, 968, 548, 9024, 120, 0 },
	{ 3840, 2160, 8, 8, 9024, 150, 1 },
};

static const char * const ar0830_supply_names[] = { "vana", "vdig", "vif" };
static const char * const ar0830_test_patterns[] = {
	"Disabled", "Solid Colour", "Colour Bars", "Fade to Grey", "PN9",
};

struct ar0830 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ar0830_supply_names)];
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *again;
	struct v4l2_ctrl *dgain;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	s64 link_freqs[2];
	unsigned int num_modes;
	struct v4l2_ctrl *link_freq;
	u64 pixel_rate;
	bool streaming;
};

static struct ar0830 *to_ar0830(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ar0830, sd);
}

static struct device *ar0830_dev(struct ar0830 *sensor)
{
	return sensor->sd.dev;
}

static void ar0830_fill_format(struct v4l2_mbus_framefmt *fmt,
			       const struct ar0830_mode *mode)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = AR0830_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ar0830_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	ar0830_fill_format(v4l2_subdev_state_get_format(state, 0),
			   &ar0830_modes[0]);
	return 0;
}

static int ar0830_enum_code(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = AR0830_MBUS_CODE;
	return 0;
}

static int ar0830_enum_size(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->pad || fse->code != AR0830_MBUS_CODE ||
	    fse->index >= to_ar0830(sd)->num_modes)
		return -EINVAL;
	fse->min_width = ar0830_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ar0830_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int ar0830_set_format(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *format)
{
	struct ar0830 *sensor = to_ar0830(sd);
	const struct ar0830_mode *mode;
	u32 hblank, vblank;
	int ret;

	if (format->pad)
		return -EINVAL;
	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE && sensor->streaming)
		return -EBUSY;

	mode = v4l2_find_nearest_size(ar0830_modes, sensor->num_modes,
				      width, height, format->format.width,
				      format->format.height);
	ar0830_fill_format(&format->format, mode);
	*v4l2_subdev_state_get_format(state, 0) = format->format;
	if (format->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return 0;

	hblank = mode->line_length - mode->width;
	vblank = AR0830_FRAME_LENGTH_MIN - mode->height;
	__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(sensor->vblank, vblank,
				 AR0830_FRAME_LENGTH_MAX - mode->height, 1,
				 vblank);
	/* Reset the frame length to the mode default when changing formats. */
	ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	if (ret)
		return ret;
	/* Refresh the exposure limit even if VBLANK did not change. */
	__v4l2_ctrl_modify_range(sensor->exposure, 1,
				 mode->height + vblank - AR0830_EXPOSURE_MARGIN,
				 1, 100);
	return __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
}

static int ar0830_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct ar0830 *sensor = to_ar0830(sd);
	const struct v4l2_mbus_framefmt *fmt;
	const struct ar0830_mode *mode;

	if (sel->pad)
		return -EINVAL;
	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = v4l2_find_nearest_size(ar0830_modes, sensor->num_modes,
				      width, height, fmt->width, fmt->height);

	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect) { 0, 0, 3856, 2176 };
		break;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = (struct v4l2_rect) { 8, 8, 3840, 2160 };
		break;
	case V4L2_SEL_TGT_CROP:
		sel->r = (struct v4l2_rect) {
			mode->left, mode->top, mode->width, mode->height,
		};
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int ar0830_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ar0830 *sensor = container_of(ctrl->handler, struct ar0830, ctrls);
	struct device *dev = ar0830_dev(sensor);
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&sensor->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);
	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = __v4l2_ctrl_modify_range(sensor->exposure, 1,
			fmt->height + ctrl->val - AR0830_EXPOSURE_MARGIN, 1, 100);
		if (ret)
			return ret;
	}

	/* Controls are restored after the sequencer at stream start. */
	ret = pm_runtime_get_if_in_use(dev);
	if (ret <= 0)
		return ret < 0 ? ret : 0;

	/* CCI expects a zero error accumulator after a positive PM get. */
	ret = 0;
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, AR0830_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(sensor->regmap, AR0830_GAIN,
			  (sensor->again->val << 3) | sensor->dgain->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, AR0830_FRAME_LENGTH,
			  fmt->height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(sensor->regmap, CCI_REG16(0x0600), ctrl->val, &ret);
		break;
	}
	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops ar0830_ctrl_ops = {
	.s_ctrl = ar0830_set_ctrl,
};

static int ar0830_init_controls(struct ar0830 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 12);
	if (ret)
		return ret;
	/* Limit coarse gain to 27 dB; higher table zones use digital gain. */
	sensor->again = v4l2_ctrl_new_std(hdl, &ar0830_ctrl_ops,
					 V4L2_CID_ANALOGUE_GAIN, 0, 9, 1, 0);
	sensor->dgain = v4l2_ctrl_new_std(hdl, &ar0830_ctrl_ops,
					 V4L2_CID_DIGITAL_GAIN, 0, 7, 1, 0);
	sensor->exposure = v4l2_ctrl_new_std(hdl, &ar0830_ctrl_ops,
		V4L2_CID_EXPOSURE, 1,
		AR0830_FRAME_LENGTH_MIN - AR0830_EXPOSURE_MARGIN, 1, 100);
	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
		ar0830_modes[0].line_length - 1920, ar0830_modes[0].line_length - 1920, 1,
		ar0830_modes[0].line_length - 1920);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(hdl, &ar0830_ctrl_ops,
		V4L2_CID_VBLANK, AR0830_FRAME_LENGTH_MIN - 1080,
		AR0830_FRAME_LENGTH_MAX - 1080, 1, AR0830_FRAME_LENGTH_MIN - 1080);
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						 sensor->num_modes - 1, 0,
						 sensor->link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
				 sensor->pixel_rate, sensor->pixel_rate, 1,
				 sensor->pixel_rate);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std_menu_items(hdl, &ar0830_ctrl_ops,
		V4L2_CID_TEST_PATTERN, ARRAY_SIZE(ar0830_test_patterns) - 1,
		0, 0, ar0830_test_patterns);

	ret = v4l2_fwnode_device_parse(ar0830_dev(sensor), &props);
	if (!ret)
		ret = v4l2_ctrl_new_fwnode_properties(hdl, &ar0830_ctrl_ops, &props);
	if (!ret)
		ret = hdl->error;
	if (ret) {
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	sensor->sd.ctrl_handler = hdl;
	return 0;
}

static int ar0830_write_sequence(struct ar0830 *sensor)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(ar0830_linear_raw10); i++) {
		const struct cci_reg_sequence *reg = &ar0830_linear_raw10[i];

		if (reg->reg == AR0830_REG_DELAY)
			msleep(reg->val);
		else
			cci_write(sensor->regmap, reg->reg, reg->val, &ret);
		if (ret)
			return ret;
	}
	return 0;
}

static int ar0830_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct ar0830 *sensor = to_ar0830(sd);
	struct v4l2_subdev_state *state;
	const struct ar0830_mode *mode;
	const struct v4l2_mbus_framefmt *fmt;
	struct device *dev = ar0830_dev(sensor);
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = v4l2_find_nearest_size(ar0830_modes, sensor->num_modes,
				      width, height, fmt->width, fmt->height);
	if (sensor->streaming == !!enable)
		goto unlock;
	if (!enable) {
		ret = cci_write(sensor->regmap, AR0830_MODE_SELECT, 0, NULL);
		sensor->streaming = false;
		pm_runtime_put_sync(dev);
		goto unlock;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto unlock;
	ret = ar0830_write_sequence(sensor);
	if (ret)
		goto power_off;

	/*
	 * Retain the reduced OP rate for the i.MX8MP crop. Full-array output
	 * restores the original 150x OP PLL sequence (300/250 Mpixel/s).
	 * The independent VT PLL keeps frame timing at 30/25 fps.
	 */
	cci_write(sensor->regmap, AR0830_MODE_SELECT, 0, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x030e), mode->op_multiplier, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x0342), mode->line_length, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x0344), mode->left, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x0348),
		  mode->left + mode->width - 1, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x0346), mode->top, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x034a),
		  mode->top + mode->height - 1, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x034c), mode->width, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x034e), mode->height, &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	cci_write(sensor->regmap, AR0830_MODE_SELECT, 1, &ret);
	if (ret)
		goto power_off;
	sensor->streaming = true;
	goto unlock;

power_off:
	cci_write(sensor->regmap, AR0830_MODE_SELECT, 0, NULL);
	pm_runtime_put_sync(dev);
unlock:
	v4l2_subdev_unlock_state(state);
	return ret;
}

static int ar0830_power_on(struct device *dev)
{
	struct ar0830 *sensor = to_ar0830(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret)
		return ret;
	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
		return ret;
	}
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(sensor->reset, 0);
	msleep(20);
	return 0;
}

static int ar0830_power_off(struct device *dev)
{
	struct ar0830 *sensor = to_ar0830(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	return 0;
}

static const struct v4l2_subdev_video_ops ar0830_video_ops = {
	.s_stream = ar0830_set_stream,
};
static const struct v4l2_subdev_pad_ops ar0830_pad_ops = {
	.enum_mbus_code = ar0830_enum_code,
	.enum_frame_size = ar0830_enum_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ar0830_set_format,
	.get_selection = ar0830_get_selection,
};
static const struct v4l2_subdev_core_ops ar0830_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};
static const struct v4l2_subdev_ops ar0830_subdev_ops = {
	.core = &ar0830_core_ops,
	.video = &ar0830_video_ops,
	.pad = &ar0830_pad_ops,
};
static const struct v4l2_subdev_internal_ops ar0830_internal_ops = {
	.init_state = ar0830_init_state,
};

static int ar0830_check_endpoint(struct ar0830 *sensor)
{
	struct device *dev = ar0830_dev(sensor);
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *endpoint;
	unsigned int i;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret)
		goto free;
	if (ep.bus.mipi_csi2.num_data_lanes != 4 ||
	    ep.bus.mipi_csi2.clock_lane != 0 ||
	    !ep.nr_of_link_frequencies || ep.nr_of_link_frequencies > 2 ||
	    ep.link_frequencies[0] != sensor->link_freqs[0] ||
	    (ep.nr_of_link_frequencies == 2 &&
	     ep.link_frequencies[1] != sensor->link_freqs[1]) ||
	    (ep.bus.mipi_csi2.flags & V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK)) {
		ret = -EINVAL;
		goto free;
	}
	sensor->num_modes = ep.nr_of_link_frequencies;
	for (i = 0; i < 4; i++) {
		if (ep.bus.mipi_csi2.data_lanes[i] != i + 1) {
			ret = -EINVAL;
			break;
		}
	}
free:
	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

static int ar0830_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ar0830 *sensor;
	unsigned long rate;
	unsigned int i;
	u64 id;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	v4l2_i2c_subdev_init(&sensor->sd, client, &ar0830_subdev_ops);
	v4l2_i2c_subdev_set_name(&sensor->sd, client, "ar0830", NULL);
	sensor->sd.internal_ops = &ar0830_internal_ops;
	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);
	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk), "missing xclk\n");
	rate = clk_get_rate(sensor->xclk);
	if (rate == 20000000) {
		sensor->link_freqs[0] = 300000000;
		sensor->link_freqs[1] = 375000000;
	} else if (rate >= 16666665 && rate <= 16666669) {
		sensor->link_freqs[0] = 250000000;
		sensor->link_freqs[1] = 312500000;
	} else
		return dev_err_probe(dev, -EINVAL, "unsupported xclk %lu\n", rate);
	/* Four VT lanes, multiplier 45, divider 6, independent of OP rate. */
	sensor->pixel_rate = (u64)rate * 30;
	ret = ar0830_check_endpoint(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "invalid four-lane RAW10 endpoint\n");
	for (i = 0; i < ARRAY_SIZE(sensor->supplies); i++)
		sensor->supplies[i].supply = ar0830_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies),
				     sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "missing supplies\n");
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "missing reset\n");

	ret = ar0830_power_on(dev);
	if (ret)
		return ret;
	ret = cci_read(sensor->regmap, AR0830_CHIP_ID_REG, &id, NULL);
	if (!ret && id != AR0830_CHIP_ID)
		ret = -ENODEV;
	if (ret) {
		dev_err_probe(dev, ret, "AR0830 chip identification failed\n");
		goto power_off;
	}
	ret = ar0830_init_controls(sensor);
	if (ret)
		goto power_off;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto free_ctrls;
	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto clean_entity;

	/* Enable runtime PM before publishing the subdevice to the receiver. */
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_get_noresume(dev);
	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret) {
		pm_runtime_put_noidle(dev);
		pm_runtime_disable(dev);
		pm_runtime_set_suspended(dev);
		goto clean_subdev;
	}
	pm_runtime_put(dev);
	return 0;

clean_subdev:
	v4l2_subdev_cleanup(&sensor->sd);
clean_entity:
	media_entity_cleanup(&sensor->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
power_off:
	ar0830_power_off(dev);
	return ret;
}

static void ar0830_remove(struct i2c_client *client)
{
	struct ar0830 *sensor = to_ar0830(i2c_get_clientdata(client));
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(&sensor->sd);
	v4l2_subdev_cleanup(&sensor->sd);
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		ar0830_power_off(dev);
	pm_runtime_set_suspended(dev);
}

static const struct of_device_id ar0830_of_match[] = {
	{ .compatible = "onnn,ar0830-libcamera" },
	{ }
};
MODULE_DEVICE_TABLE(of, ar0830_of_match);

static const struct dev_pm_ops ar0830_pm_ops = {
	SET_RUNTIME_PM_OPS(ar0830_power_off, ar0830_power_on, NULL)
};
static struct i2c_driver ar0830_driver = {
	.driver = {
		.name = "ar0830-libcamera",
		.of_match_table = ar0830_of_match,
		.pm = &ar0830_pm_ops,
	},
	.probe = ar0830_probe,
	.remove = ar0830_remove,
};
module_i2c_driver(ar0830_driver);

MODULE_DESCRIPTION("AR0830 linear RAW10 sensor with standard V4L2 controls");
MODULE_LICENSE("GPL");
