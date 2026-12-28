// SPDX-License-Identifier: GPL-2.0-only
/*
 * spartan raw camera bring-up. Only QTech OV64B and Shine OV02B10
 * modules with the validated local 24 MHz mode tables are supported.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#include "spartan-ov-profiles.h"

static unsigned int burst = 8;
module_param(burst, uint, 0644);
MODULE_PARM_DESC(burst, "OV64B: registers per transfer when a table is written, 1 to 8");

static unsigned int standby_ms = 10000;
module_param(standby_ms, uint, 0644);
MODULE_PARM_DESC(standby_ms, "OV64B: time in standby after a stream before the power goes, 0 for none");

#define RMX_XCLK 24000000

/*
 * OV64B timing. Every mode counts its line length in clocks of 115.2 MHz.
 * With 8 pixels to a clock all line lengths come out whole.
 */
#define OV64_CLK	115200000
#define OV64_PPC	8
#define OV64_PIXEL_RATE	(OV64_PPC * OV64_CLK)
#define OV64_MAX_VTS	0xffff
#define OV64_EXP_MARGIN	38	/* lines between the exposure and the frame length */

struct rmx_mode {
	u32 width, height;
	u32 hts, vts;		/* line length in clocks, frame length in lines */
	u32 min_vblank;
	u32 link;		/* index of the link frequency */
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct rmx_profile {
	const char *name;
	unsigned int addr, lanes;
	const struct rmx_mode *modes;	/* the first is the default */
	const s64 *link_freqs;		/* the first is the one in the device tree */
	u8 num_modes, num_link_freqs;
	u32 pixel_rate;
	const char *supplies[4];
	u8 delay_ms[4];
	u8 nrails, clk_delay, reset_delay;
	bool main;
};

static const s64 ov64_link_freqs[] = { 849600000, 902400000, 1149600000 };

/*
 * All modes are centred on the same point of the pixel array, and their tables
 * set the same registers: one can be loaded over another. 4624x2600 is
 * 4624x3468 without its first and last 434 lines, 4000x2256 is a crop of that.
 */
static const struct rmx_mode ov64_modes[] = {
	{
		/* 30 frames/s */
		.width = 4624, .height = 3468, .hts = 936, .vts = 4102,
		.min_vblank = 634, .link = 0,
		.regs = ov64_mode, .num_regs = ARRAY_SIZE(ov64_mode),
	}, {
		/* 59.6 frames/s, 60 with the shortest blanking */
		.width = 4624, .height = 2600, .hts = 696, .vts = 2777,
		.min_vblank = 158, .link = 2,
		.regs = ov64_mode_4624x2600,
		.num_regs = ARRAY_SIZE(ov64_mode_4624x2600),
	}, {
		/* 60 frames/s */
		.width = 4000, .height = 2256, .hts = 792, .vts = 2424,
		.min_vblank = 168, .link = 1,
		.regs = ov64_mode_4000x2256,
		.num_regs = ARRAY_SIZE(ov64_mode_4000x2256),
	}, {
		/* 120 frames/s, the field of view of 4624x2600 binned 2x2 */
		.width = 2304, .height = 1296, .hts = 504, .vts = 1904,
		.min_vblank = 608, .link = 0,
		.regs = ov64_mode_2304x1296,
		.num_regs = ARRAY_SIZE(ov64_mode_2304x1296),
	},
};

static const struct rmx_profile qtech = {
	.name = "ov64b", .addr = 0x36, .lanes = 4,
	.modes = ov64_modes, .num_modes = ARRAY_SIZE(ov64_modes),
	.link_freqs = ov64_link_freqs,
	.num_link_freqs = ARRAY_SIZE(ov64_link_freqs),
	.pixel_rate = OV64_PIXEL_RATE,
	.supplies = { "avdd", "afvdd", "dvdd", "dovdd" },
	.delay_ms = { 2, 0, 2, 2 }, .nrails = 4,
	.clk_delay = 3, .reset_delay = 4, .main = true,
};

static const s64 ov02_link_freqs[] = { 330000000 };

static const struct rmx_mode ov02_modes[] = {
	{
		.width = 1600, .height = 1200,
		.regs = ov02_mode, .num_regs = ARRAY_SIZE(ov02_mode),
	},
};

static const struct rmx_profile shine = {
	.name = "ov02b10", .addr = 0x3d, .lanes = 1,
	.modes = ov02_modes, .num_modes = ARRAY_SIZE(ov02_modes),
	.link_freqs = ov02_link_freqs,
	.num_link_freqs = ARRAY_SIZE(ov02_link_freqs),
	.pixel_rate = 66000000,
	.supplies = { "dovdd", "avdd" }, .delay_ms = { 1, 1 },
	.nrails = 2, .clk_delay = 1, .reset_delay = 9,
};

struct rmx_sensor {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link, *hblank, *vblank, *exposure;	/* OV64B only */
	struct regulator *rails[4];
	struct gpio_desc *reset;
	struct clk *clk;
	struct regmap *map, *eeprom;
	const struct rmx_profile *profile;
	const struct rmx_mode *mode;	/* the active format */
	const struct rmx_mode *loaded;	/* what the registers hold, or NULL */
	bool streaming, warm;
	ktime_t started, idle;
};

static inline struct rmx_sensor *sensor_of(struct v4l2_subdev *sd)
{
	return container_of(sd, struct rmx_sensor, sd);
}

static void rmx_disable_rails(struct rmx_sensor *s, int n)
{
	while (n > 0)
		regulator_disable(s->rails[--n]);
}

static int rmx_power_on(struct device *dev)
{
	struct rmx_sensor *s = sensor_of(dev_get_drvdata(dev));
	const struct rmx_profile *p = s->profile;
	int i, ret;

	gpiod_set_value_cansleep(s->reset, 1);
	for (i = 0; i < p->nrails; i++) {
		ret = regulator_enable(s->rails[i]);
		if (ret)
			goto unwind;
		if (p->delay_ms[i])
			fsleep(1000 * p->delay_ms[i]);
	}
	ret = clk_prepare_enable(s->clk);
	if (ret)
		goto unwind;
	if (clk_get_rate(s->clk) != RMX_XCLK) {
		clk_disable_unprepare(s->clk);
		ret = -EINVAL;
		goto unwind;
	}
	fsleep(1000 * p->clk_delay);
	gpiod_set_value_cansleep(s->reset, 0);
	fsleep(1000 * p->reset_delay);
	return 0;
unwind:
	rmx_disable_rails(s, i);
	return ret;
}

static int rmx_power_off(struct device *dev)
{
	struct rmx_sensor *s = sensor_of(dev_get_drvdata(dev));

	s->loaded = NULL;
	gpiod_set_value_cansleep(s->reset, 1);
	fsleep(1000);
	clk_disable_unprepare(s->clk);
	rmx_disable_rails(s, s->profile->nrails);
	return 0;
}

/*
 * The SM8250 CCI controller resets after a timeout. The first ID transfer
 * after power-up may time out even for a present part. Only retry these
 * read-only identity checks. Never replay a stream command or table write.
 */
static int rmx_id_read(struct regmap *map, u32 reg, u64 *value)
{
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = cci_read(map, reg, value, NULL);
		if (ret != -ETIMEDOUT)
			return ret;
		if (attempt < 2)
			fsleep(20000);
	}

	return -ETIMEDOUT;
}

/* The downstream 0x5a64 is a module selector derived from EEPROM[10].
 * Read only this byte. Never program the EEPROM or actuator PID.
 */
static int rmx_identify(struct rmx_sensor *s)
{
	u64 id = 0, variant = 0;
	int ret;

	if (!s->profile->main) {
		ret = rmx_id_read(s->map, CCI_REG16(0x02), &id);
		if (ret)
			return ret;
		return id == 0x002b ? 0 : -ENODEV;
	}
	ret = rmx_id_read(s->map, CCI_REG16(0x300a), &id);
	if (ret || id != 0x5664)
		return ret ?: -ENODEV;
	ret = rmx_id_read(s->eeprom, CCI_REG8(0x000a), &variant);
	if (ret)
		return ret;
	return variant == 0xea ? 0 : -ENODEV;
}

/*
 * Consecutive registers of an OV64B table go out as one transfer, in table
 * order: the sensor increments the address. One transfer per register made
 * 2976 of them, about 0.4 s of every stream start.
 */
#define RMX_BURST 8	/* the CCI sends at most 11 bytes, 2 of them address */

static int rmx_write_table(struct rmx_sensor *s,
			   const struct cci_reg_sequence *table, unsigned int num)
{
	const unsigned int max = clamp(READ_ONCE(burst), 1U, (unsigned int)RMX_BURST);
	unsigned int i, len;
	u8 buf[RMX_BURST];
	int ret;

	for (i = 0; i < num; i += len) {
		const u32 reg = CCI_REG_ADDR(table[i].reg);

		for (len = 0; len < max && i + len < num &&
		     CCI_REG_ADDR(table[i + len].reg) == reg + len; len++)
			buf[len] = table[i + len].val;
		ret = regmap_bulk_write(s->map, reg, buf, len);
		if (ret)
			return ret;
	}

	return 0;
}

static int rmx_gate(struct rmx_sensor *s, bool on)
{
	int err = 0;

	if (s->profile->main)
		return cci_write(s->map, CCI_REG8(0x0100), on, NULL);

	cci_write(s->map, CCI_REG8(0xfd), 3, &err);
	return cci_write(s->map, CCI_REG8(0xc2), on, &err);
}

static int rmx_write_control(struct rmx_sensor *s, struct v4l2_ctrl *ctrl)
{
	int err = 0;

	if (s->profile->main) {
		switch (ctrl->id) {
		case V4L2_CID_EXPOSURE:
			return cci_write(s->map, CCI_REG16(0x3501), ctrl->val, NULL);
		case V4L2_CID_ANALOGUE_GAIN:
			return cci_write(s->map, CCI_REG16(0x3508), ctrl->val, NULL);
		case V4L2_CID_VBLANK:
			return cci_write(s->map, CCI_REG16(0x380e),
					 s->mode->height + ctrl->val, NULL);
		default:
			return -EINVAL;
		}
	}

	cci_write(s->map, CCI_REG8(0xfd), 1, &err);
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s->map, CCI_REG8(0x0e), ctrl->val >> 8, &err);
		cci_write(s->map, CCI_REG8(0x0f), ctrl->val & 0xff, &err);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s->map, CCI_REG8(0x22), ctrl->val, &err);
		break;
	default:
		return -EINVAL;
	}
	return cci_write(s->map, CCI_REG8(0xfe), 2, &err);
}

/* The exposure has to fit into a frame of this many lines. */
static int rmx_limit_exposure(struct rmx_sensor *s, u32 vts)
{
	return __v4l2_ctrl_modify_range(s->exposure, 4, vts - OV64_EXP_MARGIN, 1,
					vts - OV64_EXP_MARGIN);
}

static int rmx_control(struct v4l2_ctrl *ctrl)
{
	struct rmx_sensor *s = container_of(ctrl->handler, struct rmx_sensor, ctrls);
	int ret;

	/* A longer exposure than the new frame allows is cut first. */
	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = rmx_limit_exposure(s, s->mode->height + ctrl->val);
		if (ret)
			return ret;
	}
	/*
	 * Controls and stream changes share the subdev state lock. Without a
	 * stream the value is kept, and written when the next one starts.
	 */
	if (!s->loaded || pm_runtime_get_if_in_use(s->sd.dev) <= 0)
		return 0;
	ret = rmx_write_control(s, ctrl);
	pm_runtime_put(s->sd.dev);
	return ret;
}

/* Whether the OV64B kept its registers in standby: look at the output size. */
static bool rmx_retained(struct rmx_sensor *s)
{
	const struct rmx_mode *m = s->loaded;
	u64 size = 0;

	return s->profile->main && m &&
	       !cci_read(s->map, CCI_REG32(0x3808), &size, NULL) &&
	       size == (m->width << 16 | m->height);
}

/* Bring the registers from whatever they hold to the active mode. */
static int rmx_load(struct rmx_sensor *s)
{
	const struct rmx_mode *m = s->mode;
	int ret;

	if (s->loaded == m)
		return 0;

	if (s->loaded) {
		/*
		 * Another mode, from standby. Its table is enough, but it sets
		 * the PLLs too: let the last frame of the old mode end first.
		 */
		s64 left = ktime_us_delta(s->idle, ktime_get());

		if (left > 0)
			fsleep(left);
	} else {
		ret = rmx_identify(s);
		if (ret)
			return ret;
	}
	if (!s->profile->main) {
		ret = cci_multi_reg_write(s->map, m->regs, m->num_regs, NULL);
		if (!ret)
			s->loaded = m;
		return ret;
	}
	if (!s->loaded) {
		/* Isolate software reset from the remaining writes. */
		ret = cci_multi_reg_write(s->map, ov64_init, 1, NULL);
		if (ret)
			return ret;
		fsleep(5000);
		ret = rmx_write_table(s, ov64_init + 1,
				      ARRAY_SIZE(ov64_init) - 1);
		if (ret)
			return ret;
	}
	s->loaded = NULL;
	ret = rmx_write_table(s, m->regs, m->num_regs);
	if (!ret)
		s->loaded = m;
	return ret;
}

static int rmx_enable(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		      u32 pad, u64 streams)
{
	struct rmx_sensor *s = sensor_of(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret < 0)
		return ret;
	s->warm = rmx_retained(s);
	if (!s->warm)
		s->loaded = NULL;
	ret = rmx_load(s);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (!ret)
		ret = rmx_gate(s, true);
	if (!ret) {
		s->streaming = true;
		s->started = ktime_get();
		return 0;
	}
	s->loaded = NULL;
	pm_runtime_put_sync_suspend(sd->dev);
	return ret;
}

static int rmx_disable(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		       u32 pad, u64 streams)
{
	struct rmx_sensor *s = sensor_of(sd);
	int ret = rmx_gate(s, false);

	s->streaming = false;
	if (s->profile->main)
		s->idle = ktime_add_us(ktime_get(),
				       div_u64(1000000ULL * s->mode->hts *
					       (s->mode->height + s->vblank->cur.val),
					       OV64_CLK));
	/*
	 * Going to the ultrawide lens and back takes seconds: wait in standby,
	 * where the registers keep their values, before the power goes and all
	 * of them have to be written again. Not after a short stream that began
	 * from standby: if the sensor gave no frames, the next start has to be
	 * a full one.
	 */
	if (s->profile->main && !ret && READ_ONCE(standby_ms) &&
	    !(s->warm && ktime_ms_delta(ktime_get(), s->started) < 5000)) {
		pm_runtime_set_autosuspend_delay(sd->dev, READ_ONCE(standby_ms));
		pm_runtime_mark_last_busy(sd->dev);
		pm_runtime_put_autosuspend(sd->dev);
		return 0;
	}
	s->loaded = NULL;
	if (ret)
		dev_warn(sd->dev, "standby failed (%d), asserting reset\n", ret);
	pm_runtime_put_sync_suspend(sd->dev);
	return 0;
}

static int rmx_enum_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index || code->pad)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int rmx_enum_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			 struct v4l2_subdev_frame_size_enum *size)
{
	const struct rmx_profile *p = sensor_of(sd)->profile;

	if (size->index >= p->num_modes || size->pad ||
	    size->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	size->min_width = size->max_width = p->modes[size->index].width;
	size->min_height = size->max_height = p->modes[size->index].height;
	return 0;
}

/* The frame interval with the default blanking. */
static int rmx_enum_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			     struct v4l2_subdev_frame_interval_enum *fie)
{
	const struct rmx_profile *p = sensor_of(sd)->profile;
	unsigned int i;

	if (fie->index || fie->pad || fie->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	for (i = 0; i < p->num_modes; i++) {
		const struct rmx_mode *m = &p->modes[i];

		if (!m->hts || m->width != fie->width || m->height != fie->height)
			continue;
		fie->interval.numerator = m->hts * m->vts;
		fie->interval.denominator = OV64_CLK;
		return 0;
	}
	return -EINVAL;
}

/* Link frequency, blanking and exposure limits of a mode, blanking at default. */
static int rmx_set_mode(struct rmx_sensor *s, const struct rmx_mode *m)
{
	const u32 hblank = OV64_PPC * m->hts - m->width;
	const u32 vblank = m->vts - m->height;
	int ret;

	s->mode = m;
	if (!s->profile->main)
		return 0;
	ret = __v4l2_ctrl_s_ctrl(s->link, m->link);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(s->hblank, hblank, hblank, 1, hblank);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(s->vblank, m->min_vblank,
					       OV64_MAX_VTS - m->height, 1, vblank);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(s->vblank, vblank);
	/* Not left to the blanking: its number may be the same in both modes. */
	return ret ?: rmx_limit_exposure(s, m->vts);
}

static int rmx_format(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		      struct v4l2_subdev_format *fmt)
{
	struct rmx_sensor *s = sensor_of(sd);
	const struct rmx_profile *p = s->profile;
	const struct rmx_mode *m;
	int ret;

	if (fmt->pad || fmt->stream)
		return -EINVAL;
	m = v4l2_find_nearest_size(p->modes, p->num_modes, width, height,
				   fmt->format.width, fmt->format.height);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && m != s->mode) {
		if (s->streaming)
			return -EBUSY;
		ret = rmx_set_mode(s, m);
		if (ret)
			return ret;
	}
	fmt->format = (struct v4l2_mbus_framefmt) {
		.width = m->width,
		.height = m->height,
		.code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	return 0;
}

static int rmx_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	const struct rmx_mode *m = &sensor_of(sd)->profile->modes[0];
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = { .width = m->width, .height = m->height },
	};

	return rmx_format(sd, state, &fmt);
}

static const struct v4l2_subdev_pad_ops pad_ops = {
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = rmx_format,
	.enum_mbus_code = rmx_enum_code,
	.enum_frame_size = rmx_enum_size,
	.enum_frame_interval = rmx_enum_interval,
	.enable_streams = rmx_enable,
	.disable_streams = rmx_disable,
};

static const struct v4l2_subdev_video_ops video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_ops subdev_ops = {
	.video = &video_ops,
	.pad = &pad_ops,
};

static const struct v4l2_subdev_internal_ops internal_ops = {
	.init_state = rmx_init_state,
};

static const struct media_entity_operations entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_ctrl_ops control_ops = {
	.s_ctrl = rmx_control,
};

static int rmx_parse_bus(struct device *dev, const struct rmx_profile *p)
{
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus);
	fwnode_handle_put(ep);
	if (ret)
		return ret;
	if (bus.bus.mipi_csi2.num_data_lanes != p->lanes ||
	    bus.nr_of_link_frequencies != 1 ||
	    bus.link_frequencies[0] != p->link_freqs[0])
		ret = -EINVAL;
	v4l2_fwnode_endpoint_free(&bus);
	return ret;
}

static int rmx_controls(struct rmx_sensor *s)
{
	struct v4l2_ctrl_handler *h = &s->ctrls;
	const struct rmx_profile *p = s->profile;
	const struct rmx_mode *m = s->mode;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *c;
	int ret;

	ret = v4l2_fwnode_device_parse(s->sd.dev, &props);
	if (ret)
		return ret;
	ret = v4l2_ctrl_handler_init(h, 8);
	if (ret)
		return ret;
	c = v4l2_ctrl_new_int_menu(h, NULL, V4L2_CID_LINK_FREQ,
				   p->num_link_freqs - 1, 0, p->link_freqs);
	s->link = c;
	if (c)
		c->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	c = v4l2_ctrl_new_std(h, NULL, V4L2_CID_PIXEL_RATE,
			      p->pixel_rate, p->pixel_rate, 1, p->pixel_rate);
	if (c)
		c->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (p->main) {
		const u32 hblank = OV64_PPC * m->hts - m->width;

		c = v4l2_ctrl_new_std(h, NULL, V4L2_CID_HBLANK,
				      hblank, hblank, 1, hblank);
		s->hblank = c;
		if (c)
			c->flags |= V4L2_CTRL_FLAG_READ_ONLY;
		s->vblank = v4l2_ctrl_new_std(h, &control_ops, V4L2_CID_VBLANK,
					      m->min_vblank, OV64_MAX_VTS - m->height,
					      1, m->vts - m->height);
		s->exposure = v4l2_ctrl_new_std(h, &control_ops, V4L2_CID_EXPOSURE, 4,
						m->vts - OV64_EXP_MARGIN, 1,
						m->vts - OV64_EXP_MARGIN);
	} else {
		v4l2_ctrl_new_std(h, &control_ops, V4L2_CID_EXPOSURE, 4, 1200, 1,
				  0x21a);
	}
	v4l2_ctrl_new_std(h, &control_ops, V4L2_CID_ANALOGUE_GAIN,
			  p->main ? 256 : 16, p->main ? 3840 : 240,
			  1, p->main ? 2048 : 16);
	ret = v4l2_ctrl_new_fwnode_properties(h, NULL, &props);
	if (ret || h->error) {
		ret = ret ?: h->error;
		v4l2_ctrl_handler_free(h);
		return ret;
	}
	s->sd.ctrl_handler = h;
	s->sd.state_lock = h->lock;
	return 0;
}

static int rmx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct rmx_profile *p = device_get_match_data(dev);
	struct i2c_client *eeprom;
	struct rmx_sensor *s;
	int i, ret;

	if (!p || client->addr != p->addr)
		return -ENODEV;
	ret = rmx_parse_bus(dev, p);
	if (ret)
		return dev_err_probe(dev, ret, "invalid CSI-2 link\n");
	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->profile = p;
	s->mode = &p->modes[0];
	v4l2_i2c_subdev_init(&s->sd, client, &subdev_ops);
	v4l2_i2c_subdev_set_name(&s->sd, client, p->name, NULL);
	s->map = devm_cci_regmap_init_i2c(client, p->main ? 16 : 8);
	if (IS_ERR(s->map))
		return PTR_ERR(s->map);
	if (p->main) {
		eeprom = devm_i2c_new_dummy_device(dev, client->adapter, 0x50);
		if (IS_ERR(eeprom))
			return PTR_ERR(eeprom);
		s->eeprom = devm_cci_regmap_init_i2c(eeprom, 16);
		if (IS_ERR(s->eeprom))
			return PTR_ERR(s->eeprom);
	}

	s->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->clk))
		return dev_err_probe(dev, PTR_ERR(s->clk), "master clock\n");
	if (clk_get_rate(s->clk) != RMX_XCLK)
		return dev_err_probe(dev, -EINVAL, "requires 24 MHz MCLK\n");
	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "reset GPIO\n");
	for (i = 0; i < p->nrails; i++) {
		s->rails[i] = devm_regulator_get_optional(dev, p->supplies[i]);
		if (IS_ERR(s->rails[i]))
			return dev_err_probe(dev, PTR_ERR(s->rails[i]),
					     "missing %s\n", p->supplies[i]);
	}
	ret = rmx_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on\n");
	ret = rmx_identify(s);
	rmx_power_off(dev);
	if (ret)
		return dev_err_probe(dev, ret, "unverified %s module\n", p->name);

	ret = rmx_controls(s);
	if (ret)
		return ret;
	s->sd.internal_ops = &internal_ops;
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.ops = &entity_ops;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto free_ctrl;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto free_entity;
	pm_runtime_set_suspended(dev);
	if (p->main)
		pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (!ret) {
		dev_info(dev, "%s detected, %ux%u RAW10\n", p->name,
			 p->modes[0].width, p->modes[0].height);
		return 0;
	}
	pm_runtime_disable(dev);
	pm_runtime_dont_use_autosuspend(dev);
	v4l2_subdev_cleanup(&s->sd);
free_entity:
	media_entity_cleanup(&s->sd.entity);
free_ctrl:
	v4l2_ctrl_handler_free(&s->ctrls);
	return ret;
}

static void rmx_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(dev);
	pm_runtime_dont_use_autosuspend(dev);
	if (!pm_runtime_status_suspended(dev))
		rmx_power_off(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

/* Standby must not hold the rails and MCLK through a system suspend. */
static int rmx_system_suspend(struct device *dev)
{
	struct rmx_sensor *s = sensor_of(dev_get_drvdata(dev));

	return s->streaming ? 0 : pm_runtime_force_suspend(dev);
}

static int rmx_system_resume(struct device *dev)
{
	struct rmx_sensor *s = sensor_of(dev_get_drvdata(dev));

	return s->streaming ? 0 : pm_runtime_force_resume(dev);
}

static const struct dev_pm_ops rmx_pm = {
	SET_SYSTEM_SLEEP_PM_OPS(rmx_system_suspend, rmx_system_resume)
	SET_RUNTIME_PM_OPS(rmx_power_off, rmx_power_on, NULL)
};

static const struct of_device_id rmx_ids[] = {
	{ .compatible = "qtech,spartan-ov64b", .data = &qtech },
	{ .compatible = "shine,spartan-ov02b10", .data = &shine },
	{}
};
MODULE_DEVICE_TABLE(of, rmx_ids);

static struct i2c_driver rmx_driver = {
	.driver = {
		.name = "spartan-ov",
		.of_match_table = rmx_ids,
		.pm = &rmx_pm,
	},
	.probe = rmx_probe,
	.remove = rmx_remove,
};
module_i2c_driver(rmx_driver);

MODULE_DESCRIPTION("Realme spartan rear OmniVision sensor bring-up");
MODULE_LICENSE("GPL");
