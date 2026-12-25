/* SPDX-License-Identifier: GPL-2.0-only
 *
 * Based on tfa9895.c
 * Register definitions taken from tfa98xx kernel driver:
 * Copyright (C) 2014-2020 NXP Semiconductors, All Rights Reserved.
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tfa987x.h>

#define TFA987X_SYS_CTRL0		0x00
#define TFA987X_SYS_CTRL0_PWDN_MSK	BIT(0)
#define TFA987X_SYS_CTRL0_I2CR_MSK	BIT(1)
#define TFA987X_SYS_CTRL0_AMPE_MSK	BIT(3)
#define TFA987X_SYS_CTRL0_DCDC_MSK	BIT(4)

#define TFA987X_SYS_CTRL1		0x01
#define TFA987X_SYS_CTRL1_MANSCONF_MSK	BIT(2)
#define TFA987X_SYS_CTRL1_MANSAOOSC_MSK	BIT(4)

#define TFA987X_SYS_CTRL2		0x02
#define TFA987X_SYS_CTRL2_AUDFS_MSK	GENMASK(3, 0)
#define TFA987X_SYS_CTRL2_INPLEV_MSK	BIT(4)
#define TFA987X_SYS_CTRL2_FRACTDEL_MSK	GENMASK(10, 5)

#define TFA987X_REV			0x03
#define TFA987X_CLK_GATING_CTRL		0x05

#define TFA987X_KEY			0x0f
#define TFA987X_KEY_UNHIDE		0x5a6b
#define TFA987X_TDM_CFG0		0x20
#define TFA987X_TDM_CFG0_FSBCLKS_MSK	GENMASK(15, 12)
#define TFA987X_TDM_CFG1		0x21
#define TFA987X_TDM_CFG1_NSLOTS_MSK	GENMASK(3,  0)
#define TFA987X_TDM_CFG1_SLOTBITS_MSK	GENMASK(8,  4)
#define TFA987X_TDM_CFG2		0x22
#define TFA987X_TDM_CFG2_SWIDTH_MSK	GENMASK(6,  2)
#define TFA987X_TDM_CFG3		0x23
#define TFA987X_TDM_CFG3_SPKE_MSK	BIT(0)
#define TFA987X_TDM_CFG3_DCE_MSK	BIT(1)
#define TFA987X_TDM_CFG3_CSE_MSK	BIT(3)
#define TFA987X_TDM_CFG3_VSE_MSK	BIT(4)
#define TFA987X_TDM_CFG6		0x26
#define TFA987X_TDM_CFG6_SPKS_MSK	GENMASK(3,  0)
#define TFA987X_TDM_CFG6_DCS_MSK	GENMASK(7,  4)
#define TFA987X_TDM_CFG6_CSS_MSK	GENMASK(15, 12)
#define TFA987X_TDM_CFG7		0x27
#define TFA987X_TDM_CFG7_VSS_MSK	GENMASK(3,  0)

#define TFA987X_AUDIO_CTRL		0x51
#define TFA987X_AUDIO_CTRL_BSSS_MSK	BIT(0)
#define TFA9872_AUDIO_CTRL_INTSMUTE_MSK	BIT(1)
#define TFA987X_AUDIO_CTRL_HPFBYP_MSK	BIT(5)
#define TFA987X_AUDIO_CTRL_DPSA_MSK     BIT(7)

#define TFA987X_AMP_CFG			0x52
#define TFA987X_AMP_CFG_CLIPCTRL_MSK	GENMASK(4, 2)
#define TFA987X_AMP_CFG_GAIN_MSK	GENMASK(12, 5)
#define TFA987X_AMP_CFG_SLOPEE_MSK	BIT(13)
#define TFA987X_AMP_CFG_SLOPESET_MSK	BIT(14)

#define TFA987X_KEY1_PWM_CFG		0x58
#define TFA987X_TDM_CFG8		0x61
#define TFA987X_TDM_CFG8_DCG_MSK	GENMASK(5, 2)
#define TFA987X_TDM_CFG8_SPKG_MSK	GENMASK(9, 6)

#define TFA987X_LOW_NOISE_GAIN1		0x62
#define TFA987X_LOW_NOISE_GAIN1_MODE_MSK	GENMASK(15, 14)
#define TFA987X_LOW_NOISE_GAIN2		0x63
#define TFA987X_MODE1_DET1		0x64
#define TFA987X_MODE1_DET1_LPM1MODE_MSK	GENMASK(15, 14)
#define TFA987X_MODE1_DETECTOR2		0x65
#define TFA987X_TDM_SRC			0x68
#define TFA987X_CURSENSE_COMP		0x6f
#define TFA987X_DCDC_CTRL0		0x70
#define TFA9872_DCDC_CTRL0_DCVOS_MSK	GENMASK(2,  0)
#define TFA987X_DCDC_CTRL0_MCC_MSK	GENMASK(6,  3)
#define TFA987X_DCDC_CTRL0_DCIE_MSK	BIT(9)
#define TFA987X_DCDC_CTRL1		0x71
#define TFA987X_DCDC_CTRL4		0x74
#define TFA9872_DCDC_CTRL4_DCVOF_MSK	GENMASK(2,  0)
#define TFA987X_DCDC_CTRL4_DCTRIP_MSK	GENMASK(8,  4)
#define TFA987X_DCDC_CTRL5		0x75
#define TFA987X_DCDC_CTRL5_DCTRIP2_MSK	GENMASK(7,  3)
#define TFA987X_DCDC_CTRL6		0x76
#define TFA9874_DCDC_CTRL6_DCVOF_MSK	GENMASK(8,  3)
#define TFA9874_DCDC_CTRL6_DCVOS_MSK	GENMASK(14,  9)

#define TFA987X_KEY1			0xa0
#define TFA987X_KEY1_XOR		0x5a
#define TFA987X_MTP0			0xf0
#define TFA987X_MTP0_CALIBRATED		BIT(1)
#define TFA987X_MTP5_R25		0xf5
#define TFA987X_KEY1_SEED		0xfb

/* Settings for the time without speaker protection, changed by the controls */
enum tfa987x_level {
	TFA987X_LEVEL_ATTEN,
	TFA987X_LEVEL_INPUT,
	TFA987X_LEVEL_GAIN,
	TFA987X_LEVEL_NUM,
};

static const struct {
	u8 reg;
	u8 shift;
	u8 max;
	/* With protection and boost, the values the protection was tuned for */
	u8 boosted;
} tfa987x_levels[TFA987X_LEVEL_NUM] = {
	[TFA987X_LEVEL_ATTEN] = { TFA987X_TDM_CFG8, 6, 15, 6 },
	[TFA987X_LEVEL_INPUT] = { TFA987X_SYS_CTRL2, 4, 1, 0 },
	[TFA987X_LEVEL_GAIN] = { TFA987X_AMP_CFG, 5, 255, 190 },
};

/* Crackle-free without the booster (190 after a reset clips severely) */
#define TFA987X_GAIN_UNBOOSTED		64

struct tfa987x_priv {
	struct regmap *regmap;
	/* Protects the state below and the order of the register writes */
	struct mutex lock;
	bool amp_enabled;
	bool muted;
	/* The board has settings for the booster */
	bool can_boost;
	/* Somebody keeps the speaker within its limits */
	bool protected;
	bool boost_enabled;
	unsigned int level[TFA987X_LEVEL_NUM];
	unsigned int boosted_atten;
};

static const struct snd_soc_component_driver tfa987x_component;

static int tfa987x_sync_amp(struct snd_soc_component *component)
{
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);
	unsigned int val = (priv->amp_enabled && !priv->muted) ?
			   TFA987X_SYS_CTRL0_AMPE_MSK : 0;

	return snd_soc_component_update_bits(component, TFA987X_SYS_CTRL0,
					     TFA987X_SYS_CTRL0_AMPE_MSK, val);
}

static int tfa987x_amp_switch_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->amp_enabled;
	mutex_unlock(&priv->lock);
	return 0;
}

static int tfa987x_amp_switch_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);
	bool enable = !!ucontrol->value.integer.value[0];
	int changed;

	mutex_lock(&priv->lock);
	changed = (priv->amp_enabled != enable);
	priv->amp_enabled = enable;
	tfa987x_sync_amp(component);
	mutex_unlock(&priv->lock);
	return changed;
}

static bool tfa987x_is_boosted(struct tfa987x_priv *priv)
{
	return priv->can_boost && priv->protected && priv->boost_enabled;
}

static int tfa987x_set_field(struct tfa987x_priv *priv, unsigned int reg,
			     unsigned int mask, unsigned int val)
{
	return regmap_update_bits(priv->regmap, reg, mask, val);
}

/* The amplifier is silent while this changes its supply and its gain */
static int tfa987x_apply(struct snd_soc_component *component)
{
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);
	bool boost = tfa987x_is_boosted(priv);
	unsigned int val;
	int ret, i;

	ret = tfa987x_set_field(priv, TFA987X_SYS_CTRL0, TFA987X_SYS_CTRL0_AMPE_MSK, 0);

	/* Down first: the gain never belongs to the wrong supply */
	if (!ret && !boost)
		ret = tfa987x_set_field(priv, TFA987X_SYS_CTRL0,
					TFA987X_SYS_CTRL0_DCDC_MSK, 0);
	for (i = 0; !ret && i < TFA987X_LEVEL_NUM; i++) {
		val = priv->level[i];
		if (boost)
			val = i == TFA987X_LEVEL_ATTEN ? priv->boosted_atten :
							 tfa987x_levels[i].boosted;
		ret = tfa987x_set_field(priv, tfa987x_levels[i].reg,
					tfa987x_levels[i].max << tfa987x_levels[i].shift,
					val << tfa987x_levels[i].shift);
	}
	if (!ret && priv->can_boost) {
		/* The booster looks at both channels, the protection at the current */
		ret = tfa987x_set_field(priv, TFA987X_TDM_CFG3,
					TFA987X_TDM_CFG3_DCE_MSK | TFA987X_TDM_CFG3_CSE_MSK,
					boost ? TFA987X_TDM_CFG3_DCE_MSK |
						TFA987X_TDM_CFG3_CSE_MSK : 0);
		if (!ret)
			ret = tfa987x_set_field(priv, TFA987X_MODE1_DET1,
						TFA987X_MODE1_DET1_LPM1MODE_MSK,
						FIELD_PREP(TFA987X_MODE1_DET1_LPM1MODE_MSK,
							   boost ? 2 : 0));
		if (!ret)
			ret = tfa987x_set_field(priv, TFA987X_LOW_NOISE_GAIN1,
						TFA987X_LOW_NOISE_GAIN1_MODE_MSK, 0);
	}
	if (!ret && boost)
		ret = tfa987x_set_field(priv, TFA987X_SYS_CTRL0,
					TFA987X_SYS_CTRL0_DCDC_MSK,
					TFA987X_SYS_CTRL0_DCDC_MSK);
	if (ret) {
		/* Rather silent than loud without a limit */
		dev_err(component->dev, "can't change the mode: %d\n", ret);
		return ret;
	}

	return tfa987x_sync_amp(component);
}

/**
 * tfa987x_set_protected() - Speaker protection has started or is about to stop
 * @component: an amplifier
 * @on: whether something keeps the speaker within its limits from now on
 *
 * The amplifier uses its booster only while the speaker is protected.
 *
 * Return: 1 if the booster is in use, 0 if not, or a negative error
 */
int tfa987x_set_protected(struct snd_soc_component *component, bool on)
{
	struct tfa987x_priv *priv;
	int ret = 0;

	if (component->driver != &tfa987x_component)
		return -ENODEV;
	priv = snd_soc_component_get_drvdata(component);

	guard(mutex)(&priv->lock);
	if (priv->protected != on) {
		priv->protected = on;
		ret = tfa987x_apply(component);
	}

	return ret < 0 ? ret : tfa987x_is_boosted(priv);
}
EXPORT_SYMBOL_GPL(tfa987x_set_protected);

/**
 * tfa987x_get_resistance() - Resistance of the voice coil at 25 degrees Celsius
 * @component: an amplifier
 *
 * Return: resistance in milliohm as measured in the factory, or a negative error
 */
int tfa987x_get_resistance(struct snd_soc_component *component)
{
	struct tfa987x_priv *priv;
	unsigned int state, mohm;
	int ret;

	if (component->driver != &tfa987x_component)
		return -ENODEV;
	priv = snd_soc_component_get_drvdata(component);

	ret = regmap_read(priv->regmap, TFA987X_MTP0, &state);
	if (!ret)
		ret = regmap_read(priv->regmap, TFA987X_MTP5_R25, &mohm);
	if (ret)
		return ret;
	if (!(state & TFA987X_MTP0_CALIBRATED))
		return -ENODATA;

	return mohm;
}
EXPORT_SYMBOL_GPL(tfa987x_get_resistance);

static int tfa987x_level_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);

	guard(mutex)(&priv->lock);
	ucontrol->value.integer.value[0] = priv->level[mc->reg];

	return 0;
}

static int tfa987x_level_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);
	long val = ucontrol->value.integer.value[0];
	int ret = 0;

	if (val < 0 || val > mc->max)
		return -EINVAL;

	guard(mutex)(&priv->lock);
	if (priv->level[mc->reg] == val)
		return 0;
	priv->level[mc->reg] = val;
	/* While the booster runs, the protection counts on its own values */
	if (!tfa987x_is_boosted(priv))
		ret = tfa987x_set_field(priv, tfa987x_levels[mc->reg].reg,
					tfa987x_levels[mc->reg].max << tfa987x_levels[mc->reg].shift,
					val << tfa987x_levels[mc->reg].shift);

	return ret < 0 ? ret : 1;
}

static int tfa987x_boost_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);

	guard(mutex)(&priv->lock);
	ucontrol->value.integer.value[0] = priv->boost_enabled;

	return 0;
}

static int tfa987x_boost_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);
	bool enable = !!ucontrol->value.integer.value[0];
	int ret = 0;

	guard(mutex)(&priv->lock);
	if (priv->boost_enabled == enable)
		return 0;
	priv->boost_enabled = enable;
	if (priv->can_boost && priv->protected)
		ret = tfa987x_apply(component);

	return ret < 0 ? ret : 1;
}

static const struct snd_kcontrol_new tfa987x_controls[] = {
	SOC_SINGLE_BOOL_EXT("Amp Switch", 0, tfa987x_amp_switch_get, tfa987x_amp_switch_put),
	/* Only for the time with speaker protection */
	SOC_SINGLE_BOOL_EXT("Boost Switch", 0, tfa987x_boost_get, tfa987x_boost_put),
	/* Only for the time without */
	SOC_SINGLE_EXT("TDM Atten", TFA987X_LEVEL_ATTEN, 0, 15, 0,
		       tfa987x_level_get, tfa987x_level_put),
	SOC_SINGLE_EXT("Input Atten", TFA987X_LEVEL_INPUT, 0, 1, 0,
		       tfa987x_level_get, tfa987x_level_put),
	SOC_SINGLE_EXT("Amp Gain", TFA987X_LEVEL_GAIN, 0, 255, 0,
		       tfa987x_level_get, tfa987x_level_put),
	SOC_SINGLE("Clip Ctrl", TFA987X_AMP_CFG, 2, 7, 0),
	SOC_SINGLE("HPF Bypass", TFA987X_AUDIO_CTRL, 5, 1, 0),
};

/* 16 bits in 16 bit slots, everything else in 32 bit slots. Always two slots. */
static int tfa987x_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *codec_dai)
{
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(codec_dai->component);
	unsigned int bits = params_physical_width(params);
	int ret;

	if (bits != 16 && bits != 32)
		return -EINVAL;

	guard(mutex)(&priv->lock);
	ret = tfa987x_set_field(priv, TFA987X_TDM_CFG0, TFA987X_TDM_CFG0_FSBCLKS_MSK,
				FIELD_PREP(TFA987X_TDM_CFG0_FSBCLKS_MSK, bits == 32 ? 2 : 0));
	if (!ret)
		ret = tfa987x_set_field(priv, TFA987X_TDM_CFG1,
					TFA987X_TDM_CFG1_SLOTBITS_MSK,
					FIELD_PREP(TFA987X_TDM_CFG1_SLOTBITS_MSK, bits - 1));
	if (!ret)
		ret = tfa987x_set_field(priv, TFA987X_TDM_CFG2,
					TFA987X_TDM_CFG2_SWIDTH_MSK,
					FIELD_PREP(TFA987X_TDM_CFG2_SWIDTH_MSK, bits - 1));

	return ret;
}

static int tfa987x_digital_mute(struct snd_soc_dai *codec_dai, int mute, int stream)
{
	struct snd_soc_component *component = codec_dai->component;
	struct tfa987x_priv *priv = snd_soc_component_get_drvdata(component);

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	mutex_lock(&priv->lock);
	priv->muted = !!mute;
	tfa987x_sync_amp(component);
	mutex_unlock(&priv->lock);

	return 0;
}

/* The state machine of the chip may forget at a power-up that it is set up */
static int tfa987x_power_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);

	return snd_soc_component_update_bits(component, TFA987X_SYS_CTRL1,
					     TFA987X_SYS_CTRL1_MANSCONF_MSK,
					     TFA987X_SYS_CTRL1_MANSCONF_MSK) < 0 ? -EIO : 0;
}

static const struct snd_soc_dapm_widget tfa987x_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("Speaker"),
	SND_SOC_DAPM_OUT_DRV_E("PWUP", TFA987X_SYS_CTRL0, 0, 1, NULL, 0,
			       tfa987x_power_event, SND_SOC_DAPM_POST_PMU),
};

static const struct snd_soc_dapm_route tfa987x_dapm_routes[] = {
	{"PWUP", NULL, "HiFi Playback"},
	{"Speaker", NULL, "PWUP"},
};

static const struct snd_soc_component_driver tfa987x_component = {
	.controls		= tfa987x_controls,
	.num_controls		= ARRAY_SIZE(tfa987x_controls),
	.dapm_widgets		= tfa987x_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa987x_dapm_widgets),
	.dapm_routes		= tfa987x_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa987x_dapm_routes),
	.idle_bias_on		= 1,
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static const struct snd_soc_dai_ops tfa987x_dai_ops = {
	.hw_params = tfa987x_hw_params,
	.mute_stream = tfa987x_digital_mute,
};

static struct snd_soc_dai_driver tfa987x_dai = {
	.name = "tfa987x-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
				  SNDRV_PCM_FMTBIT_S32_LE,
		.rates		= SNDRV_PCM_RATE_48000,
		.rate_min	= 48000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa987x_dai_ops,
};

static const struct regmap_config tfa987x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0xff,
};

static bool tfa987x_setup_dcdc(struct device *dev, struct regmap *rmap, u16 rev)
{
	u32 mcc = 0, dcvof = 0, dcvos = 0, dctrip = 0, dctrip2 = 0;
	int i;
	u32 *dest[] = { &mcc, &dcvof, &dcvos, &dctrip, &dctrip2 };
	const char *props[] = { "max-coil-current",
	      "first-boost-voltage", "second-boost-voltage",
	      "first-boost-trip-lvl", "second-boost-trip-lvl" };

	for (i = 0; i < ARRAY_SIZE(props); i++) {
		int ret;
		ret = of_property_read_u32(dev->of_node, props[i], dest[i]);
		if (ret < 0 && ret != -EINVAL)
			return false;
	}

	if (!FIELD_FIT(TFA987X_DCDC_CTRL0_MCC_MSK, mcc) ||
	    !FIELD_FIT(TFA987X_DCDC_CTRL4_DCTRIP_MSK, dctrip) ||
	    !FIELD_FIT(TFA987X_DCDC_CTRL5_DCTRIP2_MSK, dctrip2))
		return false;

	switch (rev & 0xff) {
	case 0x72:
		if (!FIELD_FIT(TFA9872_DCDC_CTRL4_DCVOF_MSK, dcvof) ||
		    !FIELD_FIT(TFA9872_DCDC_CTRL0_DCVOS_MSK, dcvos))
			return false;

		if (dcvof)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL4,
					TFA9872_DCDC_CTRL4_DCVOF_MSK,
					FIELD_PREP(TFA9872_DCDC_CTRL4_DCVOF_MSK, dcvof));
		if (dcvos)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL0,
					TFA9872_DCDC_CTRL0_DCVOS_MSK,
					FIELD_PREP(TFA9872_DCDC_CTRL0_DCVOS_MSK, dcvos));
		break;
	case 0x73:
	case 0x74:
		if (!FIELD_FIT(TFA9874_DCDC_CTRL6_DCVOF_MSK, dcvof) ||
		    !FIELD_FIT(TFA9874_DCDC_CTRL6_DCVOS_MSK, dcvos))
			return false;

		if (dcvof)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL6,
					TFA9874_DCDC_CTRL6_DCVOF_MSK,
					FIELD_PREP(TFA9874_DCDC_CTRL6_DCVOF_MSK, dcvof));

		if (dcvos)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL6,
					TFA9874_DCDC_CTRL6_DCVOS_MSK,
					FIELD_PREP(TFA9874_DCDC_CTRL6_DCVOS_MSK, dcvos));
		break;
	default:
		return false;
	}

	if (dctrip)
		regmap_update_bits(rmap, TFA987X_DCDC_CTRL4,
					 TFA987X_DCDC_CTRL4_DCTRIP_MSK,
					 FIELD_PREP(TFA987X_DCDC_CTRL4_DCTRIP_MSK, dctrip));
	if (dctrip2)
		regmap_update_bits(rmap, TFA987X_DCDC_CTRL5,
					 TFA987X_DCDC_CTRL5_DCTRIP2_MSK,
					 FIELD_PREP(TFA987X_DCDC_CTRL5_DCTRIP2_MSK, dctrip2));
	if (mcc)
		regmap_update_bits(rmap, TFA987X_DCDC_CTRL0,
					 TFA987X_DCDC_CTRL0_MCC_MSK |
					 TFA987X_DCDC_CTRL0_DCIE_MSK,
					 FIELD_PREP(TFA987X_DCDC_CTRL0_MCC_MSK, mcc) |
					 TFA987X_DCDC_CTRL0_DCIE_MSK);
	return mcc || dcvof || dcvos || dctrip || dctrip2;
}

/*
 * Revision 0c74 with the settings that NXP calls optimal and the current sense
 * that the speaker protection needs. Most of it is hidden without the key.
 */
static const struct {
	u8 reg;
	u16 mask;
	u16 val;
} tfa9874_settings[] = {
	{ 0x02, 0xffff, 0x22c8 },	/* 48 kHz, delay between voltage and current */
	{ 0x04, 0x0003, 0x0000 },	/* PLL runs from the bit clock */
	{ 0x53, 0xffff, 0x003e },
	{ 0x56, 0xffff, 0x0400 },
	{ 0x58, 0x01f0, 0x0010 },
	{ 0x61, 0x003c, 0x003c },	/* gain of the channel for the booster */
	{ 0x68, 0x007f, 0x004b },	/* what the feedback slots carry */
	{ 0x6f, 0xffff, 0x00a5 },	/* current sense compensation */
	{ 0x70, 0xffff, 0x07e0 },	/* at most 12 of 15 steps of coil current */
	{ 0x73, 0xffff, 0x0047 },
	{ 0x74, 0xffff, 0x50a8 },	/* booster follows the signal */
	{ 0x75, 0xffff, 0x9028 },
	{ 0x80, 0xffff, 0x0000 },
	{ 0x83, 0xffff, 0x0799 },
	{ 0x84, 0xffff, 0x0081 },
	{ 0x85, 0x001a, 0x0002 },
	{ 0x88, 0x0003, 0x0002 },
	{ 0xb0, 0x0020, 0x0000 },
	{ 0xc4, 0x2000, 0x0000 },
};

static int tfa9874_setup(struct regmap *rmap, u32 slot)
{
	unsigned int seed;
	int ret, i;

	ret = regmap_write(rmap, TFA987X_KEY, TFA987X_KEY_UNHIDE);
	if (!ret)
		ret = regmap_read(rmap, TFA987X_KEY1_SEED, &seed);
	if (!ret)
		ret = regmap_write(rmap, TFA987X_KEY1, seed ^ TFA987X_KEY1_XOR);
	for (i = 0; !ret && i < ARRAY_SIZE(tfa9874_settings); i++)
		ret = regmap_update_bits(rmap, tfa9874_settings[i].reg,
					 tfa9874_settings[i].mask,
					 tfa9874_settings[i].val);
	/* Current of the speaker in its own slot; the slot of the voltage stays unused */
	if (!ret)
		ret = regmap_update_bits(rmap, TFA987X_TDM_CFG6, TFA987X_TDM_CFG6_CSS_MSK,
					 FIELD_PREP(TFA987X_TDM_CFG6_CSS_MSK, slot));
	if (!ret)
		ret = regmap_update_bits(rmap, TFA987X_TDM_CFG7, TFA987X_TDM_CFG7_VSS_MSK,
					 FIELD_PREP(TFA987X_TDM_CFG7_VSS_MSK, !slot));
	if (!ret)
		ret = regmap_write(rmap, TFA987X_KEY1, 0);
	if (!ret)
		ret = regmap_write(rmap, TFA987X_KEY, 0);

	return ret;
}

static int tfa987x_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct tfa987x_priv *priv;
	struct regmap *rmap;
	unsigned int rev;
	u32 channel_index = 0;
	int ret, i;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	mutex_init(&priv->lock);
	priv->amp_enabled = true;
	priv->muted = true;
	priv->boost_enabled = true;
	priv->level[TFA987X_LEVEL_ATTEN] = 6;
	priv->level[TFA987X_LEVEL_GAIN] = TFA987X_GAIN_UNBOOSTED;
	priv->boosted_atten = tfa987x_levels[TFA987X_LEVEL_ATTEN].boosted;
	of_property_read_u32(dev->of_node, "boost-attenuation", &priv->boosted_atten);
	dev_set_drvdata(dev, priv);

	rmap = devm_regmap_init_i2c(i2c, &tfa987x_regmap_config);
	if (IS_ERR(rmap))
		return PTR_ERR(rmap);
	priv->regmap = rmap;

	ret = regmap_read(rmap, TFA987X_REV, &rev);
	if (ret < 0) {
		dev_err(dev, "Failed to read revision register: %d\n", ret);
		return ret;
	}

	switch (rev) {
		case 0x0b73:
		case 0x1b72:
		case 0x2b72:
		case 0x3b72:
		case 0x0c74:
			dev_info(dev, "Chip revision: 0x%04x\n", rev);
			break;
		default:
			dev_err(dev, "Unsupported chip revision: 0x%04x\n", rev);
			return -ENODEV;
	}

	of_property_read_u32(dev->of_node, "sound-channel", &channel_index);

	/* Perform soft reset */
	regmap_write(rmap, TFA987X_SYS_CTRL0, TFA987X_SYS_CTRL0_I2CR_MSK);

	if (rev == 0x0c74) {
		ret = tfa9874_setup(rmap, channel_index);
		if (ret)
			return dev_err_probe(dev, ret, "setup failed\n");
	}

	/* The booster stays off until something protects the speaker */
	priv->can_boost = tfa987x_setup_dcdc(dev, rmap, rev);
	regmap_update_bits(rmap, TFA987X_SYS_CTRL0, TFA987X_SYS_CTRL0_DCDC_MSK, 0);

	/* Disable DPSA */
	regmap_update_bits(rmap, TFA987X_AUDIO_CTRL,
				 TFA987X_AUDIO_CTRL_DPSA_MSK, 0);

	/* Setup TDM 16 bit 1 slot config */
	regmap_update_bits(rmap, TFA987X_TDM_CFG0,
				 TFA987X_TDM_CFG0_FSBCLKS_MSK,
				 FIELD_PREP(TFA987X_TDM_CFG0_FSBCLKS_MSK, 0));
	regmap_update_bits(rmap, TFA987X_TDM_CFG1,
				 TFA987X_TDM_CFG1_NSLOTS_MSK |
				 TFA987X_TDM_CFG1_SLOTBITS_MSK,
				 FIELD_PREP(TFA987X_TDM_CFG1_NSLOTS_MSK, 1) |
				 FIELD_PREP(TFA987X_TDM_CFG1_SLOTBITS_MSK, 15));
	regmap_update_bits(rmap, TFA987X_TDM_CFG2,
				 TFA987X_TDM_CFG2_SWIDTH_MSK,
				 FIELD_PREP(TFA987X_TDM_CFG2_SWIDTH_MSK, 15));

	/* No current/voltage sense over TDM */
	regmap_update_bits(rmap, TFA987X_TDM_CFG3,
				 TFA987X_TDM_CFG3_SPKE_MSK |
				 TFA987X_TDM_CFG3_DCE_MSK |
				 TFA987X_TDM_CFG3_CSE_MSK |
				 TFA987X_TDM_CFG3_VSE_MSK,
				 TFA987X_TDM_CFG3_SPKE_MSK);
	/* Avoid TDMSPKS == TDMDCS collision (triggers TDMERR/TDMLUTER on slot 1) */
	regmap_update_bits(rmap, TFA987X_TDM_CFG6,
			   TFA987X_TDM_CFG6_SPKS_MSK |
			   TFA987X_TDM_CFG6_DCS_MSK,
			   FIELD_PREP(TFA987X_TDM_CFG6_SPKS_MSK, channel_index) |
			   FIELD_PREP(TFA987X_TDM_CFG6_DCS_MSK, channel_index ? 0 : 1));

	for (i = 0; i < TFA987X_LEVEL_NUM; i++)
		regmap_update_bits(rmap, tfa987x_levels[i].reg,
				   tfa987x_levels[i].max << tfa987x_levels[i].shift,
				   priv->level[i] << tfa987x_levels[i].shift);

	if ((rev & 0xff) == 0x72)
		regmap_update_bits(rmap, TFA987X_MODE1_DET1,
				 TFA987X_MODE1_DET1_LPM1MODE_MSK,
				 FIELD_PREP(TFA987X_MODE1_DET1_LPM1MODE_MSK, 1));

	/* Turn on this thing */
	regmap_update_bits(rmap, TFA987X_SYS_CTRL0,
				 TFA987X_SYS_CTRL0_PWDN_MSK, 0);

	regmap_update_bits(rmap, TFA987X_SYS_CTRL1,
				 TFA987X_SYS_CTRL1_MANSCONF_MSK,
				 TFA987X_SYS_CTRL1_MANSCONF_MSK);

	return devm_snd_soc_register_component(dev, &tfa987x_component,
						    &tfa987x_dai, 1);
}

static const struct of_device_id tfa987x_of_match[] = {
	{ .compatible = "nxp,tfa9872" },
	{ .compatible = "nxp,tfa9873" },
	{ .compatible = "nxp,tfa9874" },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa987x_of_match);

static struct i2c_driver tfa987x_i2c_driver = {
	.driver = {
		.name = "tfa987x",
		.of_match_table = tfa987x_of_match,
	},
	.probe = tfa987x_i2c_probe,
};
module_i2c_driver(tfa987x_i2c_driver);

MODULE_DESCRIPTION("ASoC NXP Semiconductors TFA9872/TFA9873/TFA9874 driver");
MODULE_LICENSE("GPL v2");
