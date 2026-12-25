// SPDX-License-Identifier: GPL-2.0-only
/*
 * Speaker protection for TFA98xx amplifiers in the audio DSP
 *
 * TFA9872, TFA9873 and TFA9874 can boost their supply, but they have no DSP of
 * their own. The small speakers of a phone don't survive loud music with that
 * supply, so a module in the path of the AFE port keeps the membranes and the
 * voice coils within their limits. It needs to know the current through the
 * speakers. The amplifiers send it back on the capture side of the interface,
 * where a second module picks it up.
 *
 * What the speakers can take was measured by the vendor. The settings come as a
 * list from a firmware file. Without it, or when the DSP refuses any of them,
 * the amplifiers stay at their unboosted supply and a low gain.
 *
 * Copyright (c) 2026 bibindasb
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/tfa987x.h>
#include "q6afe.h"
#include "q6afe-tfadsp.h"
#include "q6core.h"

#define TFADSP_FW_MAGIC			0x44414654	/* TFAD */
#define TFADSP_FW_VERSION		1

/* Path of the port without any protection */
#define AFE_TOPOLOGY_ID_RX_DEFAULT	0x000112fc

#define TFADSP_MODULE_RX		0x1000b911
#define TFADSP_PARAM_RX_CFG		0x1000b921
/* Message to the module: resistances of both voice coils at 25 degrees */
#define TFADSP_MSG_SET_RE25		0x008105
/* What the vendor accepts as a healthy speaker, in milliohm */
#define TFADSP_RE25_MIN			5000
#define TFADSP_RE25_MAX			8000

#define TFADSP_NUM_SPEAKERS		2

/* Tells the DSP to which playback port the feedback of a capture port belongs */
#define AFE_MODULE_FEEDBACK		0x00010257
#define AFE_PARAM_ID_FEEDBACK_PATH_CFG	0x0001022c

struct afe_param_id_feedback_path_cfg {
	__le32 minor_version;
	__le32 dst_portid;
	__le32 num_channels;
	__le32 chan_info[4];
} __packed;
#define TFADSP_MAX_PARAM		2048

enum tfadsp_fw_type {
	TFADSP_FW_TOPOLOGIES,
	TFADSP_FW_RX_TOPOLOGY,
	TFADSP_FW_RX_PARAM,
	TFADSP_FW_TX_TOPOLOGY,
	TFADSP_FW_TX_PARAM,
};

struct tfadsp_fw_header {
	__le32 magic;
	__le32 version;
	__le32 count;
} __packed;

struct tfadsp_fw_entry {
	__le32 type;
	__le32 module_id;
	__le32 param_id;
	__le32 size;
	u8 data[];
} __packed;

struct q6afe_tfadsp {
	struct device *dev;
	const char *fw_name;
	const struct firmware *fw;
	/* In the order of the slots, that is how the module expects the resistances */
	struct device_node *amps[TFADSP_NUM_SPEAKERS];
	struct q6afe_port *tx;
	u32 tx_sd_line_mask;
	int rx_id;
	/* Protects the switch and the state of the feedback port */
	struct mutex lock;
	bool enabled;
	bool failed;
	bool registered;
	bool active;
	bool topology_set;
};

static int tfadsp_check_fw(struct q6afe_tfadsp *t, const struct firmware *fw)
{
	const struct tfadsp_fw_header *h = (const void *)fw->data;
	const struct tfadsp_fw_entry *e;
	size_t pos = sizeof(*h);
	u32 i, size;

	if (fw->size < sizeof(*h) || le32_to_cpu(h->magic) != TFADSP_FW_MAGIC ||
	    le32_to_cpu(h->version) != TFADSP_FW_VERSION)
		return -EINVAL;

	for (i = 0; i < le32_to_cpu(h->count); i++) {
		if (fw->size - pos < sizeof(*e))
			return -EINVAL;
		e = (const void *)(fw->data + pos);
		size = le32_to_cpu(e->size);
		pos += sizeof(*e);
		if (!size || size % 4 || size > TFADSP_MAX_PARAM || size > fw->size - pos)
			return -EINVAL;
		if (le32_to_cpu(e->type) == TFADSP_FW_RX_TOPOLOGY ||
		    le32_to_cpu(e->type) == TFADSP_FW_TX_TOPOLOGY)
			if (size != sizeof(__le32))
				return -EINVAL;
		pos += size;
	}

	return pos == fw->size ? 0 : -EINVAL;
}

static int tfadsp_load(struct q6afe_tfadsp *t)
{
	const struct firmware *fw;
	int ret;

	if (t->fw)
		return 0;

	ret = firmware_request_nowarn(&fw, t->fw_name, t->dev);
	if (ret) {
		dev_info(t->dev, "no %s (%d), speakers stay quiet\n", t->fw_name, ret);
		return ret;
	}
	ret = tfadsp_check_fw(t, fw);
	if (ret) {
		dev_err(t->dev, "%s is broken\n", t->fw_name);
		release_firmware(fw);
		return ret;
	}
	t->fw = fw;

	return 0;
}

/* All entries of one or two types, in the order of the file */
static int tfadsp_send(struct q6afe_tfadsp *t, struct q6afe_port *port,
		       enum tfadsp_fw_type topology, enum tfadsp_fw_type param)
{
	const struct tfadsp_fw_header *h = (const void *)t->fw->data;
	const u8 *pos = t->fw->data + sizeof(*h);
	const struct tfadsp_fw_entry *e;
	u32 i, type, size;
	int ret;

	for (i = 0; i < le32_to_cpu(h->count); i++, pos += sizeof(*e) + size) {
		e = (const void *)pos;
		type = le32_to_cpu(e->type);
		size = le32_to_cpu(e->size);

		if (type == TFADSP_FW_TOPOLOGIES && type == topology)
			ret = q6core_register_topologies(e->data, size);
		else if (type == topology)
			ret = q6afe_port_set_topology(port, le32_to_cpup((const __le32 *)e->data));
		else if (type == param)
			ret = q6afe_port_set_module_param(port, le32_to_cpu(e->module_id),
							  le32_to_cpu(e->param_id),
							  e->data, size);
		else
			continue;
		if (ret) {
			dev_err(t->dev, "DSP refuses entry %u (%u, %08x, %u bytes): %d\n",
				i, type, le32_to_cpu(e->param_id), size, ret);
			return ret;
		}
	}

	return 0;
}

/* Without this the DSP refuses to start the feedback port with its topology */
static int tfadsp_link_feedback(struct q6afe_tfadsp *t)
{
	struct afe_param_id_feedback_path_cfg cfg = {
		.minor_version = cpu_to_le32(1),
		.dst_portid = cpu_to_le32(q6afe_get_port_id(t->rx_id)),
		.num_channels = cpu_to_le32(TFADSP_NUM_SPEAKERS),
	};
	int i;

	for (i = 0; i < TFADSP_NUM_SPEAKERS; i++)
		cfg.chan_info[i] = cpu_to_le32(i + 1);

	return q6afe_port_set_module_param(t->tx, AFE_MODULE_FEEDBACK,
					   AFE_PARAM_ID_FEEDBACK_PATH_CFG,
					   &cfg, sizeof(cfg));
}

static int tfadsp_start_feedback(struct q6afe_tfadsp *t, const struct q6afe_i2s_cfg *rx_cfg)
{
	struct q6afe_i2s_cfg cfg = *rx_cfg;
	int ret;

	if (!t->tx) {
		/* The capture side always comes right after the playback side */
		t->tx = q6afe_port_get_from_id(t->dev, t->rx_id + 1);
		if (IS_ERR(t->tx)) {
			ret = PTR_ERR(t->tx);
			t->tx = NULL;
			return ret;
		}
	}

	cfg.sd_line_mask = t->tx_sd_line_mask;
	ret = q6afe_i2s_port_prepare(t->tx, &cfg);
	if (!ret)
		ret = tfadsp_link_feedback(t);
	if (!ret)
		ret = tfadsp_send(t, t->tx, TFADSP_FW_TX_TOPOLOGY, TFADSP_FW_TX_PARAM);
	if (!ret)
		ret = q6afe_port_start(t->tx);

	return ret;
}

/**
 * q6afe_tfadsp_prepare() - Put the protection into the path of a port
 * @t: speaker protection
 * @rx: playback port, prepared but not started
 * @rx_cfg: configuration of the port
 *
 * Return: zero, also when the port has to run without protection
 */
int q6afe_tfadsp_prepare(struct q6afe_tfadsp *t, struct q6afe_port *rx,
			 const struct q6afe_i2s_cfg *rx_cfg)
{
	int ret;

	guard(mutex)(&t->lock);

	if (t->active || t->failed)
		return 0;

	if (!t->enabled || tfadsp_load(t)) {
		if (t->topology_set &&
		    !q6afe_port_set_topology(rx, AFE_TOPOLOGY_ID_RX_DEFAULT))
			t->topology_set = false;
		return 0;
	}

	if (!t->registered) {
		ret = tfadsp_send(t, NULL, TFADSP_FW_TOPOLOGIES, TFADSP_FW_TOPOLOGIES);
		if (ret)
			goto fail;
		t->registered = true;
	}

	ret = tfadsp_start_feedback(t, rx_cfg);
	if (ret)
		goto fail;

	t->topology_set = true;
	ret = tfadsp_send(t, rx, TFADSP_FW_RX_TOPOLOGY, TFADSP_FW_RX_PARAM);
	if (ret) {
		q6afe_port_stop(t->tx);
		q6afe_port_set_topology(rx, AFE_TOPOLOGY_ID_RX_DEFAULT);
		goto fail;
	}
	t->active = true;

	return 0;

fail:
	/* What the DSP refuses once, it refuses every time */
	dev_err(t->dev, "no speaker protection, speakers stay quiet\n");
	t->failed = true;

	return 0;
}

static struct snd_soc_component *tfadsp_find_amp(struct snd_pcm_substream *substream,
						 struct device_node *np)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *dai;
	int i;

	for_each_rtd_codec_dais(rtd, i, dai)
		if (dai->component->dev->of_node == np)
			return dai->component;

	return NULL;
}

/* The module knows the temperature of the coils only with their own resistances */
static int tfadsp_send_resistances(struct q6afe_tfadsp *t, struct q6afe_port *rx,
				   struct snd_pcm_substream *substream)
{
	struct snd_soc_component *amp;
	u8 msg[12] = {};
	int i, mohm;
	u32 val;

	put_unaligned_be24(TFADSP_MSG_SET_RE25, msg);
	for (i = 0; i < TFADSP_NUM_SPEAKERS; i++) {
		amp = tfadsp_find_amp(substream, t->amps[i]);
		if (!amp)
			return -ENODEV;
		mohm = tfa987x_get_resistance(amp);
		if (mohm < 0)
			return mohm;
		if (mohm < TFADSP_RE25_MIN || mohm > TFADSP_RE25_MAX) {
			dev_err(t->dev, "speaker %d has %d mOhm\n", i, mohm);
			return -ERANGE;
		}
		val = mult_frac(mohm, 65536, 1000);
		put_unaligned_be24(val, msg + 3 + 3 * i);
	}

	return q6afe_port_set_module_param(rx, TFADSP_MODULE_RX, TFADSP_PARAM_RX_CFG,
					   msg, sizeof(msg));
}

static void tfadsp_set_amps(struct q6afe_tfadsp *t, struct snd_pcm_substream *substream,
			    bool on)
{
	struct snd_soc_component *amp;
	int i, ret;

	for (i = 0; i < TFADSP_NUM_SPEAKERS; i++) {
		amp = tfadsp_find_amp(substream, t->amps[i]);
		ret = amp ? tfa987x_set_protected(amp, on) : -ENODEV;
		if (ret < 0)
			dev_err(t->dev, "amplifier %d: %d\n", i, ret);
	}
}

/* The port runs: now the amplifiers may use their full supply */
void q6afe_tfadsp_started(struct q6afe_tfadsp *t, struct q6afe_port *rx,
			  struct snd_pcm_substream *substream)
{
	int ret;

	guard(mutex)(&t->lock);

	if (!t->active)
		return;
	ret = tfadsp_send_resistances(t, rx, substream);
	if (ret) {
		dev_err(t->dev, "resistances of the speakers: %d, they stay quiet\n", ret);
		return;
	}
	tfadsp_set_amps(t, substream, true);
}

void q6afe_tfadsp_stopping(struct q6afe_tfadsp *t, struct snd_pcm_substream *substream)
{
	guard(mutex)(&t->lock);

	if (t->active)
		tfadsp_set_amps(t, substream, false);
}

void q6afe_tfadsp_stopped(struct q6afe_tfadsp *t)
{
	guard(mutex)(&t->lock);

	if (t->active)
		q6afe_port_stop(t->tx);
	t->active = false;
}

bool q6afe_tfadsp_is_for(struct q6afe_tfadsp *t, int id)
{
	return t && t->rx_id == id;
}

bool q6afe_tfadsp_get_enabled(struct q6afe_tfadsp *t)
{
	return READ_ONCE(t->enabled);
}

/* Takes effect the next time that the port starts */
void q6afe_tfadsp_set_enabled(struct q6afe_tfadsp *t, bool on)
{
	guard(mutex)(&t->lock);
	WRITE_ONCE(t->enabled, on);
}

static void q6afe_tfadsp_release(void *data)
{
	struct q6afe_tfadsp *t = data;
	int i;

	if (t->tx)
		q6afe_port_put(t->tx);
	release_firmware(t->fw);
	for (i = 0; i < TFADSP_NUM_SPEAKERS; i++)
		of_node_put(t->amps[i]);
}

struct q6afe_tfadsp *q6afe_tfadsp_parse(struct device *dev, struct device_node *np,
					int rx_id)
{
	struct q6afe_tfadsp *t;
	u32 line;
	int i, ret;

	if (!of_property_present(np, "firmware-name"))
		return NULL;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return NULL;
	t->dev = dev;
	t->rx_id = rx_id;
	mutex_init(&t->lock);

	ret = of_property_read_string(np, "firmware-name", &t->fw_name);
	if (!ret)
		ret = of_property_read_u32(np, "nxp,feedback-sd-line", &line);
	if (ret) {
		dev_err(dev, "speaker protection: no name or no line\n");
		return NULL;
	}
	t->tx_sd_line_mask = BIT(line);

	for (i = 0; i < TFADSP_NUM_SPEAKERS; i++)
		t->amps[i] = of_parse_phandle(np, "nxp,amplifiers", i);
	if (devm_add_action_or_reset(dev, q6afe_tfadsp_release, t))
		return NULL;
	if (!t->amps[0] || !t->amps[1]) {
		dev_err(dev, "speaker protection: no amplifiers\n");
		return NULL;
	}

	return t;
}
