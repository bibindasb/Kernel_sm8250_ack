/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6AFE_TFADSP_H__
#define __Q6AFE_TFADSP_H__

#include "q6afe.h"

struct device;
struct device_node;
struct q6afe_tfadsp;
struct snd_pcm_substream;

struct q6afe_tfadsp *q6afe_tfadsp_parse(struct device *dev, struct device_node *np,
					int rx_id);
bool q6afe_tfadsp_is_for(struct q6afe_tfadsp *t, int id);
bool q6afe_tfadsp_get_enabled(struct q6afe_tfadsp *t);
void q6afe_tfadsp_set_enabled(struct q6afe_tfadsp *t, bool on);
int q6afe_tfadsp_prepare(struct q6afe_tfadsp *t, struct q6afe_port *rx,
			 const struct q6afe_i2s_cfg *rx_cfg);
void q6afe_tfadsp_started(struct q6afe_tfadsp *t, struct q6afe_port *rx,
			  struct snd_pcm_substream *substream);
void q6afe_tfadsp_stopping(struct q6afe_tfadsp *t, struct snd_pcm_substream *substream);
void q6afe_tfadsp_stopped(struct q6afe_tfadsp *t);

#endif
