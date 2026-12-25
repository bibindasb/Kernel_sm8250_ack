/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * TFA9872/TFA9873/TFA9874 amplifiers: interface for the code that runs the
 * speaker protection somewhere else
 */
#ifndef __SOUND_TFA987X_H
#define __SOUND_TFA987X_H

#include <linux/errno.h>
#include <linux/types.h>

struct snd_soc_component;

#if IS_REACHABLE(CONFIG_SND_SOC_TFA987X)
int tfa987x_set_protected(struct snd_soc_component *component, bool on);
int tfa987x_get_resistance(struct snd_soc_component *component);
#else
static inline int tfa987x_set_protected(struct snd_soc_component *component, bool on)
{
	return -ENODEV;
}

static inline int tfa987x_get_resistance(struct snd_soc_component *component)
{
	return -ENODEV;
}
#endif

#endif
