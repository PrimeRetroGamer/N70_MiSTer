/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef N70_MIDI_MIX_H
#define N70_MIDI_MIX_H

#include <stdint.h>
#include "NeoBAE.h"

enum { N70_MIDI_UNITY = 65536 };

struct n70_midi_dynamics {
    int32_t gain;
};

int n70_midi_voice_metric(const unsigned char *midi, uint32_t length);
int32_t n70_midi_headroom(unsigned voice_metric);
void n70_midi_stream_dynamics(int32_t *pcm, uint32_t samples, void *context);
void n70_midi_final_dynamics(int32_t *pcm, uint32_t samples, int32_t *gain);
void BAEMixer_SetMobileDLSMix(BAEMixer mixer, int32_t gain,
                             void (*process)(int32_t *, uint32_t, void *), void *context);
void BAEMixer_RenderWide(BAEMixer mixer, int32_t *pcm, int32_t frames);

#endif
