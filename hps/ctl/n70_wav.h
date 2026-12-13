/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef N70_WAV_H
#define N70_WAV_H

#include <stdint.h>

enum { N70_PCM_RATE = 24000 };

struct n70_wav {
    const uint8_t *samples;
    uint32_t count, rate;
    unsigned width;
};

/* The caller retains the file for as long as it uses the decoded view. */
int n70_wav_parse(struct n70_wav *wav, const uint8_t *bytes, uint32_t size);
int16_t n70_wav_sample(const struct n70_wav *wav, uint32_t phase);

#endif
