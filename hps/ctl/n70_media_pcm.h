/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef N70_MEDIA_PCM_H
#define N70_MEDIA_PCM_H
#include <stdint.h>

struct n70_media_pcm {
    int16_t *samples;
    uint32_t frames;
    unsigned channels;
};

/* On success the caller owns samples. The buffer contains packed 24 kHz PCM. */
int n70_media_decode(struct n70_media_pcm *, const uint8_t *, uint32_t size);

#endif
