// SPDX-License-Identifier: GPL-3.0-or-later
// Reads PCM WAV files.
#include <string.h>
#include "n70_wav.h"

static uint32_t le(const uint8_t *data, unsigned count)
{
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++)
        v |= (uint32_t)data[i] << (8u * i);
    return v;
}

int n70_wav_parse(struct n70_wav *wav, const uint8_t *bytes, uint32_t size)
{
    struct n70_wav parsed = {0};
    uint32_t length = 0;
    if (size < 12 || memcmp(bytes, "RIFF", 4) || memcmp(bytes + 8, "WAVE", 4) ||
        le(bytes + 4, 4) != size - 8u)
        return 0;
    for (uint32_t pos = 12; pos < size;) {
        if (size - pos < 8u)
            return 0;
        const uint8_t *tag = bytes + pos;
        const uint8_t *chunk = tag + 8;
        uint32_t span = le(tag + 4, 4);
        pos += 8u;
        if (span > size - pos || (span & 1u) > size - pos - span)
            return 0;
        if (!memcmp(tag, "fmt ", 4)) {
            if (parsed.rate || span < 16 || le(chunk, 2) != 1 || le(chunk + 2, 2) != 1)
                return 0;
            uint32_t rate = le(chunk + 4, 4), bits = le(chunk + 14, 2);
            if (rate < 4000 || rate > 48000 || (bits != 8 && bits != 16))
                return 0;
            parsed.rate = rate;
            parsed.width = bits / 8;
            if (le(chunk + 12, 2) != parsed.width || le(chunk + 8, 4) != rate * parsed.width)
                return 0;
        } else if (!memcmp(tag, "data", 4)) {
            if (parsed.samples || !span)
                return 0;
            parsed.samples = chunk;
            length = span;
        }
        pos += span + (span & 1u);
    }
    if (!parsed.samples || !parsed.width || length % parsed.width ||
        length / parsed.width > (UINT32_MAX - parsed.rate) / N70_PCM_RATE)
        return 0;
    parsed.count = length / parsed.width;
    *wav = parsed;
    return 1;
}

static int32_t source_sample(const struct n70_wav *wav, uint32_t index)
{
    if (wav->width == 1)
        return ((int32_t)wav->samples[index] - 128) * 256;
    uint32_t raw = le(wav->samples + index * 2u, 2);
    return raw < 0x8000u ? (int32_t)raw : (int32_t)raw - 65536;
}

int16_t n70_wav_sample(const struct n70_wav *wav, uint32_t phase)
{
    uint32_t sample = phase / N70_PCM_RATE;
    if (sample >= wav->count)
        return 0;
    int32_t a = source_sample(wav, sample);
    if (sample + 1u == wav->count)
        return (int16_t)a;
    int32_t b = source_sample(wav, sample + 1u);
    return (int16_t)(a + (b - a) * (int32_t)(phase % N70_PCM_RATE) / N70_PCM_RATE);
}
