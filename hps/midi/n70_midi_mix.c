// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed-point mixing for the Java MIDI player: logarithm and exponent as the synth's DLS code computes them.
#include "n70_midi_mix.h"
#include "GenDLS_MobileBAE_Tables.h"

static int32_t dls_log10_q16(int32_t value)
{
    int32_t v = value <= 0 ? 1 : value;
    int32_t bias = 0;
    while (v >= 0xA0000) {
        v /= 10;
        bias += 0x10000;
    }
    while (v < 0x10000) {
        v *= 10;
        bias -= 0x10000;
    }
    int32_t x = v >> 7;
    int32_t index = (x - 512) / 9;
    if (index < 0)
        index = 0;
    if (index > 511)
        index = 511;
    int32_t fraction = x - 9 * index - 512;
    return bias + LOG10_TABLE[index] + ((LOG10_TABLE[index + 1] - LOG10_TABLE[index]) * fraction) / 9;
}

static int32_t exponent_table_scale(int32_t value, int32_t scale)
{
    uint32_t value_u = (uint32_t)value;
    uint32_t scale_u = (uint32_t)scale;
    uint32_t low = ((value_u & 0xFFFF) * (scale_u & 0xFFFF)) >> 16;
    uint32_t high = (value_u & 0xFFFF) * (scale_u >> 16) + scale_u * (value_u >> 16);
    return (int32_t)((high + low + 128) >> 8);
}

static int32_t dls_exp10_q16(int32_t x)
{
    if (x < -315652)
        return 1;
    int32_t value = x;
    uint32_t scale = 0x1000000u;
    while (value >= 0x10000) {
        value -= 0x10000;
        scale *= 10u;
    }
    while (value < 0 && scale != 0) {
        value += 0x10000;
        scale /= 10u;
    }
    int32_t index = value >> 7;
    int32_t rem = (int32_t)((uint32_t)value & 0x7F);
    int32_t table_value = EXP10_INTERP_TABLE[index]
        + ((int32_t)(((int64_t)(EXP10_INTERP_TABLE[index + 1] - EXP10_INTERP_TABLE[index]) * rem) >> 7));
    return exponent_table_scale(table_value, (int32_t)scale);
}

static int32_t mul_q16(int32_t value, int32_t gain)
{
    return (int32_t)(((int64_t)value * gain) >> 16);
}

struct dynamics_preset {
    int32_t threshold_pcm;
    int32_t ceiling_db;
    int32_t ratio_reciprocal;
    int32_t quiet_gain;
    int32_t attack_smoothing;
    int32_t release_smoothing;
};

// The final mix bus as the synth initializes it.
static const struct dynamics_preset g_final_mix = {7476608, -16384, 6553, 72690, 0, 10322};
static const struct dynamics_preset g_midi_stream = {838912, 1572864, 13107, 413508, 31289, 60896};

// Signed 24-bit PCM units carried in int32_t, with headroom above full scale.
static void dynamics(int32_t *buffer, unsigned count, int32_t *current_gain,
                     const struct dynamics_preset *preset)
{
    enum { FULL_GAIN = 65536 };
    uint32_t peak = 0;
    for (unsigned i = 0; i < count; ++i) {
        uint32_t value = buffer[i] < 0 ? 0u - (uint32_t)buffer[i] : (uint32_t)buffer[i];
        if (value > peak)
            peak = value;
    }
    int32_t target = preset->quiet_gain;
    if (peak > (uint32_t)preset->threshold_pcm) {
        int32_t peak_db = 20 * dls_log10_q16(peak >> 7);
        int32_t compressed_db = mul_q16(peak_db, preset->ratio_reciprocal);
        if (compressed_db > preset->ceiling_db)
            compressed_db = preset->ceiling_db;
        target = dls_exp10_q16((compressed_db - peak_db) / 20);
    }
    int32_t gain = *current_gain;
    int32_t step = 0;
    int32_t smoothing = target < gain ? preset->attack_smoothing : preset->release_smoothing;
    if (smoothing == 0) {
        gain = *current_gain = target;
    } else {
        *current_gain = gain + mul_q16(target - gain, FULL_GAIN - smoothing);
        step = (*current_gain - gain) / (int32_t)count;
    }
    for (unsigned i = 0; i < count; i++) {
        buffer[i] = mul_q16(buffer[i], gain);
        if (i >= (count & ~3u))
            gain += step;
        else if ((i & 3u) == 3u)
            gain += 4 * step;
    }
}

int32_t n70_midi_headroom(unsigned voice_metric)
{
    return dls_exp10_q16(-dls_log10_q16((int32_t)(voice_metric << 16)) / 2);
}

void n70_midi_stream_dynamics(int32_t *pcm, uint32_t samples, void *context)
{
    struct n70_midi_dynamics *state = context;
    if (samples)
        dynamics(pcm, samples, &state->gain, &g_midi_stream);
}

void n70_midi_final_dynamics(int32_t *pcm, uint32_t samples, int32_t *gain)
{
    if (samples)
        dynamics(pcm, samples, gain, &g_final_mix);
}
