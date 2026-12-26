// SPDX-License-Identifier: GPL-3.0-or-later
// Tunes in the ringing tone format of Nokia's Smart Messaging, as Java games and messages carry them, for tone.c.
//
// A stream of bits: the number of commands, the commands (each starts on a byte), a name, the number of patterns. A
// pattern is an id, how often it repeats, and its instructions; with no instructions it is an earlier one again. The
// instructions are notes, and settings that last until the next of their kind.
#include "dsp.h"

enum { CMD_UNICODE = 0x22, CMD_RINGING_TONE = 0x25, CMD_SOUND = 0x1D };
enum { SONG_BASIC = 1, SONG_TEMPORARY = 2 };
enum { INS_PATTERN, INS_NOTE, INS_SCALE, INS_STYLE, INS_TEMPO, INS_VOLUME };
enum { STYLE_NATURAL, STYLE_CONTINUOUS, STYLE_STACCATO };
#define FOREVER         15u                 // a repeat count
#define DEFAULT_TEMPO   8u                  // 63 quarters a minute
#define DEFAULT_SCALE   1u
#define MIDDLE_C        25u                 // tone_note's number for the lowest scale's C
#define FULL_NOTE_MS    240000u             // at one quarter a minute

struct reader { const uint8_t *p; uint32_t at, end; };      // in bits
struct tune {
    struct reader r;
    struct tone_seg *seg;
    uint32_t n, max, scale, style, tempo, volume;
    struct { uint32_t at, n; } seen[4];     // the patterns so far, by their id
};

// past the end the bits are 0, and at is over end
static uint32_t bits(struct reader *r, uint32_t n)
{
    uint32_t v = 0;

    for (; n; n--, r->at++)
        v = v << 1 | (r->at < r->end ? r->p[r->at >> 3] >> (7u - (r->at & 7u)) & 1u : 0);
    return v;
}

static void add(struct tune *t, uint32_t hz, uint32_t ms)
{
    if (ms && t->n < t->max)
        t->seg[t->n++] = (struct tone_seg){ .f1 = (uint16_t)hz, .ms = ms, .volume = (uint8_t)t->volume };
}

static void add_note(struct tune *t)
{
    static const uint16_t per_minute[32] = { 25, 28, 31, 35, 40, 45, 50, 56, 63, 70, 80, 90, 100, 112, 125, 140,
                                             160, 180, 200, 225, 250, 285, 320, 355, 400, 450, 500, 565, 635, 715, 800,
                                             900 };
    uint32_t note = bits(&t->r, 4), ms = FULL_NOTE_MS / per_minute[t->tempo] >> bits(&t->r, 3), rest = 0;

    switch (bits(&t->r, 2)) {
    case 1: ms = ms * 3u / 2u; break;       // dotted
    case 2: ms = ms * 7u / 4u; break;       // double dotted
    case 3: ms = ms * 2u / 3u; break;       // a third of two
    }
    if (t->r.at > t->r.end)
        return;
    if (!note || note > 12u) {
        add(t, 0, ms);
        return;
    }
    // the format leaves the lengths of these rests open
    if (t->style == STYLE_NATURAL)
        rest = ms / 8u;
    else if (t->style == STYLE_STACCATO)
        rest = ms / 2u;
    add(t, tone_note(MIDDLE_C + 12u * t->scale + note - 1u), ms - rest);
    add(t, 0, rest);
}

// n instructions; 0 if one isn't understood
static int add_instructions(struct tune *t, uint32_t n)
{
    for (; n && t->r.at < t->r.end; n--) {
        switch (bits(&t->r, 3)) {
        case INS_NOTE: add_note(t); break;
        case INS_SCALE: t->scale = bits(&t->r, 2); break;
        case INS_STYLE: t->style = bits(&t->r, 2); break;
        case INS_TEMPO: t->tempo = bits(&t->r, 5); break;
        case INS_VOLUME: t->volume = bits(&t->r, 4); break;
        default: return 0;
        }
    }
    return 1;
}

static int add_pattern(struct tune *t)
{
    uint32_t id, loop, n, at, after, before;

    if (bits(&t->r, 3) != INS_PATTERN)
        return 0;
    id = bits(&t->r, 2);
    loop = bits(&t->r, 4);
    n = bits(&t->r, 8);
    at = after = t->r.at;
    if (n) {
        t->seen[id].at = at;
        t->seen[id].n = n;
    } else {
        at = t->seen[id].at;
        n = t->seen[id].n;
        if (!n)
            return 0;
    }
    do {
        before = t->n;
        t->r.at = at;
        if (!add_instructions(t, n))
            return 0;
        if (at == after)
            after = t->r.at;
    } while (t->n > before && t->n < t->max && (loop == FOREVER || loop--));
    t->r.at = after;
    return 1;
}

int is_ringtone(const uint8_t *p, uint32_t n)
{
    if (n < 5u || p[1] != CMD_RINGING_TONE << 1)
        return 0;
    return (p[0] == 2u && p[2] >> 1 == CMD_SOUND) ||
           (p[0] == 3u && p[2] == CMD_UNICODE << 1 && p[3] >> 1 == CMD_SOUND);
}

// the tune's notes into seg; returns how many, 0 if it isn't understood. What doesn't fit in max is left out.
uint32_t ringtone_load(const uint8_t *p, uint32_t n, struct tone_seg *seg, uint32_t max)
{
    struct tune t = { .r = { p, 0, n * 8u }, .seg = seg, .max = max, .scale = DEFAULT_SCALE, .tempo = DEFAULT_TEMPO,
                      .volume = TONE_VOLUME };
    uint32_t type, patterns;

    // the sound command follows the others, 7 bits into its byte
    t.r.at = p[0] * 8u + 7u;
    type = bits(&t.r, 3);
    if (type == SONG_BASIC)
        t.r.at += bits(&t.r, 4) * (p[0] == 3u ? 16u : 8u);
    else if (type != SONG_TEMPORARY)
        return 0;
    for (patterns = bits(&t.r, 8); patterns && t.r.at < t.r.end; patterns--)
        if (!add_pattern(&t))
            return 0;
    return t.n;
}
