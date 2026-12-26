// SPDX-License-Identifier: GPL-3.0-or-later
// The modem's tones: key clicks, DTMF and alert melodies, which play over whatever the DSP plays (audio.c mixes them).
// MmfIsaTone.exe sends 01 and a tune in the ringing tone format (ringtone.c), or a byte program:
//   01 s   tone set: 00 DTMF, 0C key click         04 t   tone on (DTMF: the digit in ASCII; click: FF), 00 off
//   0A n   hold for n units (10 ms)                11 u   unit, in ms            0F, 10, 06  (skipped)   0B  end
//   4x n   note x for n units, then quiet          05 c   loop start (played once)
// The key click is 01 0C 04 FF 0A 0D 04 00 0A 0E 0B: 130 ms of tone, 140 ms quiet. The home screen's key tone is the
// Avkon sequence 01 00 11 0A 76 02 0B (20 ms); AlmAlert's 00 11 06 ... sequences use notes 40 and 73 with 0A n holds.
// A note is a semitone count in its low six bits (1 = C2, 0 = rest), so 76 is F6, 1397 Hz, as measured on a real S60
// phone whose tone player takes the same programs. A single note is audible for its program's length plus about 74 ms
// (the key tone's 20 ms is heard for 94 ms).
#include "mon.h"
#include "dev.h"
#include "dsp.h"

enum { OP_SET = 0x01, OP_TONE = 0x04, OP_LOOP = 0x05, OP_LOOP_END = 0x06, OP_HOLD = 0x0A, OP_END = 0x0B,
       OP_SKIP1 = 0x0F, OP_SKIP2 = 0x10, OP_UNIT = 0x11 };
#define SET_DTMF        0x00u
#define SET_CLICK       0x0Cu
#define NO_KEY          0xFFu
#define DEFAULT_UNIT    10u                 // ms
#define SEGS            1024u
#define CLICK_HZ        1000u
#define TAIL_MS         74u                 // a last note sounds this much longer than its program (measured)
#define HELD_MS         60000u              // a held key's tone: until the key's release frame stops it
#define RAMP            64u                 // samples of fade at each tone edge
#define POLL            164u                // 32 kHz ticks between looks at the ring with no stream (5 ms)

static struct {
    struct tone_seg seg[SEGS];
    uint32_t n, i, amp, ph1, ph2, active, polling;
    uint32_t held;                          // a DTMF key's tone, sounding until its release frame
    uint32_t pos, len;                      // samples into segment i, its length at rate
    uint32_t rate;                          // the rate pos and len count at
} g_t;

int tone_active(void)
{
    return g_t.active != 0;
}

static const int16_t g_sin_q[65] = {
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793, 12539,
    13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683, 28105, 28510, 28898, 29268, 29621,
    29956, 30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971, 32137, 32285, 32412, 32521, 32609, 32678,
    32728, 32757, 32767,
};

static int32_t tone_sin(uint32_t ph)
{
    uint32_t i = ph >> 24, q = i & 63u;

    switch (i >> 6) {
    case 0: return g_sin_q[q];
    case 1: return g_sin_q[64u - q];
    case 2: return -g_sin_q[q];
    default: return -g_sin_q[64u - q];
    }
}

static void tone_freqs(uint32_t set, uint32_t t, uint32_t *f1, uint32_t *f2)
{
    static const char keys[] = "123A456B789C*0#D";
    static const uint16_t row[] = { 697, 770, 852, 941 }, col[] = { 1209, 1336, 1477, 1633 };
    uint32_t k;

    *f1 = *f2 = 0;
    if (!t)
        return;
    if (set == SET_DTMF) {
        for (k = 0; k < 16u; k++)
            if ((uint32_t)(uint8_t)keys[k] == t) {
                *f1 = row[k >> 2];
                *f2 = col[k & 3u];
            }
        return;
    }
    *f1 = CLICK_HZ;
}

// s: a semitone count, 1 = C2 (65.4 Hz) to 72 = B7; 0 is a rest (the melodies put 40 between their notes)
uint32_t tone_note(uint32_t s)
{
    static const uint16_t c7[12] = { 2093, 2217, 2349, 2489, 2637, 2794, 2960, 3136, 3322, 3520, 3729, 3951 };

    if (!s)
        return 0;
    s--;
    return (uint32_t)c7[s % 12u] >> (5u - s / 12u);
}

static void tone_seek(uint32_t rate)
{
    while (g_t.i < g_t.n) {
        g_t.len = (uint32_t)((uint64_t)g_t.seg[g_t.i].ms * rate / 1000u);
        if (g_t.pos < g_t.len)
            return;
        g_t.i++;
        g_t.pos = 0;
    }
    g_t.active = 0;
}

// the next tone sample at `rate`, 0 once the program is done
int32_t tone_next(uint32_t rate)
{
    const struct tone_seg *sg;
    int32_t v = 0, g;
    uint32_t edge;

    if (!g_t.active)
        return 0;
    if (rate != g_t.rate) {
        // the ring changed rate: keep the same time into the segment
        g_t.pos = (uint32_t)((uint64_t)g_t.pos * rate / (g_t.rate ? g_t.rate : rate));
        g_t.rate = rate;
    }
    tone_seek(rate);
    if (!g_t.active)
        return 0;
    sg = &g_t.seg[g_t.i];
    if (sg->f1) {
        v = tone_sin(g_t.ph1);
        g_t.ph1 += (uint32_t)(((uint64_t)sg->f1 << 32) / rate);
        if (sg->f2) {
            v = (v + tone_sin(g_t.ph2)) / 2;
            g_t.ph2 += (uint32_t)(((uint64_t)sg->f2 << 32) / rate);
        }
        edge = g_t.pos < g_t.len - g_t.pos ? g_t.pos : g_t.len - g_t.pos;
        g = edge < RAMP ? (int32_t)edge : (int32_t)RAMP;
        v = (int32_t)(((int64_t)v * (int32_t)(g_t.amp * sg->volume / TONE_VOLUME) * g) / (32768 * (int32_t)RAMP));
    }
    g_t.pos++;
    return v;
}

// with no stream running the tone plays on its own
void tone_poll(void)
{
    g_t.polling = 0;
    if (!g_t.active)
        return;
    if (!aud_streaming())
        aud_tone_fill();
    if (g_t.active)
        g_t.polling = dsp_at(POLL, EV_TONE, 0);
}

// ---- programs

// the operation at *i and its argument, 0 at the end; those without an argument are skipped
static int next_op(const uint8_t *p, uint32_t n, uint32_t *i, uint32_t *op, uint32_t *v)
{
    while (*i < n && (p[*i] == OP_SKIP1 || p[*i] == OP_SKIP2 || p[*i] == OP_LOOP_END))
        ++*i;
    if (*i + 1u >= n || p[*i] == OP_END)
        return 0;
    *op = p[*i];
    *v = p[*i + 1u];
    *i += 2u;
    return 1;
}

static int is_note(uint32_t op)
{
    return (op & 0xC0u) == 0x40u;
}

// The keypad's own tone, '01 0C ... 04 FF': the phone sends it twice per key, with the key in the frame (modem.c) while
// it goes down and NO_KEY when it comes up. A DTMF key sounds its pair from the first frame to the second (and the
// tail), as long as it is held; the program's own timing is then only the length the phone waits for before it takes
// the tone as ended.
static int is_key_tone(const uint8_t *p, uint32_t n)
{
    uint32_t i = 0, set = SET_DTMF, op, v;

    while (next_op(p, n, &i, &op, &v)) {
        if (op == OP_SET)
            set = v;
        else if (op == OP_TONE)
            return set == SET_CLICK && v == 0xFFu;
    }
    return 0;
}

static uint32_t length_ms(const uint8_t *p, uint32_t n)
{
    uint32_t i = 0, unit = DEFAULT_UNIT, total = 0, op, v;

    while (next_op(p, n, &i, &op, &v)) {
        if (op == OP_UNIT)
            unit = v ? v : DEFAULT_UNIT;
        else if (op == OP_HOLD || is_note(op))
            total += v * unit;
    }
    return total;
}

static void add_segment(uint32_t f1, uint32_t f2, uint32_t ms)
{
    struct tone_seg *s = &g_t.seg[g_t.n++];

    s->f1 = (uint16_t)f1;
    s->f2 = (uint16_t)f2;
    s->ms = ms;
    s->volume = TONE_VOLUME;
}

// the program's segments; 0 if it isn't understood
static int load(const uint8_t *p, uint32_t n)
{
    uint32_t i = 0, set = SET_DTMF, f1 = 0, f2 = 0, unit = DEFAULT_UNIT, op, v;

    if (is_ringtone(p + 1, n - 1u)) {
        g_t.n = ringtone_load(p + 1, n - 1u, g_t.seg, SEGS);
        if (!g_t.n)
            mlog("dsp: ringing tone not understood");
        return g_t.n != 0;
    }
    while (g_t.n < SEGS && next_op(p, n, &i, &op, &v)) {
        if (op == OP_SET) {
            set = v;
        } else if (op == OP_TONE) {
            tone_freqs(set, v, &f1, &f2);
        } else if (op == OP_HOLD) {
            add_segment(f1, f2, v * unit);
        } else if (is_note(op)) {
            add_segment(tone_note(op & 0x3Fu), 0, v * unit);
            f1 = f2 = 0;
        } else if (op == OP_UNIT) {
            unit = v ? v : DEFAULT_UNIT;
        } else if (op != OP_LOOP) {
            mlog("dsp: tone op %02x not known: program dropped", op);
            g_t.n = 0;
            return 0;
        }
    }
    return 1;
}

// start a tone program (replacing one that plays); returns its length in ms. key: the key in the request
uint32_t tone_play(const uint8_t *p, uint32_t n, uint32_t level, uint32_t key)
{
    uint32_t total = 0, i, k1, k2;
    int key_tone = is_key_tone(p, n);

    if (key_tone && key == NO_KEY) {
        if (g_t.held)
            tone_stop();
        g_t.held = 0;
        return length_ms(p, n);
    }
    g_t.held = 0;
    g_t.n = g_t.i = g_t.pos = 0;
    g_t.active = 0;
    if (!n || !load(p, n))
        return 0;
    for (i = 0; i < g_t.n; i++)
        total += g_t.seg[i].ms;
    tone_freqs(SET_DTMF, key, &k1, &k2);
    if (key_tone && k1) {
        g_t.n = 0;
        add_segment(k1, k2, HELD_MS);
        g_t.held = 1;
    }
    if (g_t.n && (g_t.seg[g_t.n - 1u].f1 || g_t.seg[g_t.n - 1u].f2))
        g_t.seg[g_t.n - 1u].ms += TAIL_MS;
    if (!g_t.n)
        return total;
    g_t.amp = level ? level * 48u : 6144u;
    g_t.rate = 0;
    g_t.active = 1;
    aud_tone_start();
    if (!g_t.polling)
        g_t.polling = dsp_at(1, EV_TONE, 0);
    return total;
}

void tone_stop(void)
{
    uint32_t ms;

    // A tone that is sounding goes on for the tail after its stop, as on the phone: a DTMF key tapped for 60 ms is
    // heard for 130, a key held for a second is heard for a second and the tail. Only a tone that would play
    // longer is cut to that; one that has not started to sound stops at once.
    if (g_t.active && g_t.rate && g_t.i < g_t.n && (g_t.seg[g_t.i].f1 || g_t.seg[g_t.i].f2)) {
        ms = (uint32_t)((uint64_t)g_t.pos * 1000u / g_t.rate) + TAIL_MS;
        if (ms < g_t.seg[g_t.i].ms)
            g_t.seg[g_t.i].ms = ms;
        g_t.n = g_t.i + 1u;
        return;
    }
    g_t.active = 0;
}

void tone_reset(void)
{
    g_t.active = g_t.held = g_t.polling = 0;
}
