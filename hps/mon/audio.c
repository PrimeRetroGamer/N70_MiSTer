// SPDX-License-Identifier: GPL-3.0-or-later
// Sound out: 16-bit samples go into the N70 core's ring at PL_AUD_BASE; the core resamples them to 48 kHz and plays
// them (rtl/n70_audio.sv). The modem's tones are mixed in here.
// The phone gets its next buffer when the queued audio is down to g_keep_us of sound, and "played out" when the core
// has played the last sample, so the phone's pace is the speaker's.
// Every sound waits behind the queue: games that mix their effects into one endless stream (8 kHz, 48 ms buffers) hear
// each effect that late, so the queue is kept short. Under the CPU speed limit the phone needs longer to render the
// next buffer (firmware MIDI: ~20 ms at N70 speed, under 1 ms at full speed), so the queue grows with the slowdown,
// plus half again as margin: 99 ms at N70 speed (8 ms x 8.25 x 1.5).
#include "mon.h"
#include "dev.h"
#include "dsp.h"

#define AUD_MASK    (PL_AUD_SIZE - 1u)
#define KEEP_US     8000u           // default: sound left queued when the phone is asked for the next buffer
#define PRIME       256u            // 64-bit words queued before play (re)starts; PCM streams: one buffer
#define VOLUME_FULL 10
#define STREAM_IDLE 983u            // no stream buffer for this long (30 ms): a tone plays on its own
#define TONE_RATE   16000u          // the ring's rate when only a tone plays
#define CTL_ENABLE  1u              // N70C_AUD_CTL; the prime above bit 16
#define CTL_STEREO  2u

// the ring: what it plays, the write position, all stream bytes so far, and whether its end still needs aud_finish
static struct { uint32_t rate, chans, wr, on, total, pending; } g_a;
static int32_t g_media_volume = VOLUME_FULL;
static uint32_t g_keep_us = KEEP_US;
static uint32_t g_last_stream;          // g_dsp_now at the last stream write
// n70ctl cmd audkeep: buffers, sum and minimum of the sound queued (us) when each arrived, underruns before
static struct { uint32_t n, sum_us, min_us, under0; } g_aq = { 0, 0, 0xFFFFFFFFu, 0 };
// the stream whose position the phone asks for: the ring's total at its start
static struct { uint32_t id, total0, chans, logged; } g_position = { .chans = 1 };

static uint8_t *const g_ring = (uint8_t *)MON_VA_OF(PL_AUD_BASE);

int aud_running(void)
{
    return g_core.on && g_a.on;
}

int aud_streaming(void)
{
    return g_dsp_now - g_last_stream < STREAM_IDLE;
}

uint32_t aud_queued(void)
{
    return (g_a.wr - (FPGA_REG(N70C_AUD_RD) & ~7u)) & AUD_MASK;
}

// 32 kHz ticks until the queue is down to keep bytes
uint32_t aud_wait(uint32_t keep, uint32_t rate, uint32_t chans)
{
    uint32_t q = aud_queued();

    return q > keep ? (uint32_t)((uint64_t)(q - keep) * 32768u / (2u * chans * rate)) + 1u : 1u;
}

// n bytes at ring offset off to DDR, where the core reads them
static void ring_clean(uint32_t off, uint32_t n)
{
    uint32_t a;

    for (a = off & ~31u; a < off + n; a += 32u)
        line_clean((uint32_t)g_ring + (a & AUD_MASK));
    dsb();
}

static void ring_publish(uint32_t prime)
{
    FPGA_REG(N70C_AUD_WR) = g_a.wr;
    FPGA_REG(N70C_AUD_CTL) = CTL_ENABLE | (g_a.chans > 1u ? CTL_STEREO : 0u) | prime << 16;
}

static void ring_start(uint32_t rate, uint32_t chans, uint32_t prime)
{
    if (g_a.on && rate == g_a.rate && chans == g_a.chans)
        return;
    // enabling sets the core's read position to the write position: start on a 64-bit word
    FPGA_REG(N70C_AUD_CTL) = 0;
    g_a.wr = (g_a.wr + 7u) & ~7u & AUD_MASK;
    g_a.rate = rate;
    g_a.chans = chans;
    g_a.on = 1;
    g_a.pending = 0;
    FPGA_REG(N70C_AUD_STEP) = rate >= 48000u ? 0xFFFFFFFFu : (uint32_t)(((uint64_t)rate << 32) / 48000u);
    ring_publish(prime);
}

// The core fetches whole 64-bit words and interpolates into the following one. After data that ends at `end` this
// many zero bytes complete the last word and make a silent one to end on. They don't count as samples.
static uint32_t pad_after(uint32_t end)
{
    return ((0u - end) & 7u) + 8u;
}

void aud_finish(void)
{
    uint32_t i, pad = pad_after(g_a.wr);

    if (!g_a.on || !g_a.pending)
        return;
    for (i = 0; i < pad; i++)
        g_ring[(g_a.wr + i) & AUD_MASK] = 0;
    ring_clean(g_a.wr, pad);
    g_a.wr = (g_a.wr + pad) & AUD_MASK;
    g_a.pending = 0;
    ring_publish(1);
}

void aud_stop(void)
{
    if (g_core.on)
        FPGA_REG(N70C_AUD_CTL) = 0;
    g_a.on = 0;
}

static int ring_fits(uint32_t n)
{
    // room for aud_finish's bytes and one spare word too
    if (n + pad_after(g_a.wr + n) + 8u <= PL_AUD_SIZE - aud_queued())
        return 1;
    mlog("dsp: audio ring full, %u bytes dropped", n);
    return 0;
}

static void ring_copy(const uint8_t *s, uint32_t n, int32_t volume)
{
    uint32_t i, off = g_a.wr;
    int32_t x;

    if (volume == VOLUME_FULL) {
        for (i = 0; i < n; i++)
            g_ring[(off + i) & AUD_MASK] = s[i];
        return;
    }
    for (i = 0; i < n; i += 2u) {
        x = (int16_t)((uint32_t)s[i] | (uint32_t)s[i + 1u] << 8) * volume / VOLUME_FULL;
        g_ring[(off + i) & AUD_MASK] = (uint8_t)x;
        g_ring[(off + i + 1u) & AUD_MASK] = (uint8_t)((uint32_t)x >> 8);
    }
}

// add the tone to n bytes of samples at ring offset off
static void mix_tone(uint32_t off, uint32_t n)
{
    uint32_t i, c, at;
    int32_t t, x;

    if (!tone_active() || !g_a.rate)
        return;
    for (i = 0; i + 2u * g_a.chans <= n && tone_active(); i += 2u * g_a.chans) {
        t = tone_next(g_a.rate);
        for (c = 0; c < g_a.chans; c++) {
            at = (off + i + 2u * c) & AUD_MASK;
            x = (int16_t)((uint32_t)g_ring[at] | (uint32_t)g_ring[(at + 1u) & AUD_MASK] << 8) + t;
            x = x > 32767 ? 32767 : x < -32768 ? -32768 : x;
            g_ring[at] = (uint8_t)x;
            g_ring[(at + 1u) & AUD_MASK] = (uint8_t)((uint32_t)x >> 8);
        }
    }
    ring_clean(off, n);
}

// n bytes of samples at s; last: the sound ends with them
static void write_samples(uint32_t rate, uint32_t chans, uint32_t last, const uint8_t *s, uint32_t n,
                          uint32_t prime, int32_t volume)
{
    uint32_t off;

    ring_start(rate, chans, prime);
    if (!s || !n) {
        if (last)
            aud_finish();
        return;
    }
    g_last_stream = g_dsp_now;
    if (!ring_fits(n))
        return;
    off = g_a.wr;
    ring_copy(s, n, volume);
    ring_clean(off, n);
    g_a.wr = (off + n) & AUD_MASK;
    g_a.pending = 1;
    mix_tone(off, n);
    g_a.total += n;
    if (last)
        aud_finish();
    else
        ring_publish(prime);
}

// a buffer of the phone's own sound; returns the ticks until it should send the next
uint32_t aud_stream(uint32_t rate, uint32_t chans, uint32_t last, const uint8_t *s, uint32_t n)
{
    uint32_t bps = 2u * chans * rate, prime = n / 8u, us, keep;

    if (prime > PRIME)
        prime = PRIME;
    if (!prime)
        prime = 1;
    if (g_a.on && g_a.rate == rate && g_a.chans == chans) {
        us = (uint32_t)((uint64_t)aud_queued() * 1000000u / bps);
        g_aq.n++;
        g_aq.sum_us += us;
        if (us < g_aq.min_us)
            g_aq.min_us = us;
    }
    write_samples(rate, chans, last, s, n, prime, VOLUME_FULL);
    keep = g_thr_k16 > 16u ? g_keep_us * g_thr_k16 * 3u / 32u : g_keep_us;
    return aud_wait((uint32_t)((uint64_t)keep * bps / 1000000u), rate, chans);
}

// samples from the Linux decoder
void aud_decoded(uint32_t rate, uint32_t chans, uint32_t last, const uint8_t *s, uint32_t n)
{
    write_samples(rate, chans, last, s, n, PRIME, g_media_volume);
}

// a tone that starts now goes into the sound already queued, 2 ms past where the core reads
void aud_tone_start(void)
{
    uint32_t skip, q;

    if (!g_a.on || !aud_streaming())
        return;
    skip = (g_a.rate * 2u * g_a.chans / 500u + 7u) & ~7u;
    q = aud_queued();
    if (q > skip)
        mix_tone((FPGA_REG(N70C_AUD_RD) + skip) & ~7u & AUD_MASK, q - skip);
}

// with no stream running: keep about 20 ms of tone queued
void aud_tone_fill(void)
{
    uint32_t want, n, off, i;

    // a stopped ring has no queue to count
    if (!g_a.on)
        ring_start(TONE_RATE, 1, 1);
    want = g_a.rate * 2u * g_a.chans / 50u;
    while (tone_active() && aud_queued() < want) {
        n = want - aud_queued();
        n = (n > 256u ? 256u : n) & ~(2u * g_a.chans - 1u);
        if (!n || !ring_fits(n))
            break;
        off = g_a.wr;
        for (i = 0; i < n; i++)
            g_ring[(off + i) & AUD_MASK] = 0;
        mix_tone(off, n);
        g_a.wr = (off + n) & AUD_MASK;
        g_a.pending = 1;
        ring_publish(1);
        if (!tone_active())
            aud_finish();
    }
}

void aud_media_volume(uint32_t level)
{
    if (level <= VOLUME_FULL) {
        g_media_volume = (int32_t)level;
        logt("dsp: native media volume %u/%u", level, (uint32_t)VOLUME_FULL);
    }
}

// n70ctl cmd audkeep: 1 to 1000000 sets the sound kept queued (us) before the next buffer is asked for; 0 logs and
// clears the queue statistics
uint32_t aud_keep(uint32_t us)
{
    uint32_t under = g_core.on ? FPGA_REG(N70C_AUD_UNDER) : 0u;

    if (us && us <= 1000000u) {
        g_keep_us = us;
        mlog("dsp: audio queue kept at %u us", us);
    } else {
        mlog("dsp: audio queue keep %u us: %u buffers, queued at arrival avg %u us min %u us, %u underruns",
             g_keep_us, g_aq.n, g_aq.n ? g_aq.sum_us / g_aq.n : 0u, g_aq.n ? g_aq.min_us : 0u,
             under - g_aq.under0);
    }
    g_aq.n = g_aq.sum_us = 0;
    g_aq.min_us = 0xFFFFFFFFu;
    g_aq.under0 = under;
    return g_keep_us;
}

void aud_position_start(uint32_t id, uint32_t chans)
{
    g_position.id = id;
    g_position.total0 = g_a.total;
    g_position.chans = chans;
    g_position.logged = 0;
}

// samples of stream id played so far, per channel
uint32_t aud_position(uint32_t id)
{
    uint32_t played = g_a.total - g_position.total0, q = aud_running() ? aud_queued() : 0u;

    played = played > q ? (played - q) / (2u * g_position.chans) : 0u;
    if (g_position.logged++ < 4u)
        logt("dsp: EAP ticks for stream %u (current %u): %u samples", id, g_position.id, played);
    return id == g_position.id ? played : 0u;
}

void aud_reset(void)
{
    g_media_volume = VOLUME_FULL;
    g_a.rate = 0;
    g_a.on = 0;
}
