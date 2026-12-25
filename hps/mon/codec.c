// SPDX-License-Identifier: GPL-3.0-or-later
// Compressed audio, decoded by dec/n70aud.c on the Linux side. The phone sends a decoder node the file itself on a
// stream channel: MP3 and AAC as the bytes of the file (16-bit big-endian words), AMR one frame per buffer (its bytes
// in order from header word 1, ToC first). They go to n70aud as packets in the input ring; its samples come back
// through the output ring and go to the core like a PCM stream. The phone gets its next buffer while little is waiting
// to be decoded and played, and the "played out" message once all has played.
#include "mon.h"
#include "dev.h"
#include "dsp.h"

#define POLL            164u                // 32 kHz ticks between looks at n70aud's output (5 ms)
#define IN_LOW          16384u              // input bytes waiting below which the phone may send more
#define AHEAD           32768u              // sample bytes (output ring + audio ring) before the phone waits
#define QUEUE           24576u              // sample bytes kept in the core's ring
#define CHUNK           8192u               // sample bytes handed over at a time
#define HEADER_WORDS    2u
#define HEADER_ODD      1u                  // header word 1: the last word holds one byte
#define HEADER_LAST     0x1000u             // and: the stream ends with this buffer
#define COOK_END        0x0100u             // Cook's header word 0, with no data: the end
// the "played out" message, which each decoder's gateway reports as Stopped
#define ENDED           4u
#define ENDED_AMR       5u
#define CIN             ((volatile struct n70cin *)MON_VA_OF(PL_CIN_BASE))
#define COUT            ((volatile struct n70cout *)MON_VA_OF(PL_COUT_BASE))

static struct {
    uint32_t node, codec, active, gen, wr, end_in, want, polling, rd, rate, chans, logged, maxw;
    uint32_t movie_audio;
} g_c;
static uint8_t g_pkt[8192];

// the decoder nodes the phone creates for compressed audio (their kind is the create call's argument)
uint32_t codec_of(uint32_t kind)
{
    switch (kind) {
    case 0x1640C8u: return N70COD_MP3;
    case 0x1635CCu: return N70COD_AAC;
    case 0x162138u:
    case 0x16B430u: return N70COD_AMRNB;
    case 0x166820u: return N70COD_AMRWB;
    }
    return N70COD_NONE;
}

static int is_amr(void)
{
    return g_c.codec == N70COD_AMRNB || g_c.codec == N70COD_AMRWB;
}

static void next_generation(void)
{
    if (!++g_c.gen)
        g_c.gen = 1;
}

static void codec_start(const struct node *n)
{
    static const char *const name[] = { "", "MP3", "AAC", "AMR", "AMR-WB", "Cook" };
    volatile struct n70cin *h = CIN;

    if (!g_c.gen)
        g_c.gen = h->gen;       // generations go on from the last boot's (n70aud may have seen it)
    next_generation();
    g_c.node = n->handle;
    g_c.codec = n->codec;
    g_c.movie_audio = n->movie_audio;
    g_c.rate = n->rate;
    g_c.chans = n->chans;
    g_c.end_in = g_c.want = g_c.maxw = 0;
    g_c.active = 1;
    h->magic = N70CIN_MAGIC;
    h->codec = g_c.codec;
    h->rate = n->rate;
    h->chans = n->chans;
    h->codec_config = n->codec == N70COD_COOK ? n->samples | n->regions << 11 | (n->bits / 8u) << 17 : 0u;
    h->start = h->wr = g_c.wr;
    // the output starts where the monitor says (n70aud takes cout.rd when it sees the new generation)
    g_c.rd = (g_c.rd + 7u) & ~7u;
    COUT->rd = g_c.rd;
    range_clean((uint32_t)&COUT->rd, 4u);
    h->gen = g_c.gen;
    range_clean((uint32_t)h, 32u);
    g_c.logged = 0;
    logt("dsp: %s stream %u: node %x, %u Hz x %u", name[g_c.codec], g_c.gen, n->handle, n->rate, n->chans);
    if (!g_c.polling)
        g_c.polling = dsp_at(POLL, EV_CODEC, 0);
}

// n70aud drops the stream, the core stops at once
static void codec_stop(void)
{
    if (!g_c.active)
        return;
    g_c.active = 0;
    next_generation();
    CIN->codec = N70COD_NONE;       // an empty stream
    CIN->start = g_c.wr;
    CIN->gen = g_c.gen;
    range_clean((uint32_t)CIN, 32u);
    aud_stop();
    if (g_c.want) {
        g_c.want = 0;
        dsp_streams_ready();
    }
    logt("dsp: compressed stream stopped");
}

// the phone deleted the node (stop, skip, a new track)
void codec_drop(uint32_t node)
{
    if (g_c.node == node)
        codec_stop();
}

void codec_reset(void)
{
    codec_stop();
    g_c.polling = 0;
}

int codec_wants_more(void)
{
    return g_c.want != 0;
}

// n70aud's input position, once it has taken this stream (before that: the stream's start)
static uint32_t input_taken(void)
{
    range_clean_drop((uint32_t)COUT, 32u);
    if (COUT->gen != g_c.gen || COUT->magic != N70COUT_MAGIC)
        return CIN->start;
    range_clean_drop((uint32_t)&CIN->rd, 32u);
    return CIN->rd;
}

// ---- packets

static uint32_t amr_packet(const uint8_t *s, uint32_t n, uint32_t words, uint32_t hdr1)
{
    uint32_t i;

    g_pkt[0] = (uint8_t)hdr1;
    g_pkt[1] = (uint8_t)(hdr1 >> 8);
    for (i = 0; i < n && i + 2u < sizeof g_pkt; i++)
        g_pkt[2u + i] = s[i];
    return words >= HEADER_WORDS ? n + 2u : 0u;
}

// A movie's gateway gives the DSP one raw AAC-LC access unit per buffer. It gets a transport header (ADTS) here, for
// the same decoder that handles AAC files.
static uint32_t movie_aac_packet(const uint8_t *s, uint32_t n)
{
    enum { ADTS_SIZE = 7, ADTS_MAX = 8191 };
    uint32_t index = 0, size = n + ADTS_SIZE, i;

    while (index < MPEG_RATES && g_mpeg_rates[index] != g_c.rate)
        index++;
    if (!n || size > ADTS_MAX || index == MPEG_RATES)
        return 0;
    g_pkt[0] = 0xFF;
    g_pkt[1] = 0xF1;
    g_pkt[2] = (uint8_t)(0x40u | index << 2 | g_c.chans >> 2);
    g_pkt[3] = (uint8_t)((g_c.chans & 3u) << 6 | size >> 11);
    g_pkt[4] = (uint8_t)(size >> 3);
    g_pkt[5] = (uint8_t)((size & 7u) << 5 | 0x1Fu);
    g_pkt[6] = 0xFC;
    for (i = 0; i < n; i++)
        g_pkt[ADTS_SIZE + i] = s[i ^ 1u];
    return size;
}

static uint32_t file_packet(const uint8_t *s, uint32_t n, uint32_t hdr1)
{
    uint32_t i;

    for (i = 0; i < n && i < sizeof g_pkt; i++)
        g_pkt[i] = s[i ^ 1u];
    return n && (hdr1 & HEADER_ODD) ? n - 1u : n;
}

static int is_last(uint32_t words, uint32_t n, uint32_t hdr0, uint32_t hdr1)
{
    if (is_amr())
        return hdr0 != 0;
    if (g_c.movie_audio && g_c.codec == N70COD_AAC)
        return !n || (hdr1 & HEADER_LAST);
    if (g_c.codec == N70COD_COOK)
        return words == HEADER_WORDS && hdr0 == COOK_END;
    // an AAC file's last buffer carries no flag: it is the short one (or an empty one)
    if (g_c.codec == N70COD_AAC && (!n || words < g_c.maxw))
        return 1;
    return (hdr1 & HEADER_LAST) != 0;
}

static uint32_t pkt_byte(uint32_t i, uint32_t len)
{
    return i < len ? g_pkt[i] : 0u;
}

static void send_packet(uint32_t len, int last)
{
    volatile uint32_t *d = (volatile uint32_t *)MON_VA_OF(PL_CIN_DATA);
    uint32_t pos = g_c.wr, i;

    if (g_c.wr - input_taken() + 4u + len + 4u > PL_CIN_DSIZE) {
        mlog("dsp: decoder input ring full, %u bytes dropped (n70aud not running?)", len);
        return;
    }
    d[(pos & (PL_CIN_DSIZE - 1u)) >> 2] = len | (last ? N70CPKT_END : 0u);
    for (i = 0; i < len; i += 4u)
        d[((pos + 4u + i) & (PL_CIN_DSIZE - 1u)) >> 2] = pkt_byte(i, len) | pkt_byte(i + 1u, len) << 8 |
                                                         pkt_byte(i + 2u, len) << 16 | pkt_byte(i + 3u, len) << 24;
    for (i = 0; i < 4u + len + 31u; i += 32u)
        line_clean((uint32_t)d + ((pos + i) & (PL_CIN_DSIZE - 1u)));
    dsb();
    g_c.wr = pos + 4u + ((len + 3u) & ~3u);
    CIN->wr = g_c.wr;
    range_clean((uint32_t)CIN, 32u);
}

// one stream buffer for decoder node n
void codec_input(const struct node *n, uint32_t words)
{
    uint32_t hdr0 = words ? dsp_input(0) : 0u, hdr1 = words >= HEADER_WORDS ? dsp_input(1) : 0u, len;
    uint32_t bytes = words > HEADER_WORDS ? (words - HEADER_WORDS) * 2u : 0u;
    const uint8_t *s = dsp_input_bytes(HEADER_WORDS, bytes ? bytes : 1u);
    int last;

    if (!g_c.active || g_c.node != n->handle)
        codec_start(n);
    if (!s)
        bytes = 0;
    if (is_amr())
        len = amr_packet(s, bytes, words, hdr1);
    else if (g_c.movie_audio && g_c.codec == N70COD_AAC)
        len = movie_aac_packet(s, bytes);
    else
        len = file_packet(s, bytes, hdr1);
    last = is_last(words, bytes, hdr0, hdr1);
    if (words > g_c.maxw)
        g_c.maxw = words;
    if (len > sizeof g_pkt)
        len = sizeof g_pkt;
    if ((g_c.logged < 4u && (hdr0 || !is_amr())) ||
        (g_c.movie_audio && (!bytes || (!is_amr() && (hdr1 & HEADER_LAST))))) {
        g_c.logged++;
        logt("dsp: codec buffer header %04x %04x, %u words, prefix %02x %02x %02x %02x %02x %02x",
             hdr0, hdr1, words, g_pkt[0], g_pkt[1], g_pkt[2], g_pkt[3], g_pkt[4], g_pkt[5]);
    }
    send_packet(len, last);
    if (last) {
        g_c.end_in = 1;
        logt("dsp: compressed stream %u: all of it is in (%u bytes of packets)", g_c.gen, g_c.wr - CIN->start);
    }
    g_c.want = !last;
}

// ---- samples

// moves samples from n70aud's ring to the core's; returns how many bytes are left there
static uint32_t take_samples(uint32_t rate, uint32_t chans, uint32_t queued, int done)
{
    const uint8_t *ring = (const uint8_t *)MON_VA_OF(PL_COUT_DATA);
    uint32_t avail = COUT->wr - g_c.rd, off = g_c.rd & (PL_COUT_DSIZE - 1u);
    uint32_t room = queued < QUEUE ? QUEUE - queued : 0u, n;

    n = (avail < room ? avail : room) & ~(2u * chans - 1u);
    if (n > CHUNK)
        n = CHUNK;
    if (off + n > PL_COUT_DSIZE)
        n = PL_COUT_DSIZE - off;
    if (!n)
        return avail;
    if (g_core.on) {
        range_clean_drop((uint32_t)ring + off, n);
        aud_decoded(rate, chans, done && n == avail, ring + off, n);
    }
    g_c.rd += n;
    COUT->rd = g_c.rd;
    range_clean((uint32_t)&COUT->rd, 4u);
    return avail - n;
}

// while a stream runs: samples to the core, the next buffer from the phone, the end
void codec_poll(void)
{
    uint32_t rate, chans, avail = 0, q;
    int ours, done;

    g_c.polling = 0;
    if (!g_c.active)
        return;
    range_clean_drop((uint32_t)COUT, 32u);
    ours = COUT->gen == g_c.gen && COUT->magic == N70COUT_MAGIC;
    done = ours && COUT->done;
    rate = COUT->rate ? COUT->rate : g_c.rate;
    chans = COUT->chans ? COUT->chans : g_c.chans;
    if (ours)
        avail = take_samples(rate, chans, aud_running() ? aud_queued() : 0u, done);
    // The decoder can signal completion after its last samples were taken.
    if (g_c.end_in && done && !avail && aud_running())
        aud_finish();
    q = aud_running() ? aud_queued() : 0u;
    if (g_c.want && g_c.wr - input_taken() < IN_LOW && avail + q < AHEAD) {
        g_c.want = 0;
        dsp_streams_ready();
        dsp_exchange_soon();
    }
    if (g_c.end_in && done && avail < 2u * chans && q < 8u) {
        logt("dsp: compressed stream %u played out (%u PCM bytes, %u decoder errors)", g_c.gen, COUT->wr,
             COUT->errors);
        g_c.active = 0;
        if (dsp_node_alive(g_c.node)) {
            dsp_reply(is_amr() ? ENDED_AMR : ENDED, 0, 0, g_c.node);
            dsp_exchange_soon();
        }
        return;
    }
    g_c.polling = dsp_at(POLL, EV_CODEC, 0);
}
