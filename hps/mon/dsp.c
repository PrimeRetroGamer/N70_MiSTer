// SPDX-License-Identifier: GPL-3.0-or-later
// The stand-in for the phone's C5510 DSP, as EHWAOMAP.pdd talks to it: a DSP/BIOS bridge in shared memory. The phone
// creates nodes (programs) on it, sends them messages and stream buffers, and waits for their replies. The nodes'
// work is done in audio.c, codec.c and video.c.
#include "mon.h"
#include "dev.h"
#include "dsp.h"
#include "../common/n70_video.h"

// The shared memory. Transfers: a channel, a size in 16-bit words, the data; one at a time in each direction.
#define SHM                 0x10C00000u
#define BRIDGE_CONTROL      (SHM + 0x10u)
#define DSP_TO_MPU_DATA     (SHM + 0x2A8u)
#define MPU_TO_DSP_DATA     (SHM + 0x1004Cu)
#define MPU_TO_DSP_MESSAGES (SHM + 0x1FEF8u)
#define DSP_TO_MPU_MESSAGES (SHM + 0x1FDF0u)
#define SM_BUFFERS          0x10B00000u
enum { TX_CHANNEL_MASK = 0x00, BOOT_WORD = 0x02, RX_READY = 0x04, RX_CHANNEL = 0x06, RX_WORDS = 0x08, TX_READY = 0x0A,
       TX_CHANNEL = 0x0C, TX_WORDS = 0x0E };                // from BRIDGE_CONTROL
enum { MESSAGE_FLAG = 0x00, MESSAGE_COUNT = 0x04, MESSAGE_PACKETS = 0x08, MESSAGE_SIZE = 16 };
#define BOOT_REQUEST        0xFFFFu
enum { MBOX_ARM2DSP_FLAG = 0x18, MBOX_ARM2DSP = 0x04, MBOX_ARM2DSP_CMD = 0x08, MBOX_DSP2ARM = 0x0C,
       MBOX_DSP2ARM_FLAG = 0x1C };                          // from DSP_MAILBOX
#define COPY_NOTIFICATION   0x0800u
#define SYSST_IDLE_DSP      0x40u

// The resource manager's calls: function, argument, entry point.
#define RMS_CREATE          0x2F0C44u
#define RMS_EXECUTE         0x2F3884u
#define RMS_DELETE          0x2F1BC4u
#define RMS_TX_CHANNEL      0u
#define RMS_RX_CHANNEL      1u
#define STREAM_CHANNELS     (0xFFFFu & ~(1u << RMS_TX_CHANNEL) & ~(1u << RMS_RX_CHANNEL))
// node messages for every kind of node
#define RMS_BUFDESC         0x20000000u
#define RMS_EXITACK         0x40000000u
#define RMS_EXIT            0x80000000u

// Nodes in the DSP's base image, and the ones the phone loads: those lie anywhere in a range, and are told by the
// distance between their create and execute functions.
#define STI_CREATE          0x2F3434u
#define STI_ENTRY           0x2F2810u
#define EAP_CONTROL_CREATE  0x2F43E8u
#define EAP_CONTROL_ENTRY   0x2F19B8u
#define VIDEO_SYNC_CREATE   0x2E4F90u
#define LOADED_LO           0x160000u
#define LOADED_HI           0x210000u
#define PCM_OFFSET          0x834u
#define MPEG4_OFFSET        0x11E0u
#define REALVIDEO_OFFSET    0x3104u
#define COOK_OFFSET         0x6B8u
#define AAC_OFFSET          0x1954u
#define AMR_OFFSET          0x120u          // execute lies after create
enum { PCM_START = 2, PCM_NOTIFY_END = 7, PCM_ENDED = 8 };
// a movie's sound: messages answered with themselves
enum { AMR_START = 3, AMR_SUSPEND = 4, AMR_BIND_CLOCK = 6, AAC_START = 3, AAC_SUSPEND = 5, AAC_BIND_CLOCK = 15,
       COOK_START = 3, COOK_SUSPEND = 5 };
// the sound control node's commands, in a buffer: [command, stream, ...]
enum { EAP_CREATE = 0, EAP_GET_TICKS = 4 };
#define EAP_STATUS_OK       0u

#define STREAM_RATE         22050u          // until the phone says otherwise
#define STREAM_HEADER_WORDS 2u
#define STREAM_LAST         0x1000u
#define BOOT_DELAY          30u             // in 32 kHz ticks
#define MAILBOX_DELAY       4u
#define CODEC_REARM         1000u
#define NODES               32u
#define EVN                 64u             // one per PCM buffer and per ending sound can pile up
#define REPLIES             16u

const uint32_t g_mpeg_rates[MPEG_RATES] = { 96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000,
                                            11025, 8000 };

uint32_t g_dsp_now;
static struct {
    uint32_t running, notification, bridge_ready, created, next_rate, next_chans, stream_ready, playing;
    struct node node[NODES];
    struct { uint32_t t, kind, a; } ev[EVN];
    uint32_t nev;
    uint32_t reply[REPLIES][4], nreply;
    uint32_t end_wait[NODES], nend;         // PCM nodes that want to hear when their sound ends (PCM_NOTIFY_END)
    uint32_t sysst;
} g_d;

// ---- shared memory

static uint32_t rd16(uint32_t pa)
{
    const uint8_t *p = guest_pa_ptr(pa, 2);

    return p ? (uint32_t)p[0] | (uint32_t)p[1] << 8 : 0;
}

static void wr16(uint32_t pa, uint32_t v)
{
    uint8_t *p = guest_pa_ptr(pa, 2);

    if (p) {
        p[0] = (uint8_t)v;
        p[1] = (uint8_t)(v >> 8);
    }
}

// a 32-bit RMS word: high half first
static uint32_t rd32hi(uint32_t pa)
{
    return rd16(pa) << 16 | rd16(pa + 2u);
}

static void wr32hi(uint32_t pa, uint32_t v)
{
    wr16(pa, v >> 16);
    wr16(pa + 2u, v & 0xFFFFu);
}

static uint32_t control(uint32_t off)
{
    return rd16(BRIDGE_CONTROL + off);
}

static void set_control(uint32_t off, uint32_t v)
{
    wr16(BRIDGE_CONTROL + off, v);
}

uint32_t dsp_input(uint32_t word)
{
    return rd16(MPU_TO_DSP_DATA + 2u * word);
}

const uint8_t *dsp_input_bytes(uint32_t word, uint32_t bytes)
{
    return guest_pa_ptr(MPU_TO_DSP_DATA + 2u * word, bytes);
}

int dsp_channel_open(uint32_t mask)
{
    return (control(TX_CHANNEL_MASK) & mask) != 0;
}

// the transfer from the phone is taken, and its channel closed until the DSP asks for more
static void input_done(uint32_t channel_mask)
{
    set_control(TX_READY, 0);
    set_control(TX_CHANNEL_MASK, channel_mask);
    g_d.notification = COPY_NOTIFICATION;
}

// ---- events and replies

int dsp_at(uint32_t delay, uint32_t kind, uint32_t a)
{
    static uint32_t dropped;

    if (g_d.nev >= EVN) {
        // a dropped poll stops its sound for good
        dropped++;
        if (dropped <= 4u || !(dropped & (dropped - 1u)))
            mlog("dsp: event queue full, event %u dropped (#%u)", kind, dropped);
        return 0;
    }
    g_d.ev[g_d.nev].t = g_dsp_now + delay;
    g_d.ev[g_d.nev].kind = kind;
    g_d.ev[g_d.nev].a = a;
    g_d.nev++;
    return 1;
}

void dsp_exchange_soon(void)
{
    uint32_t i;

    if (!g_d.bridge_ready)
        return;
    for (i = 0; i < g_d.nev; i++)
        if (g_d.ev[i].kind == EV_EXCHANGE)
            return;
    dsp_at(MAILBOX_DELAY, EV_EXCHANGE, 0);
}

void dsp_reply(uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t node)
{
    uint32_t *r = g_d.reply[g_d.nreply];

    if (g_d.nreply >= REPLIES)
        return;
    r[0] = cmd;
    r[1] = a1;
    r[2] = a2;
    r[3] = node;
    g_d.nreply++;
}

void dsp_streams_ready(void)
{
    g_d.stream_ready = STREAM_CHANNELS;
}

// ---- nodes

static struct node *find(uint32_t h)
{
    uint32_t i;

    for (i = 0; i < NODES; i++)
        if (g_d.node[i].used && g_d.node[i].handle == h)
            return &g_d.node[i];
    return 0;
}

int dsp_node_alive(uint32_t handle)
{
    return find(handle) != 0;
}

static int is_loaded(const struct node *n)
{
    return n->kind >= LOADED_LO && n->kind < LOADED_HI;
}

static int is_pcm(const struct node *n)
{
    return is_loaded(n) && n->kind == n->entry + PCM_OFFSET;
}

static int plays_sound(const struct node *n)
{
    return n->used && n->started && (is_pcm(n) || n->codec);
}

static int sound_running(void)
{
    uint32_t i;

    for (i = 0; i < NODES; i++)
        if (plays_sound(&g_d.node[i]))
            return 1;
    return 0;
}

// 1 if the node was waiting for its sound's end; its wait is removed
static int end_wait_take(uint32_t node)
{
    uint32_t i;

    for (i = 0; i < g_d.nend; i++)
        if (g_d.end_wait[i] == node) {
            for (g_d.nend--; i < g_d.nend; i++)
                g_d.end_wait[i] = g_d.end_wait[i + 1];
            return 1;
        }
    return 0;
}

// The create call's arguments, as text of one character per word: the stream device, "/host" and its channel's digit
static uint32_t input_channel(uint32_t words)
{
    uint32_t i, digit;

    for (i = 6; i + 6u < words; i++) {
        if (dsp_input(i) != '/' || dsp_input(i + 1u) != 'h' || dsp_input(i + 2u) != 'o' ||
            dsp_input(i + 3u) != 's' || dsp_input(i + 4u) != 't' || dsp_input(i + 6u))
            continue;
        digit = dsp_input(i + 5u);
        if (digit >= '2' && digit <= '9')
            return digit - '0';
    }
    return 0;
}

// the number behind "-x", 0 if there is none
static uint32_t create_option(uint32_t words, uint32_t option)
{
    uint32_t i, j, c, value;

    for (i = 16; i + 3u < words && i < 80u; i++) {
        if (dsp_input(i) != '-' || dsp_input(i + 1u) != option)
            continue;
        value = 0;
        for (j = i + 2u; j < words && j < i + 7u; j++) {
            c = dsp_input(j);
            if (!c)
                return value;
            if (c < '0' || c > '9')
                break;
            value = value * 10u + c - '0';
        }
    }
    return 0;
}

static struct node *node_create(uint32_t kind, uint32_t words)
{
    struct node *n;
    uint32_t i;

    for (i = 0; i < NODES && g_d.node[i].used; i++)
        ;
    if (i == NODES)
        return 0;
    n = &g_d.node[i];
    memset(n, 0, sizeof *n);
    n->used = 1;
    n->handle = 0x2F8002u + 2u * g_d.created++;
    n->kind = kind;
    if (kind == STI_CREATE)
        n->entry = STI_ENTRY;
    else if (kind == EAP_CONTROL_CREATE)
        n->entry = EAP_CONTROL_ENTRY;
    n->codec = codec_of(kind);
    n->input_channel = kind < LOADED_HI ? input_channel(words) : 0;
    if (n->input_channel) {
        n->width = create_option(words, 'w');
        n->height = create_option(words, 'h');
        n->samples = create_option(words, 'n');
        n->regions = create_option(words, 'r');
        n->bits = create_option(words, 'b');
    }
    n->rate = g_d.next_rate;
    n->chans = g_d.next_chans;
    logt("dsp: RMS create %x: node %x (rate %u, %u channel%s)", kind, n->handle, n->rate, n->chans,
         n->chans > 1u ? "s" : "");
    return n;
}

static int is_cook(const struct node *n)
{
    return n->entry + COOK_OFFSET == n->kind && n->chans == 1u &&
           (n->samples == 256u || n->samples == 512u || n->samples == 1024u) &&
           n->regions && n->regions <= 50u && n->bits && !(n->bits & 7u) && n->bits <= 32768u;
}

// what a loaded node with a stream of its own is: a movie's picture or sound
static void identify_movie_node(struct node *n)
{
    if (is_loaded(n) && n->entry + MPEG4_OFFSET == n->kind)
        n->video = N70VP_MPEG4_H263;
    else if (is_loaded(n) && n->entry + REALVIDEO_OFFSET == n->kind)
        n->video = N70VP_REALVIDEO;
    if (n->video)
        return;
    if (is_cook(n)) {
        n->codec = N70COD_COOK;
        n->movie_audio = 1;
    } else if (video_running() && is_loaded(n)) {
        if (n->entry == n->kind + AMR_OFFSET)
            n->codec = n->rate > 8000u ? N70COD_AMRWB : N70COD_AMRNB;
        else if (n->entry + AAC_OFFSET == n->kind)
            n->codec = N70COD_AAC;
        n->movie_audio = n->codec != N70COD_NONE;
    }
    if (n->movie_audio)
        mlog("dsp: movie sound node %x, codec %u, channel %u", n->handle, n->codec, n->input_channel);
}

static void node_execute(struct node *n, uint32_t entry)
{
    n->entry = entry;
    n->started = 1;
    if (n->input_channel)
        identify_movie_node(n);
    if (n->video)
        video_start(n);
}

static void node_delete(struct node *n)
{
    video_drop(n->handle);
    codec_drop(n->handle);
    n->used = 0;
    end_wait_take(n->handle);
    if (!sound_running())
        g_d.playing = 0;
}

static int rms_call(uint32_t cmd, uint32_t arg, uint32_t entry, uint32_t words, uint32_t *res)
{
    struct node *n;

    *res = 0;
    if (cmd == RMS_CREATE) {
        n = node_create(arg, words);
        if (n)
            *res = n->handle;
        return n != 0;
    }
    n = find(arg);
    if (!n)
        return 0;
    if (cmd == RMS_EXECUTE && !n->started && (!n->entry || n->entry == entry)) {
        node_execute(n, entry);
        return 1;
    }
    if (cmd == RMS_DELETE) {
        node_delete(n);
        return 1;
    }
    return 0;
}

// ---- messages

// The sound control node's command in a shared buffer; its status goes back in the first word. The phone asks about
// once a second how far a stream has played, which its players show as the elapsed time.
static void eap_command(uint32_t buf, uint32_t words)
{
    uint32_t cmd = rd16(buf), stream = rd16(buf + 2u), rate = rd16(buf + 6u), samples;

    if (!words)
        return;
    if (cmd == EAP_CREATE && words >= 6u) {
        if (rate < MPEG_RATES) {
            g_d.next_rate = g_mpeg_rates[rate];
            g_d.next_chans = rd16(buf + 10u) == 2u ? 2u : 1u;
        }
        aud_position_start(stream, g_d.next_chans);
    }
    if (cmd != EAP_GET_TICKS) {
        wr16(buf, EAP_STATUS_OK);
        return;
    }
    // the command stays in place (status 0 makes the phone wait forever), then the stream and 64 bits, high first
    samples = aud_position(stream);
    wr16(buf + 4u, 0);
    wr16(buf + 6u, 0);
    wr16(buf + 8u, samples >> 16);
    wr16(buf + 10u, samples & 0xFFFFu);
}

static int is_movie_audio_message(const struct node *n, uint32_t cmd)
{
    if (!n->movie_audio)
        return 0;
    switch (n->codec) {
    case N70COD_COOK:
        return cmd == COOK_START || cmd == COOK_SUSPEND;
    case N70COD_AAC:
        return cmd == AAC_START || cmd == AAC_SUSPEND || cmd == AAC_BIND_CLOCK;
    case N70COD_AMRNB:
    case N70COD_AMRWB:
        return cmd == AMR_START || cmd == AMR_SUSPEND || cmd == AMR_BIND_CLOCK;
    }
    return 0;
}

// a message for node q; 1 if out is its reply
static int node_message(uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t q, uint32_t *out)
{
    struct node *n = find(q);

    if (!n || !n->started) {
        mlog("dsp: message to unknown node %x: %x %x %x", q, cmd, a1, a2);
        return 0;
    }
    out[0] = cmd;
    out[1] = a1;
    out[2] = a2;
    out[3] = q;
    if (cmd == RMS_EXIT) {
        n->started = 0;
        video_drop(q);
        out[0] = RMS_EXITACK;
        out[1] = out[2] = 0;
        return 1;
    }
    if (cmd == RMS_BUFDESC) {
        if (n->entry == EAP_CONTROL_ENTRY)
            eap_command(SM_BUFFERS + 2u * a1, a2);
        return 1;
    }
    if (n->kind == VIDEO_SYNC_CREATE && video_sync_message(cmd, a1, a2, out))
        return 1;
    if (n->video && video_message(n->video, cmd, a1, a2, out))
        return 1;
    if (is_movie_audio_message(n, cmd))
        return 1;
    if (is_pcm(n) && (cmd == PCM_START || cmd == PCM_NOTIFY_END)) {
        if (cmd == PCM_NOTIFY_END && g_d.nend < NODES)
            g_d.end_wait[g_d.nend++] = q;
        return 0;
    }
    mlog("dsp: unsupported message to node %x: %x %x %x", q, cmd, a1, a2);
    return 0;
}

static void take_messages(void)
{
    uint32_t bank = MPU_TO_DSP_MESSAGES, count = rd16(bank + MESSAGE_COUNT), i, p, r[4];

    if (rd16(bank + MESSAGE_FLAG) || !count)
        return;
    for (i = 0; i < count; i++) {
        p = bank + MESSAGE_PACKETS + MESSAGE_SIZE * i;
        if (node_message(rd32hi(p), rd32hi(p + 4u), rd32hi(p + 8u), rd32hi(p + 12u), r))
            dsp_reply(r[0], r[1], r[2], r[3]);
    }
    wr16(bank + MESSAGE_COUNT, 0);
    wr16(bank + MESSAGE_FLAG, 1);
}

static void post_replies(void)
{
    uint32_t bank = DSP_TO_MPU_MESSAGES, i, k;

    if (!g_d.nreply || (rd16(bank + MESSAGE_COUNT) && !rd16(bank + MESSAGE_FLAG)))
        return;
    for (i = 0; i < g_d.nreply; i++)
        for (k = 0; k < 4; k++)
            wr32hi(bank + MESSAGE_PACKETS + MESSAGE_SIZE * i + 4u * k, g_d.reply[i][k]);
    wr16(bank + MESSAGE_COUNT, g_d.nreply);
    wr16(bank + MESSAGE_FLAG, 0);
    g_d.nreply = 0;
    g_d.notification = COPY_NOTIFICATION;
}

// ---- transfers

// the newest node that plays what comes in on channel ch
static struct node *stream_node(uint32_t ch)
{
    struct node *n, *best = 0;
    uint32_t i;

    for (i = 0; i < NODES; i++) {
        n = &g_d.node[i];
        if (plays_sound(n) && (!n->input_channel || n->input_channel == ch) && (!best || n->handle >= best->handle))
            best = n;
    }
    return best;
}

static void pcm_input(const struct node *n, uint32_t ch, uint32_t words)
{
    uint32_t bytes = words > STREAM_HEADER_WORDS ? (words - STREAM_HEADER_WORDS) * 2u : 0u, delay;
    uint32_t last = words >= STREAM_HEADER_WORDS ? dsp_input(1) & STREAM_LAST : 0u;

    if (!(g_d.playing & 1u << ch))
        logt("dsp: stream on channel %u, %u Hz x %u, buffer %u words", ch, n->rate, n->chans, words);
    g_d.playing |= 1u << ch;
    if (g_core.on) {
        delay = aud_stream(n->rate, n->chans, last, dsp_input_bytes(STREAM_HEADER_WORDS, bytes ? bytes : 1u), bytes);
    } else {
        delay = bytes / 2u * 32768u / (n->chans * n->rate);
        if (!delay)
            delay = 1;
    }
    dsp_at(delay, EV_REARM, 0);
    if (!last)
        return;
    g_d.playing &= ~(1u << ch);
    if (end_wait_take(n->handle))
        dsp_at(g_core.on ? aud_wait(0, n->rate, n->chans) : delay, EV_ENDED, n->handle);
}

static void stream_input(uint32_t ch, uint32_t words)
{
    const struct node *n = stream_node(ch);

    input_done(control(TX_CHANNEL_MASK) & ~(1u << ch));
    if (!n)
        return;
    g_d.stream_ready &= ~(1u << ch);
    if (!n->codec) {
        pcm_input(n, ch, words);
        return;
    }
    codec_input(n, words);
    if (!codec_wants_more())        // it is all in: the channel is free for the next one
        dsp_at(CODEC_REARM, EV_REARM, 0);
}

static void rms_input(uint32_t words)
{
    uint32_t cmd = rd32hi(MPU_TO_DSP_DATA), arg = rd32hi(MPU_TO_DSP_DATA + 4u);
    uint32_t entry = rd32hi(MPU_TO_DSP_DATA + 8u), res;

    if (!rms_call(cmd, arg, entry, words, &res)) {
        mlog("dsp: unsupported RMS call %x, %x, %x", cmd, arg, entry);
        return;
    }
    wr32hi(DSP_TO_MPU_DATA, 0);
    wr32hi(DSP_TO_MPU_DATA + 4u, res);
    wr32hi(DSP_TO_MPU_DATA + 8u, 0);
    set_control(RX_CHANNEL, RMS_RX_CHANNEL);
    set_control(RX_WORDS, 6);
    set_control(TX_READY, 0);
    set_control(RX_READY, 1);
    g_d.notification = COPY_NOTIFICATION;
}

// opens the channels the DSP wants data on; returns the mask
static uint32_t open_channels(void)
{
    uint32_t mask = control(TX_CHANNEL_MASK), streams = sound_running() ? g_d.stream_ready : 0u, open;

    open = (mask & ~STREAM_CHANNELS) | 1u << RMS_TX_CHANNEL | (streams & ~video_channel()) | video_wants();
    if (open != mask) {
        set_control(TX_CHANNEL_MASK, open);
        if (open & ~mask)
            g_d.notification = COPY_NOTIFICATION;
    }
    return open;
}

static void exchange(void)
{
    uint32_t open, ch, words;

    if (!g_d.bridge_ready)
        return;
    take_messages();
    post_replies();
    open = open_channels();
    if (!control(TX_READY) || control(RX_READY))
        return;
    ch = control(TX_CHANNEL);
    words = control(TX_WORDS);
    if (ch < 16u && (video_channel() & 1u << ch)) {
        if (video_input(words))
            input_done(open & ~(1u << ch));
        dsp_exchange_soon();
    } else if (ch != RMS_TX_CHANNEL && ch < 16u) {
        stream_input(ch, words);
    } else if (ch == RMS_TX_CHANNEL && words >= 6u) {
        rms_input(words);
    } else {
        mlog("dsp: unsupported program-copy transfer: channel %u, %u words", ch, words);
    }
}

// ---- the DSP as a whole

static void boot_ack(void)
{
    if (!g_d.running || control(BOOT_WORD) != BOOT_REQUEST)
        return;
    set_control(BOOT_WORD, 0);
    wr16(MPU_TO_DSP_MESSAGES + MESSAGE_FLAG, 1);
    g_d.bridge_ready = 1;
    mlog("dsp: boot ack");
}

void dsp_reset_line(uint32_t v)
{
    uint32_t run = v & RSTCT1_DSP_RUN ? 1u : 0u, i;

    if (run == g_d.running)
        return;
    g_d.running = run;
    g_d.nev = 0;                // drops the polls too: codec, tone and video must forget theirs
    codec_reset();
    tone_reset();
    video_reset();
    g_d.notification = 0;
    g_d.bridge_ready = 0;
    g_d.nreply = 0;
    g_d.nend = 0;
    g_d.playing = 0;
    g_d.created = 0;
    for (i = 0; i < NODES; i++)
        g_d.node[i].used = 0;
    logt("dsp: reset %s", run ? "released" : "asserted");
    if (run)
        dsp_at(BOOT_DELAY, EV_BOOT, 0);
}

void dsp_reset(void)
{
    memset(&g_d, 0, sizeof g_d);
    g_dsp_now = 0;
    g_d.next_rate = STREAM_RATE;
    g_d.next_chans = 1;
    dsp_streams_ready();
    codec_reset();
    aud_reset();
    video_reset();
}

static void run_event(uint32_t kind, uint32_t a)
{
    switch (kind) {
    case EV_EXCHANGE: exchange(); break;
    case EV_BOOT: boot_ack(); break;
    case EV_CODEC: codec_poll(); break;
    case EV_VIDEO: video_poll(); break;
    case EV_TONE: tone_poll(); break;
    case EV_REARM:
        dsp_streams_ready();
        dsp_exchange_soon();
        break;
    case EV_ENDED:
        if (find(a)) {
            dsp_reply(PCM_ENDED, 0, 0, a);
            dsp_exchange_soon();
        }
        break;
    }
}

void dsp_tick(uint32_t n)
{
    uint32_t i, k = 0, due = 0, kind[EVN], a[EVN];

    g_dsp_now += n;
    for (i = 0; i < g_d.nev; i++) {
        if ((int32_t)(g_d.ev[i].t - g_dsp_now) <= 0) {
            kind[due] = g_d.ev[i].kind;
            a[due++] = g_d.ev[i].a;
        } else {
            g_d.ev[k++] = g_d.ev[i];
        }
    }
    g_d.nev = k;
    for (i = 0; i < due; i++)
        run_event(kind[i], a[i]);
}

uint64_t dsp_next(void)
{
    uint32_t i, best = 0xFFFFFFFFu, d;

    for (i = 0; i < g_d.nev; i++) {
        d = (int32_t)(g_d.ev[i].t - g_dsp_now) > 0 ? g_d.ev[i].t - g_dsp_now : 1u;
        if (d < best)
            best = d;
    }
    return g_d.nev ? best : ~0ull;
}

void dsp_levels(uint32_t *m)
{
    if (g_d.notification)
        level_set(m, DSP_IRQ);
}

uint32_t dsp_read(uint32_t pa, int *hit)
{
    uint32_t v;

    switch (pa) {
    case DSP_SYSST:
        return g_d.sysst | SYSST_IDLE_DSP;
    case DSP_MAILBOX + MBOX_DSP2ARM:
        v = g_d.notification;
        g_d.notification = 0;
        return v;
    case DSP_MAILBOX + MBOX_DSP2ARM_FLAG:
        return g_d.notification ? 1u : 0u;
    case DSP_MAILBOX + MBOX_ARM2DSP_CMD:
    case DSP_MAILBOX + MBOX_ARM2DSP_FLAG:
        return 0;
    }
    *hit = 0;
    return 0;
}

void dsp_write(uint32_t pa, uint32_t v)
{
    if (pa == DSP_RSTCT1)
        dsp_reset_line(v);
    else if (pa == DSP_SYSST)
        g_d.sysst = v;
    else if (pa == DSP_MAILBOX + MBOX_ARM2DSP && v == COPY_NOTIFICATION)
        dsp_exchange_soon();
}
