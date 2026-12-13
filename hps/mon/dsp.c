// SPDX-License-Identifier: GPL-3.0-or-later
// C5510 DSP/BIOS bridge model for EHWAOMAP.pdd. Linux helpers decode compressed
// audio and video while the monitor handles transfers, timestamps and completion.
#include "mon.h"
#include "dev.h"
#include "dsp.h"
#include "../common/n70_video.h"

#define SHM                 0x10C00000u
#define BRIDGE_CONTROL      (SHM + 0x10u)
#define DSP_TO_MPU_DATA     (SHM + 0x2A8u)
#define MPU_TO_DSP_DATA     (SHM + 0x1004Cu)
#define MPU_TO_DSP_MESSAGES (SHM + 0x1FEF8u)
#define DSP_TO_MPU_MESSAGES (SHM + 0x1FDF0u)
#define MESSAGE_FLAG        0x00u
#define MESSAGE_COUNT       0x04u
#define MESSAGE_PACKETS     0x08u
#define MESSAGE_SIZE        16u
#define SM_BUFFERS          0x10B00000u
#define RMS_BUFDESC         0x20000000u
#define RMS_EXITACK         0x40000000u
#define RMS_EXIT            0x80000000u
#define EAP_STATUS_OK       0u
#define EAP_CREATE          0u
#define EAP_GET_TICKS       4u      // [4, stream] -> [4, stream, samples played: 64 bits, high halfword first]
#define TX_CHANNEL_MASK     0x00u
#define RX_READY            0x04u
#define RX_CHANNEL          0x06u
#define RX_WORDS            0x08u
#define TX_READY            0x0Au
#define TX_CHANNEL          0x0Cu
#define TX_WORDS            0x0Eu
#define COPY_NOTIFICATION   0x0800u
#define RMS_CREATE          0x2F0C44u
#define RMS_EXECUTE         0x2F3884u
#define RMS_DELETE          0x2F1BC4u
#define EAP_CONTROL_ENTRY   0x2F19B8u
#define RMS_TX_CHANNEL      0u
#define RMS_RX_CHANNEL      1u
#define STREAM_CHANNELS     (0xFFFFu & ~(1u << RMS_TX_CHANNEL) & ~(1u << RMS_RX_CHANNEL))
#define STREAM_RATE         22050u
#define STREAM_HEADER_WORDS 2u
#define STREAM_LAST         0x1000u
#define PCM_CREATE_OFFSET   0x834u   // pcm.dll55l: create 0x934, execute 0x100 in the same section
#define PCM_START           2u
#define PCM_NOTIFY_END      7u
#define PCM_ENDED           8u
#define VIDEO_SYNC_NODE     0x2E4F90u  // SYNCCLOCK_TI_create in the DSP base image
#define VIDEO_SYNC_NEW_UID  7u
#define VIDEO_SYNC_REGISTER 6u
#define VIDEO_POSITION      1u
#define VIDEO_RUN           2u
#define VIDEO_SUSPEND       3u
#define VIDEO_STOP          4u
#define VIDEO_DISPLAY_MODE  5u
#define VIDEO_PRIME         0x1Fu
#define VIDEO_ENDED         0x1Bu
#define VIDEO_DISPLAY       6u
#define VIDEO_CLEAR_FLAGS   7u
#define VIDEO_FLUSH         8u
#define VIDEO_SOURCE_SIZE   0xEu
#define VIDEO_ORIGIN        0x104u
#define VIDEO_RECT          0x105u
#define RV_VIDEO_RUN        3u
#define RV_VIDEO_SUSPEND    5u
#define RV_VIDEO_STOP       8u
#define RV_VIDEO_ENDED      4u
#define AMR_START           3u
#define AMR_SUSPEND         4u
#define AMR_BIND_CLOCK      6u
#define AAC_START           3u
#define AAC_SUSPEND         5u
#define AAC_BIND_CLOCK      15u
#define VIDEO_PROBE         ((volatile struct n70_video_bus *)MON_VA_OF(N70VP_BASE))
#define BOOT_DELAY          30u
#define MAILBOX_DELAY       4u
#define NODES               32u
#define EVN                 16u
#define REPLIES             16u

static const uint32_t g_eap_rates[] = { 96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000,
                                        11025, 8000 };

enum { EV_EXCHANGE, EV_BOOT, EV_REARM, EV_ENDED, EV_CODEC, EV_VIDEO, EV_TONE };

struct node {
    uint32_t handle, entry, kind, rate, chans, used, started;
    uint32_t codec, input_channel, movie_audio, video;
    uint32_t width, height, samples, regions, bits;
};

static struct {
    uint32_t now, running, notification, bridge_ready, created, next_rate, next_chans, stream_ready, playing;
    struct node node[NODES];
    struct { uint32_t t, kind, a; } ev[EVN];
    uint32_t nev;
    uint32_t reply[REPLIES][4], nreply;
    uint32_t end_wait[NODES], nend;
    uint32_t sysst;
    uint32_t warned;
} g_d;

static void at(uint32_t delay, uint32_t kind, uint32_t a)
{
    if (g_d.nev < EVN) {
        g_d.ev[g_d.nev].t = g_d.now + delay;
        g_d.ev[g_d.nev].kind = kind;
        g_d.ev[g_d.nev].a = a;
        g_d.nev++;
    }
}

// Each PCM node that asked to hear when its sound ends (PCM_NOTIFY_END) waits for its own PCM_ENDED.
// 1 if `node` was waiting; its wait is removed.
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

static struct node *find(uint32_t h)
{
    uint32_t i;

    for (i = 0; i < NODES; i++)
        if (g_d.node[i].used && g_d.node[i].handle == h)
            return &g_d.node[i];
    return 0;
}

/* One active RealPlayer video node. Reserve its transfer channel separately
   from the audio stream so a busy video decoder cannot stall audio transfers. */
static uint32_t g_video_node;
static uint32_t g_video_input_ready;
static uint32_t g_video_channel, g_video_format;
static uint32_t g_video_x, g_video_y, g_video_w, g_video_h;
static uint32_t g_video_rotation;
static uint32_t g_video_last_uid;
static uint32_t g_video_generation, g_video_frames;
static uint32_t g_video_ended_generation, g_video_discard_input;
static uint32_t g_video_clock_running, g_video_clock_ms, g_video_clock_start;

static void dc_clean(uint32_t va, uint32_t n);
static void dc_drop(uint32_t va, uint32_t n);

static uint32_t video_time_ms(void)
{
    uint32_t elapsed = g_video_clock_running ? g_d.now - g_video_clock_start : 0;
    return g_video_clock_ms + (uint32_t)(((uint64_t)elapsed * 1000u) >> 15);
}

static void video_stop(void)
{
    VIDEO_PROBE->magic = 0;
    dc_clean((uint32_t)VIDEO_PROBE, 32);
    g_video_input_ready = g_video_node = g_video_clock_running = 0;
}

static void video_reset_buffers(int new_decoder)
{
    g_video_discard_input = 1;
    dc_drop((uint32_t)&VIDEO_PROBE->frame_write, 32);
    g_video_generation = VIDEO_PROBE->generation + 1u;
    if (!g_video_generation)
        g_video_generation = 1u;
    if (new_decoder) {
        VIDEO_PROBE->decoder_session = g_video_generation;
        dc_clean((uint32_t)&VIDEO_PROBE->source_width, 32);
    }
    VIDEO_PROBE->generation = g_video_generation;
    VIDEO_PROBE->input_bytes = 0;
    VIDEO_PROBE->frame_read = VIDEO_PROBE->frame_write;
    VIDEO_PROBE->width = g_video_w;
    VIDEO_PROBE->height = g_video_h;
    VIDEO_PROBE->format = g_video_format;
    VIDEO_PROBE->rotation = g_video_rotation;
    VIDEO_PROBE->magic = N70VP_MAGIC;
    dc_clean((uint32_t)VIDEO_PROBE, 32);
    dc_clean((uint32_t)&VIDEO_PROBE->frame_read, 32);
}

// the decoder nodes the phone creates for compressed audio (their kind is the create call's argument)
static uint32_t codec_of(uint32_t kind)
{
    return kind == 0x1640C8u ? N70COD_MP3 : kind == 0x1635CCu ? N70COD_AAC :
           (kind == 0x162138u || kind == 0x16B430u) ? N70COD_AMRNB :
           kind == 0x166820u ? N70COD_AMRWB : N70COD_NONE;
}

static uint32_t input_channel(uint32_t words)
{
    for (uint32_t i = 6; i + 6 < words; ++i) {
        uint32_t at = MPU_TO_DSP_DATA + 2u * i;
        if (rd16(at) == '/' && rd16(at + 2u) == 'h' && rd16(at + 4u) == 'o' &&
            rd16(at + 6u) == 's' && rd16(at + 8u) == 't' && !rd16(at + 12u)) {
            uint32_t digit = rd16(at + 10u);
            if (digit >= '2' && digit <= '9')
                return digit - '0';
        }
    }
    return 0;
}

static uint32_t create_option(uint32_t words, uint32_t option)
{
    for (uint32_t i = 16; i + 3u < words && i < 80u; ++i) {
        uint32_t at = MPU_TO_DSP_DATA + 2u * i, value = 0;
        if (rd16(at) != '-' || rd16(at + 2u) != option)
            continue;
        for (uint32_t j = i + 2u; j < words && j < i + 7u; ++j) {
            uint32_t next = rd16(MPU_TO_DSP_DATA + j * 2u);
            if (!next)
                return value;
            if (next < '0' || next > '9')
                break;
            value = value * 10u + next - '0';
        }
    }
    return 0;
}

static void codec_stop(void);
static void eap_stream_start(uint32_t id);
static uint32_t eap_ticks(uint32_t id);
static struct {
    uint32_t node, codec, active, gen, wr, end_in, want, polling, rd, rate, chans, logged, maxw;
    uint32_t movie_audio;
} g_c;

static int pcm_node(const struct node *n)
{
    return n->kind >= 0x160000u && n->kind < 0x210000u &&
           n->kind == n->entry + PCM_CREATE_OFFSET;
}

static int pcm_running(void)
{
    uint32_t i;

    for (i = 0; i < NODES; i++)
        if (g_d.node[i].used && g_d.node[i].started && (pcm_node(&g_d.node[i]) || g_d.node[i].codec))
            return 1;
    return 0;
}

static void add_reply(uint32_t c, uint32_t a1, uint32_t a2, uint32_t q)
{
    if (g_d.nreply < REPLIES) {
        g_d.reply[g_d.nreply][0] = c;
        g_d.reply[g_d.nreply][1] = a1;
        g_d.reply[g_d.nreply][2] = a2;
        g_d.reply[g_d.nreply][3] = q;
        g_d.nreply++;
    }
}

static void schedule_exchange(void)
{
    uint32_t i;

    if (!g_d.bridge_ready)
        return;
    for (i = 0; i < g_d.nev; i++)
        if (g_d.ev[i].kind == EV_EXCHANGE)
            return;
    at(MAILBOX_DELAY, EV_EXCHANGE, 0);
}

static int node_message(uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t q, uint32_t *out)
{
    struct node *n = find(q);
    uint32_t buf, p0, p3;

    if (!n || !n->started) {
        logf("dsp: message to unknown node %x: %x %x %x", q, cmd, a1, a2);
        return 0;
    }
    out[0] = cmd;
    out[1] = a1;
    out[2] = a2;
    out[3] = q;
    if (n->kind == VIDEO_SYNC_NODE && cmd < RMS_BUFDESC) {
        if (cmd == VIDEO_SYNC_NEW_UID) {
            out[1] = ++g_video_last_uid;
            return 1;
        }
        if (cmd == VIDEO_SYNC_REGISTER && a1 && a1 <= g_video_last_uid) {
            out[1] = 0;
            return 1;
        }
        if (cmd >= 1u && cmd <= 5u) {
            if (cmd == 4u) {
                out[2] = video_time_ms();
            } else if (cmd == 1u || cmd == 5u) {
                g_video_clock_ms = video_time_ms();
                g_video_clock_running = 0;
                out[2] = 0;
            } else if (cmd == 2u) {
                if (!g_video_clock_running) {
                    g_video_clock_start = g_d.now;
                    g_video_clock_running = 1;
                }
                out[2] = 0;
            } else {
                g_video_clock_ms = a2;
                g_video_clock_start = g_d.now;
                g_video_clock_running = 0;
            }
            return 1;
        }
    }
    if (n->video && cmd < RMS_BUFDESC) {
        int real = n->video == N70VP_REALVIDEO;

        if (cmd == VIDEO_ORIGIN) {
            g_video_x = a1;
            g_video_y = a2;
        }
        if (cmd == (real ? 0xCu : VIDEO_DISPLAY) && (a1 == 0 || a1 == 90 || a1 == 270)) {
            g_video_rotation = a1;
            VIDEO_PROBE->rotation = a1;
            dc_clean((uint32_t)VIDEO_PROBE, 32);
        }
        if (cmd == VIDEO_RECT || cmd == (real ? 0x12u : VIDEO_SOURCE_SIZE)) {
            g_video_w = a1;
            g_video_h = a2;
            VIDEO_PROBE->width = a1;
            VIDEO_PROBE->height = a2;
            dc_clean((uint32_t)VIDEO_PROBE, 32);
        }
        if (cmd == (real ? 9u : VIDEO_POSITION)) {
            if (a1 >= PL_FB_W || a2 >= PL_FB_H)
                out[1] = out[2] = 0xffffffffu;
            else {
                g_video_x = a1;
                g_video_y = a2;
            }
            return 1;
        }
        if (cmd == (real ? RV_VIDEO_RUN : VIDEO_RUN) || cmd == (real ? RV_VIDEO_SUSPEND : VIDEO_SUSPEND)) {
            g_video_input_ready = cmd == (real ? RV_VIDEO_RUN : VIDEO_RUN) ? 1u << g_video_channel : 0u;
            if (g_video_input_ready)
                g_video_discard_input = 0;
            return 1;
        }
        if (cmd == (real ? RV_VIDEO_STOP : VIDEO_STOP) || (!real && cmd == VIDEO_FLUSH)) {
            g_video_input_ready = 0;
            video_reset_buffers(cmd != VIDEO_FLUSH || real);
            return 1;
        }
        // The MPEG-4 socket acknowledges the startup operations and control
        // setters by posting the input record back through NODE_putMsg.
        if ((real && ((cmd >= 6u && cmd <= 0x20u) || cmd == 0x21u)) ||
            (!real && (cmd == VIDEO_PRIME || cmd == VIDEO_DISPLAY_MODE || cmd == VIDEO_DISPLAY ||
                       cmd == VIDEO_CLEAR_FLAGS || cmd == VIDEO_SOURCE_SIZE || cmd == 0xCu)) ||
            (cmd >= 0x100u && cmd <= 0x107u))
            return 1;
    }
    if (n->movie_audio) {
        if (n->codec == N70COD_COOK && (cmd == 3u || cmd == 5u))
            return 1;
        if (n->codec == N70COD_AAC && (cmd == AAC_START || cmd == AAC_SUSPEND || cmd == AAC_BIND_CLOCK))
            return 1;
        if ((n->codec == N70COD_AMRNB || n->codec == N70COD_AMRWB) &&
            (cmd == AMR_START || cmd == AMR_SUSPEND || cmd == AMR_BIND_CLOCK))
            return 1;
    }
    if (cmd == RMS_EXIT) {
        n->started = 0;
        if (q == g_video_node)
            video_stop();
        out[0] = RMS_EXITACK;
        out[1] = out[2] = 0;
        return 1;
    }
    if (cmd == RMS_BUFDESC) {
        buf = SM_BUFFERS + 2u * a1;
        p0 = rd16(buf);
        p3 = rd16(buf + 6u);
        if (n->entry == EAP_CONTROL_ENTRY && a2 >= 6u && p0 == EAP_CREATE && p3 < 12u) {
            g_d.next_rate = g_eap_rates[p3];
            g_d.next_chans = rd16(buf + 10u) == 2u ? 2u : 1u;     // halfword 5: channels
        }
        if (n->entry == EAP_CONTROL_ENTRY && a2)
            wr16(buf, p0 == EAP_GET_TICKS ? EAP_GET_TICKS : EAP_STATUS_OK);    // ticks: the reply echoes 4
        if (n->entry == EAP_CONTROL_ENTRY && a2 >= 6u && p0 == EAP_CREATE)
            eap_stream_start(rd16(buf + 2u));
        if (n->entry == EAP_CONTROL_ENTRY && a2 && p0 == EAP_GET_TICKS) {
            uint64_t t = eap_ticks(rd16(buf + 2u));

            wr16(buf + 4u, (uint32_t)(t >> 48) & 0xFFFFu);
            wr16(buf + 6u, (uint32_t)(t >> 32) & 0xFFFFu);
            wr16(buf + 8u, (uint32_t)(t >> 16) & 0xFFFFu);
            wr16(buf + 10u, (uint32_t)t & 0xFFFFu);
        }
        return 1;
    }
    if (pcm_node(n) && (cmd == PCM_START || cmd == PCM_NOTIFY_END)) {
        if (cmd == PCM_NOTIFY_END && g_d.nend < NODES)
            g_d.end_wait[g_d.nend++] = q;
        return 0;
    }
    logf("dsp: unsupported message to node %x: %x %x %x", q, cmd, a1, a2);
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
            add_reply(r[0], r[1], r[2], r[3]);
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

static int rms_call(uint32_t cmd, uint32_t arg, uint32_t entry, uint32_t words, uint32_t *res)
{
    struct node *n;
    uint32_t i;

    if (cmd == RMS_CREATE) {
        for (i = 0; i < NODES && g_d.node[i].used; i++)
            ;
        if (i == NODES)
            return 0;
        n = &g_d.node[i];
        n->used = 1;
        n->started = 0;
        n->handle = 0x2F8002u + 2u * g_d.created++;
        n->entry = arg == 0x2F3434u ? 0x2F2810u : arg == 0x2F43E8u ? 0x2F19B8u : 0;   // /sti, /dbpipe0
        n->kind = arg;
        n->codec = codec_of(arg);
        n->input_channel = arg < 0x210000u ? input_channel(words) : 0;
        n->movie_audio = 0;
        n->video = 0;
        n->width = n->height = n->samples = n->regions = n->bits = 0;
        if (n->input_channel) {
            n->width = create_option(words, 'w');
            n->height = create_option(words, 'h');
            n->samples = create_option(words, 'n');
            n->regions = create_option(words, 'r');
            n->bits = create_option(words, 'b');
        }
        n->rate = g_d.next_rate;
        n->chans = g_d.next_chans;
        logt("dsp: RMS create %x: node %x (rate %u, %u channel%s)", arg, n->handle, n->rate, n->chans,
             n->chans > 1u ? "s" : "");
        *res = n->handle;
        return 1;
    }
    n = find(arg);
    if (cmd == RMS_EXECUTE && n && !n->started && (!n->entry || n->entry == entry)) {
        n->entry = entry;
        n->started = 1;
        if (n->input_channel && n->kind >= 0x160000u && n->kind < 0x210000u) {
            if (entry + 0x11e0u == n->kind)
                n->video = N70VP_MPEG4_H263;
            else if (entry + 0x3104u == n->kind)
                n->video = N70VP_REALVIDEO;
        }
        if (n->video) {
            if (!g_video_node)
                at(66u, EV_VIDEO, 0);
            g_video_node = n->handle;
            g_video_channel = n->input_channel;
            g_video_format = n->video;
            g_video_x = g_video_y = g_video_w = g_video_h = g_video_rotation = 0;
            VIDEO_PROBE->source_width = n->width;
            VIDEO_PROBE->source_height = n->height;
            dc_clean((uint32_t)&VIDEO_PROBE->source_width, 32);
            video_reset_buffers(1);
            g_video_frames = 0;
            logf("video trace: execute node %x at %x codec %u channel %u", n->handle, entry, n->video, g_video_channel);
        } else if (n->input_channel && entry + 0x6b8u == n->kind && n->chans == 1u &&
                   (n->samples == 256u || n->samples == 512u || n->samples == 1024u) &&
                   n->regions && n->regions <= 50u && n->bits && !(n->bits & 7u) && n->bits <= 32768u) {
            n->codec = N70COD_COOK;
            n->movie_audio = 1;
            logf("video trace: Cook %u samples, %u regions, %u bits on channel %u",
                 n->samples, n->regions, n->bits, n->input_channel);
        } else if (g_video_node && n->input_channel && n->kind >= 0x160000u && n->kind < 0x210000u) {
            // Relocating either module leaves its create-to-execute offset intact.
            if (entry == n->kind + 0x120u)
                n->codec = n->rate > 8000u ? N70COD_AMRWB : N70COD_AMRNB;
            else if (entry + 0x1954u == n->kind)
                n->codec = N70COD_AAC;
            n->movie_audio = n->codec != N70COD_NONE;
            if (n->movie_audio)
                logf("video trace: audio node %x codec %u channel %u", n->handle, n->codec, n->input_channel);
        }
        *res = 0;
        return 1;
    }
    if (cmd == RMS_DELETE && n) {
        if (arg == g_video_node)
            video_stop();
        if (g_c.active && g_c.node == arg)
            codec_stop();
        n->used = 0;
        end_wait_take(arg);
        if (!pcm_running())
            g_d.playing = 0;
        *res = 0;
        return 1;
    }
    return 0;
}

// ---------------------------------------------------------------- audio out (rtl/n70_audio.sv)
// Stream buffers go into the core's 16-bit ring at PL_AUD_BASE; the core resamples to 48 kHz and plays it.
// The phone gets its next buffer when the queued audio is down to g_aud_keep_us of sound, and "played out"
// (message 8) when the core has played the last sample, so the phone's pace is the speaker's.
// Every sound waits behind the queue: games that mix their effects into one endless stream (8 kHz, 48 ms
// buffers) hear each effect that late, so the queue is kept short. Under the CPU speed limit the phone needs
// longer to render the next buffer (firmware MIDI: ~20 ms at N70 speed, under 1 ms at full speed), so the
// queue grows with the slowdown, plus half again as margin: 66 ms at N70 speed.
#define AUD_MASK    (PL_AUD_SIZE - 1u)
#define AUD_KEEP_US 8000u           // default: sound left queued when the phone is asked for the next buffer
#define AUD_PRIME   256u            // 64-bit words queued before play (re)starts; PCM streams: one buffer
#define MEDIA_VOLUME_FULL 10
static struct { uint32_t rate, chans, wr, on, total, pending; } g_a;
static int32_t g_media_volume = MEDIA_VOLUME_FULL;
static uint32_t g_aud_keep_us = AUD_KEEP_US;
static const uint8_t *g_tone_zero;     // tone_poll's silence: not stream data
static uint32_t g_t_last_stream;       // g_d.now of the last stream write
// n70ctl cmd audkeep statistics: buffers, sum and minimum of the sound queued (us) when each buffer arrived, underruns
static struct { uint32_t n, sum_us, min_us, under0; } g_aq = { 0, 0, 0xFFFFFFFFu, 0 };

// rate * 2^32 / 48000
static uint32_t aud_step(uint32_t rate)
{
    return rate >= 48000u ? 0xFFFFFFFFu : (uint32_t)(((uint64_t)rate << 32) / 48000u);
}

static uint32_t aud_queued(void)
{
    return (g_a.wr - (dev_aud_rd(N70C_AUD_RD) & ~7u)) & AUD_MASK;
}

// 32 kHz ticks until the queue is down to `keep` bytes
static uint32_t aud_wait(uint32_t keep, uint32_t rate, uint32_t chans)
{
    uint32_t q = aud_queued();

    return q > keep ? (uint32_t)((uint64_t)(q - keep) * 32768u / (2u * chans * rate)) + 1u : 1u;
}

// stereo streams are interleaved L/R; the core's CTL bit 1 plays them so (else 2 channels played at half speed)
static void tone_mix_ring(uint32_t off, uint32_t n, uint32_t rate, uint32_t chans);

// The FPGA fetches whole 64-bit words and interpolates into the following
// word. Complete the last word and supply a silent interpolation endpoint.
// Neither the alignment bytes nor the lookahead count as guest samples.
static uint32_t aud_pad(uint32_t end)    // bytes aud_finish adds after data that ends at `end`
{
    return ((0u - end) & 7u) + 8u;
}

static void aud_finish(void)
{
    if (!g_a.on || !g_a.pending)
        return;
    uint8_t *ring = (uint8_t *)MON_VA_OF(PL_AUD_BASE);
    uint32_t off = g_a.wr, pad = aud_pad(off);
    for (uint32_t i = 0; i < pad; i++)
        ring[(off + i) & AUD_MASK] = 0;
    for (uint32_t a = off & ~31u; a < off + pad; a += 32u)
        MCR15(0, 7, 10, 1, MON_VA_OF(PL_AUD_BASE) + (a & AUD_MASK));
    dsb();
    g_a.wr = (off + pad) & AUD_MASK;
    g_a.pending = 0;
    dev_aud_wr(N70C_AUD_WR, g_a.wr);
    dev_aud_wr(N70C_AUD_CTL, 1u | (g_a.chans > 1u ? 2u : 0u) | (1u << 16));
}

static void aud_write(uint32_t rate, uint32_t chans, uint32_t last, const uint8_t *s, uint32_t n,
                      uint32_t prime, int32_t volume)
{
    uint8_t *ring = (uint8_t *)MON_VA_OF(PL_AUD_BASE);
    uint32_t i, a, off, free, st = chans > 1u ? 2u : 0u;

    if (rate != g_a.rate || chans != g_a.chans || !g_a.on) {
        // EN rising sets the core's RD to WR: start on a 64-bit word
        dev_aud_wr(N70C_AUD_CTL, 0);
        g_a.wr = (g_a.wr + 7u) & ~7u & AUD_MASK;
        dev_aud_wr(N70C_AUD_WR, g_a.wr);
        dev_aud_wr(N70C_AUD_STEP, aud_step(rate));
        dev_aud_wr(N70C_AUD_CTL, 1u | st | prime << 16);
        g_a.rate = rate;
        g_a.chans = chans;
        g_a.on = 1;
        g_a.pending = 0;
    }
    if (!s || !n) {
        if (last)
            aud_finish();
        return;
    }
    if (s != g_tone_zero)
        g_t_last_stream = g_d.now;
    free = PL_AUD_SIZE - aud_queued();
    // keep room for aud_finish's bytes and one spare word
    if (n + aud_pad(g_a.wr + n) + 8u > free) {
        logf("dsp: audio ring full, %u bytes dropped", n);
        return;
    }
    off = g_a.wr;
    if (volume == MEDIA_VOLUME_FULL) {
        for (i = 0; i < n; i++)
            ring[(off + i) & AUD_MASK] = s[i];
    } else {
        // Scale signed PCM before mixing the modem's independent key and alert tones.
        for (i = 0; i < n; i += 2u) {
            int32_t sample = (int16_t)((uint32_t)s[i] | (uint32_t)s[i + 1u] << 8);
            uint16_t scaled = (uint16_t)(sample * volume / MEDIA_VOLUME_FULL);

            ring[(off + i) & AUD_MASK] = (uint8_t)scaled;
            ring[(off + i + 1u) & AUD_MASK] = (uint8_t)(scaled >> 8);
        }
    }
    for (a = MON_VA_OF(PL_AUD_BASE + (off & ~31u)); a < MON_VA_OF(PL_AUD_BASE + off + n); a += 32u)
        MCR15(0, 7, 10, 1, MON_VA_OF(PL_AUD_BASE) + ((a - MON_VA_OF(PL_AUD_BASE)) & AUD_MASK));     // DCCMVAC
    dsb();
    g_a.wr = (off + n) & AUD_MASK;
    g_a.pending = 1;
    if (s != g_tone_zero) {
        tone_mix_ring(off, n, rate, chans);
        g_a.total += n;
    }
    if (last && s != g_tone_zero) {
        aud_finish();
    } else {
        dev_aud_wr(N70C_AUD_WR, g_a.wr);
        dev_aud_wr(N70C_AUD_CTL, 1u | st | prime << 16);
    }
}

void dsp_media_volume(uint32_t level)
{
    if (level <= MEDIA_VOLUME_FULL) {
        g_media_volume = (int32_t)level;
        logt("dsp: native media volume %u/%u", level, (uint32_t)MEDIA_VOLUME_FULL);
    }
}

// ---------------------------------------------------------------- modem tones (ISI 0x77, from ssi.c)
// Key clicks and DTMF come from the modem's own tone generator, which plays over whatever the DSP plays.
// MmfIsaTone.exe sends a byte program:
//   01 s   tone set: 00 DTMF, 0c key click         04 t   tone on (DTMF: the digit in ASCII; click: ff), 00 off
//   0a n   hold for n units (10 ms)                11 u   unit, in ms            0f, 10  (skipped)   0b  end
//   4x n   note x for n units, then quiet          05 c, 06  loop start and end (played once)
// The key click is 01 0c 04 ff 0a 0d 04 00 0a 0e 0b: 130 ms of tone, 140 ms quiet. The home screen's key
// tone is the Avkon sequence 01 00 11 0a 76 02 0b (20 ms); AlmAlert's 00 11 06 ... sequences use notes
// 40 and 73 with 0a n holds. A note is a semitone count in its low six bits (1 = C2, 0 = rest), so 76 is
// F6, 1397 Hz, and 71 is C6, 7a A6, 6c G5, 69 E5, as measured on a real S60 phone whose tone player takes the same
// byte programs; its units are 10 ms. A single note is audible for its program's length plus about 74 ms
// (the key tone's 20 ms is heard for 94 ms). The tone is added to the
// samples written to the core's ring (streams and decoded audio alike) and, with no stream running, written
// to the ring on its own.
#define TONE_SEGS       64u
#define TONE_CLICK_HZ   1000u
#define TONE_TAIL_MS    74u                 // a last note sounds this much longer than its program (measured)
#define TONE_RAMP       64u                 // samples of fade at each tone edge
#define TONE_POLL       164u                // 32 kHz ticks between looks at the ring with no stream (5 ms)
#define TONE_IDLE       983u                // no stream buffer for this long (30 ms): the tone plays on its own
#define TONE_RATE       16000u              // the ring's rate when only a tone plays
struct tone_seg { uint16_t f1, f2; uint32_t ms; };
static struct {
    struct tone_seg seg[TONE_SEGS];
    uint32_t n, i, amp, ph1, ph2, active, polling;
    uint32_t held;                          // a DTMF key's tone, sounding until its release frame
    uint32_t pos, len;                      // samples into segment i, its length at rate
    uint32_t rate;                          // the rate pos and len count at
} g_t;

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
    if (set == 0u) {
        for (k = 0; k < 16u; k++)
            if ((uint32_t)(uint8_t)keys[k] == t) {
                *f1 = row[k >> 2];
                *f2 = col[k & 3u];
            }
        return;
    }
    *f1 = TONE_CLICK_HZ;
}

static uint32_t tone_note(uint32_t x)
{
    static const uint16_t c7[12] = { 2093, 2217, 2349, 2489, 2637, 2794, 2960, 3136, 3322, 3520, 3729, 3951 };
    uint32_t s = x & 0x3Fu;

    // a semitone count: 1 = C2 (65.4 Hz), 0 is a rest (the melodies put 40 between their notes)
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
static int32_t tone_next(uint32_t rate)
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
        g = edge < TONE_RAMP ? (int32_t)edge : (int32_t)TONE_RAMP;
        v = (int32_t)(((int64_t)v * (int32_t)g_t.amp * g) / (32768 * (int32_t)TONE_RAMP));
    }
    g_t.pos++;
    return v;
}

// add the tone to n bytes of 16-bit samples at ring offset off (frames of chans samples)
static void tone_mix_ring(uint32_t off, uint32_t n, uint32_t rate, uint32_t chans)
{
    uint8_t *ring = (uint8_t *)MON_VA_OF(PL_AUD_BASE);
    uint32_t i, c, a, at;
    int32_t t, x;

    if (!g_t.active || !rate)
        return;
    for (i = 0; i + 2u * chans <= n && g_t.active; i += 2u * chans) {
        t = tone_next(rate);
        for (c = 0; c < chans; c++) {
            at = (off + i + 2u * c) & AUD_MASK;
            x = (int16_t)((uint32_t)ring[at] | (uint32_t)ring[(at + 1u) & AUD_MASK] << 8) + t;
            x = x > 32767 ? 32767 : x < -32768 ? -32768 : x;
            ring[at] = (uint8_t)x;
            ring[(at + 1u) & AUD_MASK] = (uint8_t)((uint32_t)x >> 8);
        }
    }
    for (a = MON_VA_OF(PL_AUD_BASE + (off & ~31u)); a < MON_VA_OF(PL_AUD_BASE + off + n); a += 32u)
        MCR15(0, 7, 10, 1, MON_VA_OF(PL_AUD_BASE) + ((a - MON_VA_OF(PL_AUD_BASE)) & AUD_MASK));     // DCCMVAC
    dsb();
}

// with no stream running: keep about 20 ms of tone queued in the ring
static void tone_poll(void)
{
    static const uint8_t zero[256];
    uint32_t rate, chans, want, n;

    g_tone_zero = zero;

    g_t.polling = 0;
    if (!g_t.active || !dev_aud())
        return;
    if (g_d.now - g_t_last_stream >= TONE_IDLE) {
        // a stopped ring (nothing played since boot, or the last sound was stopped) has no queue to count:
        // start it at the tone's rate first
        if (!g_a.on)
            aud_write(TONE_RATE, 1u, 1u, 0, 0, 1u, MEDIA_VOLUME_FULL);
        rate = g_a.rate;
        chans = g_a.chans;
        want = rate * 2u * chans / 50u;
        while (g_t.active && aud_queued() < want) {
            n = want - aud_queued();
            n = n > sizeof zero ? sizeof zero : n;
            n &= ~(2u * chans - 1u);
            if (!n)
                break;
            uint32_t off = g_a.wr;
            aud_write(rate, chans, 1, zero, n, 1, MEDIA_VOLUME_FULL);
            tone_mix_ring(off, n, rate, chans);      // (aud_write leaves the silence alone)
            if (!g_t.active)
                aud_finish();
        }
    }
    if (g_t.active) {
        g_t.polling = 1;
        at(TONE_POLL, EV_TONE, 0);
    }
}

#define TONE_HELD_MS    60000u              // a held key's tone: until the key's release frame stops it

// The keypad's own tone, '01 0c ... 04 ff' (set 0x0C, tone 0xFF): the phone sends it twice per key, with the key
// in the frame (ssi.c) while it goes down and 0xFF when it comes up. A DTMF key sounds its pair from the first
// frame to the second (and the tail), as long as it is held; the program's own timing is then only the length
// the phone waits for before it takes the tone as ended.
static int tone_is_key(const uint8_t *p, uint32_t n)
{
    uint32_t i, set = 0;

    for (i = 0; i + 1u < n; i += 2u) {
        if (p[i] == 0x0Bu)
            break;
        if (p[i] == 0x0Fu || p[i] == 0x10u || p[i] == 0x06u) {
            i--;
            continue;
        }
        if (p[i] == 0x01u)
            set = p[i + 1u];
        else if (p[i] == 0x04u)
            return set == 0x0Cu && p[i + 1u] == 0xFFu;
    }
    return 0;
}

// start a tone program (replacing one that plays); returns its length in ms. key: the key in the request
uint32_t dsp_tone_play(const uint8_t *p, uint32_t n, uint32_t level, uint32_t key)
{
    uint32_t i = 0, set = 0, f1 = 0, f2 = 0, total = 0, unit = 10, op, v, k1, k2;
    int keytone = tone_is_key(p, n);

    if (keytone && key == 0xFFu) {
        // the key came up: the held tone ends (with its tail), nothing new sounds
        for (; i + 1u < n && p[i] != 0x0Bu; i += 2u) {
            if (p[i] == 0x0Fu || p[i] == 0x10u || p[i] == 0x06u) {
                i--;
                continue;
            }
            if (p[i] == 0x11u)
                unit = p[i + 1u] ? p[i + 1u] : 10u;
            else if (p[i] == 0x0Au || (p[i] & 0xC0u) == 0x40u)
                total += p[i + 1u] * unit;
        }
        if (g_t.held)
            dsp_tone_stop();
        g_t.held = 0;
        return total;
    }
    g_t.held = 0;
    g_t.n = g_t.i = g_t.pos = 0;
    g_t.active = 0;
    while (i < n && g_t.n < TONE_SEGS) {
        op = p[i];
        if (op == 0x0Bu)
            break;
        if (op == 0x0Fu || op == 0x10u || op == 0x06u) {
            i++;
            continue;
        }
        if (i + 1u >= n)
            break;
        v = p[i + 1u];
        if (op == 0x01u) {
            set = v;
        } else if (op == 0x04u) {
            tone_freqs(set, v, &f1, &f2);
        } else if (op == 0x0Au || (op & 0xC0u) == 0x40u) {
            if (op != 0x0Au) {
                f1 = tone_note(op & 0x3Fu);
                f2 = 0;
            }
            g_t.seg[g_t.n].f1 = (uint16_t)f1;
            g_t.seg[g_t.n].f2 = (uint16_t)f2;
            g_t.seg[g_t.n++].ms = v * unit;
            total += v * unit;
            if (op != 0x0Au)
                f1 = 0;
        } else if (op == 0x11u) {
            unit = v ? v : 10u;
        } else if (op != 0x05u) {
            logf("dsp: tone op %02x not known: program dropped", op);
            g_t.n = 0;
            return 0;
        }
        i += 2u;
    }
    tone_freqs(0, key, &k1, &k2);
    if (keytone && k1) {
        g_t.seg[0].f1 = (uint16_t)k1;
        g_t.seg[0].f2 = (uint16_t)k2;
        g_t.seg[0].ms = TONE_HELD_MS;
        g_t.n = 1;
        g_t.held = 1;
    }
    if (g_t.n && (g_t.seg[g_t.n - 1u].f1 || g_t.seg[g_t.n - 1u].f2))
        g_t.seg[g_t.n - 1u].ms += TONE_TAIL_MS;
    if (!g_t.n || !dev_aud())
        return total;
    g_t.amp = level ? level * 48u : 6144u;
    g_t.rate = 0;
    g_t.active = 1;
    // into the sound already queued (2 ms past where the core reads), so the tone starts now
    if (g_a.on && g_d.now - g_t_last_stream < TONE_IDLE) {
        uint32_t skip = (g_a.rate * 2u * g_a.chans / 500u + 7u) & ~7u, q = aud_queued();
        if (q > skip)
            tone_mix_ring((dev_aud_rd(N70C_AUD_RD) + skip) & ~7u & AUD_MASK, q - skip, g_a.rate, g_a.chans);
    }
    if (!g_t.polling) {
        g_t.polling = 1;
        at(1, EV_TONE, 0);
    }
    return total;
}

void dsp_tone_stop(void)
{
    uint32_t ms;

    // A tone that is sounding goes on for the tail after its stop, as on the phone: a DTMF key tapped for 60 ms is
    // heard for 130, a key held for a second is heard for a second and the tail. Only a tone that would play
    // longer is cut to that; one that has not started to sound stops at once.
    if (g_t.active && g_t.rate && g_t.i < g_t.n && (g_t.seg[g_t.i].f1 || g_t.seg[g_t.i].f2)) {
        ms = (uint32_t)((uint64_t)g_t.pos * 1000u / g_t.rate) + TONE_TAIL_MS;
        if (ms < g_t.seg[g_t.i].ms)
            g_t.seg[g_t.i].ms = ms;
        g_t.n = g_t.i + 1u;
        return;
    }
    g_t.active = 0;
}

// n70ctl cmd audkeep: arg 1..1000000 sets the sound kept queued (us) before the next buffer is asked for; 0 logs and
// clears the queue statistics.
uint32_t dsp_aud_keep(uint32_t us)
{
    uint32_t under = dev_aud() ? dev_aud_rd(N70C_AUD_UNDER) : 0u;

    if (us && us <= 1000000u) {
        g_aud_keep_us = us;
        logf("dsp: audio queue kept at %u us", us);
    } else {
        logf("dsp: audio queue keep %u us: %u buffers, queued at arrival avg %u us min %u us, %u underruns",
             g_aud_keep_us, g_aq.n, g_aq.n ? g_aq.sum_us / g_aq.n : 0u, g_aq.n ? g_aq.min_us : 0u,
             under - g_aq.under0);
    }
    g_aq.n = g_aq.sum_us = 0;
    g_aq.min_us = 0xFFFFFFFFu;
    g_aq.under0 = under;
    return g_aud_keep_us;
}

// ---------------------------------------------------------------- stream position (EAP get ticks)
// The phone asks /dbpipe0 about once a second how far stream N has played (the DSP's EAP_getTicks): the
// reply echoes the command (4; status 0 makes the phone wait forever) and the stream, then the samples
// played per channel as 64 bits. Its players show that as the elapsed time. Counted from what the core
// has played since the stream was created.
static struct { uint32_t id, total0, rate, chans, logged; } g_e;

static void eap_stream_start(uint32_t id)
{
    g_e.id = id;
    g_e.total0 = g_a.total;
    g_e.rate = g_d.next_rate;
    g_e.chans = g_d.next_chans;
    g_e.logged = 0;
}

static uint32_t eap_ticks(uint32_t id)
{
    uint32_t played = g_a.total - g_e.total0, q = dev_aud() && g_a.on ? aud_queued() : 0u;

    played = played > q ? played - q : 0u;
    if (g_e.logged++ < 4u)
        logt("dsp: EAP ticks for stream %u (current %u): %u samples", id, g_e.id, played / (2u * g_e.chans));
    return id == g_e.id ? played / (2u * g_e.chans) : 0u;
}

// ---------------------------------------------------------------- compressed audio (decoded by ctl/n70aud.c)
// The phone sends a decoder node the file itself on a stream channel: MP3 and AAC as the bytes of the file
// (16-bit big-endian words), AMR one frame per buffer (its bytes in order from header word 1, ToC first).
// The monitor passes them to n70aud in the input ring; n70aud's PCM comes back through the output ring and
// goes to the core like a PCM stream. The phone gets its next buffer while little is waiting to be decoded
// and played, and the "played out" message once all has played: 4 for MP3 and AAC, 5 for AMR and AMR-WB
// (each decoder's gateway reports that message as Stopped).
#define CODEC_POLL      164u                // 32 kHz ticks between looks at n70aud's output (5 ms)
#define CODEC_IN_LOW    16384u              // input bytes waiting below which the phone may send more
#define CODEC_AHEAD     32768u              // PCM bytes (output ring + audio ring) before the phone waits
#define CODEC_QUEUE     24576u              // PCM bytes kept in the core's ring
#define CODEC_ENDED(c)  ((c) == N70COD_AMRNB || (c) == N70COD_AMRWB ? 5u : 4u)
#define CIN_H           ((volatile struct n70cin *)MON_VA_OF(PL_CIN_BASE))
#define COUT_H          ((volatile struct n70cout *)MON_VA_OF(PL_COUT_BASE))
static uint8_t g_pkt[8192];

static void dc_clean(uint32_t va, uint32_t n)
{
    uint32_t a;

    for (a = va & ~31u; a < va + n; a += 32u)
        MCR15(0, 7, 10, 1, a);      // DCCMVAC
    dsb();
}

// before reading what n70aud wrote: drop core 1's copy (lines the monitor writes are always clean)
static void dc_drop(uint32_t va, uint32_t n)
{
    uint32_t a;

    for (a = va & ~31u; a < va + n; a += 32u)
        MCR15(0, 7, 14, 1, a);      // DCCIMVAC
    dsb();
}

static void codec_start(const struct node *n)
{
    volatile struct n70cin *h = CIN_H;

    if (!n)
        return;
    if (!g_c.gen)
        g_c.gen = CIN_H->gen;       // generations go on from the last boot's (n70aud may have seen it)
    if (!++g_c.gen)
        g_c.gen = 1;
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
    COUT_H->rd = g_c.rd;
    dc_clean((uint32_t)COUT_H + 32u, 4u);
    h->gen = g_c.gen;
    dc_clean((uint32_t)h, 32u);
    g_c.logged = 0;
    logt("dsp: %s stream %u: node %x, %u Hz x %u", g_c.codec == N70COD_MP3 ? "MP3" : g_c.codec == N70COD_AAC ?
         "AAC" : g_c.codec == N70COD_AMRNB ? "AMR" : g_c.codec == N70COD_AMRWB ? "AMR-WB" : "Cook",
         g_c.gen, n->handle, n->rate, n->chans);
    if (!g_c.polling) {
        g_c.polling = 1;
        at(CODEC_POLL, EV_CODEC, 0);
    }
}

// the phone dropped the node (stop, skip, a new track): n70aud drops the stream, the core stops at once
static void codec_stop(void)
{
    if (!g_c.active)
        return;
    g_c.active = 0;
    if (!++g_c.gen)
        g_c.gen = 1;
    CIN_H->codec = N70COD_NONE;     // an empty stream: n70aud drops what it had
    CIN_H->start = g_c.wr;
    CIN_H->gen = g_c.gen;
    dc_clean((uint32_t)CIN_H, 32u);
    dev_aud_wr(N70C_AUD_CTL, 0);
    g_a.on = 0;
    if (g_c.want) {
        g_c.want = 0;
        g_d.stream_ready = STREAM_CHANNELS;
    }
    logt("dsp: compressed stream stopped");
}

// n70aud's input position, once it has taken this stream (before that: the stream's start)
static uint32_t codec_in_rd(void)
{
    dc_drop((uint32_t)COUT_H, 32u);
    if (COUT_H->gen != g_c.gen || COUT_H->magic != N70COUT_MAGIC)
        return CIN_H->start;
    dc_drop((uint32_t)CIN_H + 32u, 32u);
    return CIN_H->rd;
}

static uint32_t frame_movie_aac(const uint8_t *source, uint32_t bytes)
{
    enum { ADTS_SIZE = 7 };
    uint32_t index = 0, size = bytes + ADTS_SIZE;

    while (index < sizeof g_eap_rates / sizeof g_eap_rates[0] && g_eap_rates[index] != g_c.rate)
        ++index;
    if (!bytes || size > 8191u || size > sizeof g_pkt || index >= sizeof g_eap_rates / sizeof g_eap_rates[0])
        return 0;
    // The movie gateway gives the DSP one raw AAC-LC access unit per buffer.
    // Add its transport header for the same worker that handles standalone AAC.
    g_pkt[0] = 0xff;
    g_pkt[1] = 0xf1;
    g_pkt[2] = (uint8_t)(0x40u | index << 2 | g_c.chans >> 2);
    g_pkt[3] = (uint8_t)((g_c.chans & 3u) << 6 | size >> 11);
    g_pkt[4] = (uint8_t)(size >> 3);
    g_pkt[5] = (uint8_t)((size & 7u) << 5 | 0x1fu);
    g_pkt[6] = 0xfc;
    for (uint32_t i = 0; i < bytes; ++i)
        g_pkt[ADTS_SIZE + i] = source[i ^ 1u];
    return size;
}

// one stream buffer for the decoder node: its bytes as a packet in the input ring
static void codec_buffer(uint32_t words, uint32_t hdr1)
{
    volatile struct n70cin *h = CIN_H;
    uint32_t n = words > STREAM_HEADER_WORDS ? (words - STREAM_HEADER_WORDS) * 2u : 0u, len, i, w, pos, last;
    const uint8_t *s = guest_pa_ptr(MPU_TO_DSP_DATA + 2u * STREAM_HEADER_WORDS, n ? n : 1u);
    volatile uint32_t *d = (volatile uint32_t *)MON_VA_OF(PL_CIN_DATA);
    int amr = g_c.codec == N70COD_AMRNB || g_c.codec == N70COD_AMRWB;
    uint32_t hdr0 = words ? rd16(MPU_TO_DSP_DATA) : 0u;

    if (!s)
        n = 0;
    if (amr) {
        g_pkt[0] = (uint8_t)hdr1;
        g_pkt[1] = (uint8_t)(hdr1 >> 8);
        for (i = 0; i < n && i + 2u < sizeof g_pkt; i++)
            g_pkt[2u + i] = s[i];
        len = words >= STREAM_HEADER_WORDS ? n + 2u : 0u;
        last = hdr0 != 0u;
    } else if (g_c.movie_audio && g_c.codec == N70COD_AAC) {
        len = frame_movie_aac(s, n);
        last = !n || (hdr1 & STREAM_LAST) != 0u;
    } else {
        for (i = 0; i < n && i < sizeof g_pkt; i++)
            g_pkt[i] = s[i ^ 1u];
        len = n;
        if (hdr1 & 1u && len)
            len--;                  // an odd last byte
        last = (hdr1 & STREAM_LAST) != 0u;
        // Cook sends a header-only record with the end bit in its first word.
        if (g_c.codec == N70COD_COOK)
            last = words == STREAM_HEADER_WORDS && hdr0 == 0x0100u;
        // AAC's last buffer carries no flag (header 0000 0001 seen): it is the short one (or an empty one)
        if (g_c.codec == N70COD_AAC && (!n || words < g_c.maxw))
            last = 1;
        if (words > g_c.maxw)
            g_c.maxw = words;
    }
    if (len > sizeof g_pkt)
        len = sizeof g_pkt;
    if ((g_c.logged < 4u && (hdr0 || !amr)) ||
        (g_c.movie_audio && (!n || (!amr && (hdr1 & STREAM_LAST))))) {
        g_c.logged++;
        logt("dsp: codec buffer header %04x %04x, %u words, prefix %02x %02x %02x %02x %02x %02x",
             hdr0, hdr1, words, g_pkt[0], g_pkt[1], g_pkt[2], g_pkt[3], g_pkt[4], g_pkt[5]);
    }
    if (g_c.wr - codec_in_rd() + 4u + len + 4u > PL_CIN_DSIZE) {
        logf("dsp: decoder input ring full, %u bytes dropped (n70aud not running?)", len);
    } else {
        pos = g_c.wr;
        d[(pos & (PL_CIN_DSIZE - 1u)) >> 2] = len | (last ? N70CPKT_END : 0u);
        for (i = 0; i < len; i += 4u) {
            w = (uint32_t)g_pkt[i] | (uint32_t)(i + 1u < len ? g_pkt[i + 1u] : 0u) << 8 |
                (uint32_t)(i + 2u < len ? g_pkt[i + 2u] : 0u) << 16 | (uint32_t)(i + 3u < len ? g_pkt[i + 3u] : 0u) << 24;
            d[((pos + 4u + i) & (PL_CIN_DSIZE - 1u)) >> 2] = w;
        }
        for (i = 0; i < 4u + len + 31u; i += 32u)
            dc_clean(MON_VA_OF(PL_CIN_DATA) + ((pos + i) & (PL_CIN_DSIZE - 1u)), 1u);
        g_c.wr = pos + 4u + ((len + 3u) & ~3u);
        h->wr = g_c.wr;
        dc_clean((uint32_t)h, 32u);
    }
    if (last) {
        g_c.end_in = 1;
        logt("dsp: compressed stream %u: all of it is in (%u bytes of packets)", g_c.gen, g_c.wr - h->start);
    }
    g_c.want = !last;
}

// every CODEC_POLL while a stream runs: PCM to the core, the next buffer from the phone, the end
static void codec_poll(void)
{
    volatile struct n70cout *o = COUT_H;
    uint32_t wr, gen, done, rate, chans, avail = 0, n, room, off, q;

    g_c.polling = 0;
    if (!g_c.active)
        return;
    dc_drop((uint32_t)o, 32u);
    gen = o->gen;
    wr = o->wr;
    done = o->done;
    rate = o->rate ? o->rate : g_c.rate;
    chans = o->chans ? o->chans : g_c.chans;
    q = dev_aud() && g_a.on ? aud_queued() : 0u;     // stopped, the core's read position means nothing
    if (gen == g_c.gen && o->magic == N70COUT_MAGIC) {
        avail = wr - g_c.rd;
        room = q < CODEC_QUEUE ? CODEC_QUEUE - q : 0u;
        n = (avail < room ? avail : room) & ~(2u * chans - 1u);
        if (n > 8192u)
            n = 8192u;
        off = g_c.rd & (PL_COUT_DSIZE - 1u);
        if (off + n > PL_COUT_DSIZE)
            n = PL_COUT_DSIZE - off;
        if (n) {
            if (dev_aud()) {
                dc_drop(MON_VA_OF(PL_COUT_DATA) + off, n);
                aud_write(rate, chans, done && n == avail, (const uint8_t *)MON_VA_OF(PL_COUT_DATA) + off,
                          n, AUD_PRIME, g_media_volume);
                q = aud_queued();
            }
            g_c.rd += n;
            avail -= n;
            o->rd = g_c.rd;
            dc_clean((uint32_t)o + 32u, 4u);
        }
    }
    // The decoder can signal completion after the last PCM was consumed.
    if (g_c.end_in && gen == g_c.gen && done && o->magic == N70COUT_MAGIC && !avail && dev_aud() && g_a.on) {
        aud_finish();
        q = aud_queued();
    }
    if (g_c.want) {
        if (g_c.wr - codec_in_rd() < CODEC_IN_LOW && avail + q < CODEC_AHEAD) {
            g_c.want = 0;
            g_d.stream_ready = STREAM_CHANNELS;
            schedule_exchange();
        }
    }
    if (g_c.end_in && gen == g_c.gen && done && avail < 2u * chans && q < 8u) {
        logt("dsp: compressed stream %u played out (%u PCM bytes, %u decoder errors)", g_c.gen, wr, o->errors);
        g_c.active = 0;
        if (find(g_c.node)) {
            add_reply(CODEC_ENDED(g_c.codec), 0, 0, g_c.node);
            schedule_exchange();
        }
        return;
    }
    g_c.polling = 1;
    at(CODEC_POLL, EV_CODEC, 0);
}

static void stream_data(uint32_t ch, uint32_t words)
{
    uint32_t rate = STREAM_RATE, chans = 1, i, best = 0, delay, hdr1, codec = 0, n;

    for (i = 0; i < NODES; i++)
        if (g_d.node[i].used && g_d.node[i].started && (pcm_node(&g_d.node[i]) || g_d.node[i].codec) &&
            (!g_d.node[i].input_channel || g_d.node[i].input_channel == ch) && g_d.node[i].handle >= best) {
            best = g_d.node[i].handle;
            rate = g_d.node[i].rate;
            chans = g_d.node[i].chans;
            codec = g_d.node[i].codec;
        }
    if (!best) {
        wr16(BRIDGE_CONTROL + TX_READY, 0);
        wr16(BRIDGE_CONTROL + TX_CHANNEL_MASK, rd16(BRIDGE_CONTROL + TX_CHANNEL_MASK) & ~(1u << ch));
        g_d.notification = COPY_NOTIFICATION;
        return;
    }
    hdr1 = words >= STREAM_HEADER_WORDS ? rd16(MPU_TO_DSP_DATA + 2u) : 0;
    if (codec) {
        if (!g_c.active || g_c.node != best)
            codec_start(find(best));
        codec_buffer(words, hdr1);
        wr16(BRIDGE_CONTROL + TX_READY, 0);
        wr16(BRIDGE_CONTROL + TX_CHANNEL_MASK, rd16(BRIDGE_CONTROL + TX_CHANNEL_MASK) & ~(1u << ch));
        g_d.stream_ready &= ~(1u << ch);
        g_d.notification = COPY_NOTIFICATION;
        if (!g_c.want)
            at(1000u, EV_REARM, 0);     // the stream is all in: the channel is free for the next one
        return;                     // else the next buffer: codec_poll
    }
    if (!(g_d.playing & 1u << ch))
        logt("dsp: stream on channel %u, %u Hz x %u, buffer %u words", ch, rate, chans, words);
    g_d.playing |= 1u << ch;
    wr16(BRIDGE_CONTROL + TX_READY, 0);
    wr16(BRIDGE_CONTROL + TX_CHANNEL_MASK, rd16(BRIDGE_CONTROL + TX_CHANNEL_MASK) & ~(1u << ch));
    g_d.stream_ready &= ~(1u << ch);
    g_d.notification = COPY_NOTIFICATION;
    if (dev_aud()) {
        uint32_t bps = 2u * chans * rate, prime;

        n = words > STREAM_HEADER_WORDS ? (words - STREAM_HEADER_WORDS) * 2u : 0u;
        prime = n / 8u;
        if (prime > AUD_PRIME)
            prime = AUD_PRIME;
        if (!prime)
            prime = 1u;
        if (g_a.on && g_a.rate == rate && g_a.chans == chans) {
            uint32_t us = (uint32_t)((uint64_t)aud_queued() * 1000000u / bps);

            g_aq.n++;
            g_aq.sum_us += us;
            if (us < g_aq.min_us)
                g_aq.min_us = us;
        }
        aud_write(rate, chans, hdr1 & STREAM_LAST,
                  guest_pa_ptr(MPU_TO_DSP_DATA + 2u * STREAM_HEADER_WORDS, n ? n : 1u),
                  n, prime, MEDIA_VOLUME_FULL);
        uint32_t keep = g_thr_k16 > 16u ? g_aud_keep_us * g_thr_k16 * 3u / 32u : g_aud_keep_us;
        delay = aud_wait((uint32_t)((uint64_t)keep * bps / 1000000u), rate, chans);
    } else {
        delay = words > STREAM_HEADER_WORDS ? (words - STREAM_HEADER_WORDS) * 32768u / (chans * rate) : 0;
        if (!delay)
            delay = 1;
    }
    at(delay, EV_REARM, 0);
    if (hdr1 & STREAM_LAST) {
        g_d.playing &= ~(1u << ch);
        if (end_wait_take(best))     // only the node whose stream ended
            at(dev_aud() ? aud_wait(0, rate, chans) : delay, EV_ENDED, best);
    }
}

static void exchange(void)
{
    uint32_t mask, streams, want, nw, ch, len, cmd, arg, entry, res;

    if (!g_d.bridge_ready)
        return;
    take_messages();
    post_replies();
    mask = rd16(BRIDGE_CONTROL + TX_CHANNEL_MASK);
    streams = pcm_running() ? g_d.stream_ready : 0;
    if (g_video_node)
        streams &= ~(1u << g_video_channel);
    want = 1u << RMS_TX_CHANNEL | streams;
    if (g_video_input_ready) {
        dc_drop((uint32_t)&VIDEO_PROBE->input_read, 32);
        if (VIDEO_PROBE->input_write == VIDEO_PROBE->input_read)
            want |= g_video_input_ready;
    }
    nw = (mask & ~STREAM_CHANNELS) | want;
    if (nw != mask) {
        wr16(BRIDGE_CONTROL + TX_CHANNEL_MASK, nw);
        if (nw & ~mask)
            g_d.notification = COPY_NOTIFICATION;
    }
    if (!rd16(BRIDGE_CONTROL + TX_READY) || rd16(BRIDGE_CONTROL + RX_READY))
        return;
    ch = rd16(BRIDGE_CONTROL + TX_CHANNEL);
    len = rd16(BRIDGE_CONTROL + TX_WORDS);
    if (g_video_node && ch == g_video_channel) {
        dc_drop((uint32_t)&VIDEO_PROBE->input_read, 32);
        if (len && !g_video_discard_input && VIDEO_PROBE->input_write != VIDEO_PROBE->input_read) {
            schedule_exchange();
            return;
        }
        if (len && !g_video_discard_input && len <= N70VP_PACKET_WORDS * 2u) {
            for (uint32_t i = 0; i < len; i += 2)
                VIDEO_PROBE->input[i / 2] = rd16(MPU_TO_DSP_DATA + 2u * i) |
                    (i + 1u < len ? rd16(MPU_TO_DSP_DATA + 2u * i + 2u) << 16 : 0u);
            dc_clean((uint32_t)VIDEO_PROBE->input, len * 2u);
            VIDEO_PROBE->input_bytes = len * 2u;
            ++VIDEO_PROBE->input_write;
            dc_clean((uint32_t)VIDEO_PROBE, 32);
        }
        if (!len)
            g_video_input_ready = 0;
        wr16(BRIDGE_CONTROL + TX_READY, 0);
        wr16(BRIDGE_CONTROL + TX_CHANNEL_MASK, nw & ~(1u << ch));
        g_d.notification = COPY_NOTIFICATION;
        schedule_exchange();
        return;
    }
    if (ch != RMS_TX_CHANNEL && ch < 16u) {
        stream_data(ch, len);
        return;
    }
    if (ch != RMS_TX_CHANNEL || len < 6u) {
        logf("dsp: unsupported program-copy transfer: channel %u, %u words", ch, len);
        return;
    }
    cmd = rd32hi(MPU_TO_DSP_DATA);
    arg = rd32hi(MPU_TO_DSP_DATA + 4u);
    entry = rd32hi(MPU_TO_DSP_DATA + 8u);
    if (!rms_call(cmd, arg, entry, len, &res)) {
        logf("dsp: unsupported RMS call %x, %x, %x", cmd, arg, entry);
        return;
    }
    wr32hi(DSP_TO_MPU_DATA, 0);
    wr32hi(DSP_TO_MPU_DATA + 4u, res);
    wr32hi(DSP_TO_MPU_DATA + 8u, 0);
    wr16(BRIDGE_CONTROL + RX_CHANNEL, RMS_RX_CHANNEL);
    wr16(BRIDGE_CONTROL + RX_WORDS, 6);
    wr16(BRIDGE_CONTROL + TX_READY, 0);
    wr16(BRIDGE_CONTROL + RX_READY, 1);
    g_d.notification = COPY_NOTIFICATION;
}

static void video_poll(void)
{
    if (!g_video_node)
        return;
    if (g_video_input_ready && !(rd16(BRIDGE_CONTROL + TX_CHANNEL_MASK) & g_video_input_ready)) {
        dc_drop((uint32_t)&VIDEO_PROBE->input_read, 32);
        if (VIDEO_PROBE->input_write == VIDEO_PROBE->input_read)
            schedule_exchange();
    }
    dc_drop((uint32_t)&VIDEO_PROBE->frame_write, 32);
    if (VIDEO_PROBE->frame_read != VIDEO_PROBE->frame_write &&
        (VIDEO_PROBE->frame_generation != g_video_generation || VIDEO_PROBE->pts <= video_time_ms())) {
        uint32_t w = VIDEO_PROBE->frame_w, h = VIDEO_PROBE->frame_h;

        if (VIDEO_PROBE->frame_generation == g_video_generation && w && h && w <= N70VP_WIDTH && h <= N70VP_HEIGHT) {
            dc_drop((uint32_t)VIDEO_PROBE->frame, w * h * 4u);
            dev_video_present(g_video_x, g_video_y, w, h, VIDEO_PROBE->frame);
            if (++g_video_frames == 1 || g_video_frames % 30 == 0)
                logf("video trace: presented %u at %u ms", g_video_frames, VIDEO_PROBE->pts);
        }
        VIDEO_PROBE->frame_read = VIDEO_PROBE->frame_write;
        dc_clean((uint32_t)&VIDEO_PROBE->frame_read, 32);
    }
    if (VIDEO_PROBE->end_generation == g_video_generation && g_video_ended_generation != g_video_generation &&
        VIDEO_PROBE->frame_read == VIDEO_PROBE->frame_write) {
        g_video_ended_generation = g_video_generation;
        g_video_input_ready = 0;
        add_reply(g_video_format == N70VP_REALVIDEO ? RV_VIDEO_ENDED : VIDEO_ENDED, 0, 0, g_video_node);
        schedule_exchange();
        logf("video trace: %u pictures reached end of stream", g_video_frames);
    }
    at(66u, EV_VIDEO, 0);
}

static void boot_ack(void)
{
    if (!g_d.running)
        return;
    if (rd16(BRIDGE_CONTROL + 2u) == 0xFFFFu) {
        wr16(BRIDGE_CONTROL + 2u, 0);
        wr16(MPU_TO_DSP_MESSAGES, 1);
        g_d.bridge_ready = 1;
        logf("dsp: boot ack");
    }
}

static void reset_write(uint32_t v);

// ARM_RSTCT1 as the core's IH1 page holds it (dev_poll on every monitor tick): only changes of bit 2 act
void dsp_reset_line(uint32_t v)
{
    reset_write(v);
}

static void reset_write(uint32_t v)
{
    uint32_t run = v & 4u ? 1u : 0u;

    if (run == g_d.running)
        return;
    g_d.running = run;
    g_d.nev = 0;                    // this drops the codec and tone polls: clear them, or they are never scheduled again
    codec_stop();
    g_c.polling = 0;
    g_t.active = g_t.held = g_t.polling = 0;
    g_d.notification = 0;
    g_d.bridge_ready = 0;
    g_d.nreply = 0;
    g_d.nend = 0;
    g_d.playing = 0;
    g_d.created = 0;
    video_stop();
    g_video_last_uid = 0;
    {
        uint32_t i;
        for (i = 0; i < NODES; i++)
            g_d.node[i].used = 0;
    }
    logt("dsp: reset %s", run ? "released" : "asserted");
    if (run)
        at(BOOT_DELAY, EV_BOOT, 0);
}

// ---------------------------------------------------------------- model interface

void dsp_reset(void)
{
    uint8_t *p = (uint8_t *)&g_d;
    uint32_t i;

    for (i = 0; i < sizeof g_d; i++)
        p[i] = 0;
    g_d.next_rate = STREAM_RATE;
    g_d.next_chans = 1;
    g_d.stream_ready = STREAM_CHANNELS;
    g_media_volume = MEDIA_VOLUME_FULL;
    g_a.rate = 0;
    g_a.on = 0;
    g_c.active = g_c.polling = 0;
    video_stop();
}

void dsp_tick(uint32_t n)
{
    uint32_t i, k = 0, nd = 0, kind[EVN], a[EVN];

    g_d.now += n;
    for (i = 0; i < g_d.nev; i++) {
        if ((int32_t)(g_d.ev[i].t - g_d.now) <= 0) {
            kind[nd] = g_d.ev[i].kind;
            a[nd++] = g_d.ev[i].a;
        } else {
            g_d.ev[k++] = g_d.ev[i];
        }
    }
    g_d.nev = k;
    for (i = 0; i < nd; i++) {
        switch (kind[i]) {
        case EV_EXCHANGE: exchange(); break;
        case EV_BOOT: boot_ack(); break;
        case EV_REARM: g_d.stream_ready = STREAM_CHANNELS; schedule_exchange(); break;
        case EV_CODEC: codec_poll(); break;
        case EV_VIDEO: video_poll(); break;
        case EV_TONE: tone_poll(); break;
        case EV_ENDED:
            if (find(a[i])) {
                add_reply(PCM_ENDED, 0, 0, a[i]);
                schedule_exchange();
            }
            break;
        }
    }
}

uint64_t dsp_next(void)
{
    uint32_t i, best = 0xFFFFFFFFu, d;

    for (i = 0; i < g_d.nev; i++) {
        d = (int32_t)(g_d.ev[i].t - g_d.now) > 0 ? g_d.ev[i].t - g_d.now : 1u;
        if (d < best)
            best = d;
    }
    return g_d.nev ? best : ~0ull;
}

void dsp_levels(uint32_t *m)
{
    if (g_d.notification)
        m[0] |= 1u << DSP_IRQ;
}

// RSTCT1, SYSST and the mailbox; *hit = 0 leaves the access to the generic register store
uint32_t dsp_read(uint32_t pa, unsigned size, int *hit)
{
    uint32_t v;

    (void)size;
    *hit = 1;
    if (pa == DSP_SYSST)
        return g_d.sysst | 0x40u;               // IDLE_DSP: the fake DSP is always idle
    if (pa - DSP_MAILBOX < 0x100u) {
        switch (pa - DSP_MAILBOX) {
        case 0x0C:
            v = g_d.notification;
            g_d.notification = 0;
            return v;
        case 0x1C:
            return g_d.notification ? 1u : 0u;
        case 0x08:
        case 0x18:
            return 0;
        }
    }
    *hit = 0;
    return 0;
}

void dsp_write(uint32_t pa, unsigned size, uint32_t v)
{
    (void)size;
    if (pa == DSP_RSTCT1)
        reset_write(v);
    else if (pa == DSP_SYSST)
        g_d.sysst = v;
    else if (pa == DSP_MAILBOX + 4u && v == COPY_NOTIFICATION)
        schedule_exchange();
}
