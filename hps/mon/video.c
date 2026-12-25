// SPDX-License-Identifier: GPL-3.0-or-later
// Video, decoded by dec/n70vid.c on the Linux side (common/n70_video.h). One player's decoder node at a time: its
// packets go out, its pictures go to the panel when the phone's sync clock reaches their time.
// Its transfer channel is kept apart from the sound's, so a busy video decoder can't hold up the sound.
#include "mon.h"
#include "dev.h"
#include "dsp.h"
#include "../common/n70_video.h"

#define POLL        66u         // 32 kHz ticks between looks at the decoder (2 ms)
#define BUS         ((volatile struct n70_video_bus *)MON_VA_OF(N70VP_BASE))

// messages to the clock the pictures and the sound share (SYNCCLOCK)
enum { CLOCK_RESET = 1, CLOCK_RUN = 2, CLOCK_SET = 3, CLOCK_GET = 4, CLOCK_PAUSE = 5, CLOCK_REGISTER = 6,
       CLOCK_NEW_UID = 7 };
// messages to both decoders
enum { MSG_SETTERS = 0x100, MSG_ORIGIN = 0x104, MSG_RECT = 0x105, MSG_SETTERS_END = 0x107 };
// messages to one of them
enum { MP4_POSITION = 1, MP4_RUN = 2, MP4_SUSPEND = 3, MP4_STOP = 4, MP4_DISPLAY_MODE = 5, MP4_ROTATION = 6,
       MP4_CLEAR_FLAGS = 7, MP4_FLUSH = 8, MP4_SETTER_C = 0xC, MP4_SOURCE_SIZE = 0xE, MP4_ENDED = 0x1B,
       MP4_PRIME = 0x1F };
enum { RV_RUN = 3, RV_ENDED = 4, RV_SUSPEND = 5, RV_SETTERS = 6, RV_STOP = 8, RV_POSITION = 9, RV_ROTATION = 0xC,
       RV_SOURCE_SIZE = 0x12, RV_SETTERS_END = 0x21 };

struct commands { uint32_t position, run, suspend, stop, rotation, source_size; };
static const struct commands g_mp4 = { MP4_POSITION, MP4_RUN, MP4_SUSPEND, MP4_STOP, MP4_ROTATION, MP4_SOURCE_SIZE };
static const struct commands g_rv = { RV_POSITION, RV_RUN, RV_SUSPEND, RV_STOP, RV_ROTATION, RV_SOURCE_SIZE };

static struct {
    uint32_t node, channel, format;
    uint32_t running;                   // the player takes packets
    uint32_t discard;                   // drop what still comes in after a stop or flush
    uint32_t x, y, w, h, rotation;
    uint32_t generation, ended_generation, frames;
    uint32_t polling;                   // a look at the decoder is queued
} g_v;
static struct { uint32_t running, ms, start, last_uid; } g_clock;

static void bus_clean(void)
{
    range_clean((uint32_t)BUS, 32);
}

static uint32_t clock_ms(void)
{
    uint32_t elapsed = g_clock.running ? g_dsp_now - g_clock.start : 0;

    return g_clock.ms + (uint32_t)(((uint64_t)elapsed * 1000u) >> 15);
}

int video_running(void)
{
    return g_v.node != 0;
}

static void video_stop(void)
{
    BUS->magic = 0;
    bus_clean();
    g_v.running = g_v.node = g_clock.running = 0;
}

void video_drop(uint32_t node)
{
    if (node == g_v.node)
        video_stop();
}

void video_reset(void)
{
    video_stop();
    g_v.polling = 0;
    g_clock.last_uid = 0;
}

static void poll_later(void)
{
    if (!g_v.polling)
        g_v.polling = dsp_at(POLL, EV_VIDEO, 0);
}

// a new generation: the decoder forgets what it has, and all of the movie before if new_decoder
static void restart(int new_decoder)
{
    g_v.discard = 1;
    range_clean_drop((uint32_t)&BUS->frame_write, 32);
    g_v.generation = BUS->generation + 1u;
    if (!g_v.generation)
        g_v.generation = 1u;
    if (new_decoder) {
        BUS->decoder_session = g_v.generation;
        range_clean((uint32_t)&BUS->source_width, 32);
    }
    BUS->generation = g_v.generation;
    BUS->input_bytes = 0;
    BUS->frame_read = BUS->frame_write;
    BUS->width = g_v.w;
    BUS->height = g_v.h;
    BUS->format = g_v.format;
    BUS->rotation = g_v.rotation;
    BUS->magic = N70VP_MAGIC;
    bus_clean();
    range_clean((uint32_t)&BUS->frame_read, 32);
}

void video_start(const struct node *n)
{
    poll_later();
    g_v.node = n->handle;
    g_v.channel = n->input_channel;
    g_v.format = n->video;
    g_v.x = g_v.y = g_v.w = g_v.h = g_v.rotation = 0;
    BUS->source_width = n->width;
    BUS->source_height = n->height;
    range_clean((uint32_t)&BUS->source_width, 32);
    restart(1);
    g_v.frames = 0;
    mlog("video: node %x at %x, codec %u, channel %u", n->handle, n->entry, n->video, g_v.channel);
}

// ---- the phone's messages: 1 if out (the message itself so far) is the reply

int video_sync_message(uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t *out)
{
    switch (cmd) {
    case CLOCK_NEW_UID:
        out[1] = ++g_clock.last_uid;
        return 1;
    case CLOCK_REGISTER:
        if (!a1 || a1 > g_clock.last_uid)
            return 0;
        out[1] = 0;
        return 1;
    case CLOCK_GET:
        out[2] = clock_ms();
        return 1;
    case CLOCK_RESET:
    case CLOCK_PAUSE:
        g_clock.ms = clock_ms();
        g_clock.running = 0;
        out[2] = 0;
        return 1;
    case CLOCK_RUN:
        if (!g_clock.running)
            g_clock.start = g_dsp_now;
        g_clock.running = 1;
        out[2] = 0;
        return 1;
    case CLOCK_SET:
        g_clock.ms = a2;
        g_clock.start = g_dsp_now;
        g_clock.running = 0;
        return 1;
    }
    return 0;
}

// startup operations and setters without a meaning here, which the decoder answers with the message itself
static int is_acknowledged(int real, uint32_t cmd)
{
    if (cmd >= MSG_SETTERS && cmd <= MSG_SETTERS_END)
        return 1;
    if (real)
        return cmd >= RV_SETTERS && cmd <= RV_SETTERS_END;
    return cmd == MP4_PRIME || cmd == MP4_DISPLAY_MODE || cmd == MP4_ROTATION || cmd == MP4_CLEAR_FLAGS ||
           cmd == MP4_SOURCE_SIZE || cmd == MP4_SETTER_C;
}

int video_message(uint32_t format, uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t *out)
{
    int real = format == N70VP_REALVIDEO, flush = !real && cmd == MP4_FLUSH;
    const struct commands *c = real ? &g_rv : &g_mp4;

    if (cmd == MSG_ORIGIN) {
        g_v.x = a1;
        g_v.y = a2;
    }
    if (cmd == c->rotation && (a1 == 0 || a1 == 90 || a1 == 270)) {
        g_v.rotation = BUS->rotation = a1;
        bus_clean();
    }
    if (cmd == MSG_RECT || cmd == c->source_size) {
        g_v.w = BUS->width = a1;
        g_v.h = BUS->height = a2;
        bus_clean();
    }
    if (cmd == c->position) {
        if (a1 >= PL_FB_W || a2 >= PL_FB_H) {
            out[1] = out[2] = 0xFFFFFFFFu;
        } else {
            g_v.x = a1;
            g_v.y = a2;
        }
        return 1;
    }
    if (cmd == c->run) {
        g_v.running = 1;
        g_v.discard = 0;
        poll_later();                   // a full event queue may have dropped the last one
        return 1;
    }
    if (cmd == c->suspend) {
        g_v.running = 0;
        return 1;
    }
    if (cmd == c->stop || flush) {
        g_v.running = 0;
        restart(!flush);
        return 1;
    }
    return is_acknowledged(real, cmd);
}

// ---- packets

// the decoder has taken the last packet
static int bus_free(void)
{
    range_clean_drop((uint32_t)&BUS->input_read, 32);
    return BUS->input_write == BUS->input_read;
}

// the channel kept for the player, as a mask
uint32_t video_channel(void)
{
    return g_v.node ? 1u << g_v.channel : 0u;
}

// the same if the player should send its next packet
uint32_t video_wants(void)
{
    return g_v.running && bus_free() ? 1u << g_v.channel : 0u;
}

// a packet of words has come in; 0: the decoder isn't done with the last one, try again
int video_input(uint32_t words)
{
    uint32_t i;

    if (!words)
        g_v.running = 0;
    if (!words || g_v.discard)
        return 1;
    if (!bus_free())
        return 0;
    if (words > N70VP_PACKET_WORDS * 2u)
        return 1;
    for (i = 0; i < words; i += 2u)
        BUS->input[i / 2u] = dsp_input(i) | (i + 1u < words ? dsp_input(i + 1u) << 16 : 0u);
    range_clean((uint32_t)BUS->input, words * 2u);
    BUS->input_bytes = words * 2u;
    BUS->input_write++;
    bus_clean();
    return 1;
}

// ---- pictures

static void show_picture(void)
{
    uint32_t w = BUS->frame_w, h = BUS->frame_h;

    if (BUS->frame_generation == g_v.generation && w && h && w <= N70VP_WIDTH && h <= N70VP_HEIGHT) {
        range_clean_drop((uint32_t)BUS->frame, w * h * 4u);
        if (g_core.on)
            lcd_panel_put(g_v.x, g_v.y, w, h, BUS->frame);
        if (++g_v.frames == 1 || g_v.frames % 30 == 0)
            mlog("video: picture %u at %u ms", g_v.frames, BUS->pts);
    }
    BUS->frame_read = BUS->frame_write;
    range_clean((uint32_t)&BUS->frame_read, 32);
}

void video_poll(void)
{
    g_v.polling = 0;
    if (!g_v.node)
        return;
    poll_later();                       // first: it takes the place in the event queue this one had
    if (g_v.running && !dsp_channel_open(1u << g_v.channel) && bus_free())
        dsp_exchange_soon();
    range_clean_drop((uint32_t)&BUS->frame_write, 32);
    if (BUS->frame_read != BUS->frame_write &&
        (BUS->frame_generation != g_v.generation || BUS->pts <= clock_ms()))
        show_picture();
    if (BUS->end_generation == g_v.generation && g_v.ended_generation != g_v.generation &&
        BUS->frame_read == BUS->frame_write) {
        g_v.ended_generation = g_v.generation;
        g_v.running = 0;
        dsp_reply(g_v.format == N70VP_REALVIDEO ? RV_ENDED : MP4_ENDED, 0, 0, g_v.node);
        dsp_exchange_soon();
        mlog("video: ended after %u pictures", g_v.frames);
    }
}
