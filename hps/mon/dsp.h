// SPDX-License-Identifier: GPL-3.0-or-later
// The stand-in for the phone's DSP: the bridge its driver talks to (dsp.c), and what runs behind it.
#ifndef N70_DSP_H
#define N70_DSP_H

#include <stdint.h>

#define DSP_MAILBOX 0xFFFCF000u
#define DSP_IRQ     10u                     // IH1: DSP to MPU mailbox 1

// ---- dsp.c, for the rest of the monitor
void dsp_reset(void);
void dsp_tick(uint32_t n);
uint64_t dsp_next(void);
void dsp_levels(uint32_t *m);
uint32_t dsp_read(uint32_t pa, int *hit);
void dsp_write(uint32_t pa, uint32_t v);
void dsp_run(uint32_t run);              // 1: released from reset, 0: held in it; only changes act

// ---- dsp.c, for what runs behind it
struct node {                               // a program the phone started on the DSP
    uint32_t handle, entry, kind, rate, chans, used, started;
    uint32_t codec, input_channel, movie_audio, video;
    uint32_t width, height, samples, regions, bits;
};
enum { EV_EXCHANGE, EV_BOOT, EV_REARM, EV_ENDED, EV_CODEC, EV_VIDEO, EV_TONE };
#define MPEG_RATES  12u
extern const uint32_t g_mpeg_rates[MPEG_RATES];     // by MPEG-4's sampling frequency index
extern uint32_t g_dsp_now;                  // 32 kHz ticks
int dsp_at(uint32_t delay, uint32_t kind, uint32_t a);  // an event in delay ticks; 1 if queued
void dsp_exchange_soon(void);               // look at the bridge again
void dsp_reply(uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t node);
void dsp_streams_ready(void);               // the phone may send its next stream buffer
int dsp_channel_open(uint32_t mask);        // the phone has been asked for data on one of these channels
int dsp_node_alive(uint32_t handle);
uint32_t dsp_input(uint32_t word);          // a 16-bit word of the transfer from the phone
const uint8_t *dsp_input_bytes(uint32_t word, uint32_t bytes);      // 0 if out of range

// ---- audio.c: sound to the core
void aud_reset(void);
void aud_media_volume(uint32_t level);      // native media, 0 (mute) to 10 (full)
int aud_running(void);
int aud_streaming(void);                    // a stream has played within the last 30 ms
uint32_t aud_queued(void);                  // bytes still to play
uint32_t aud_wait(uint32_t keep, uint32_t rate, uint32_t chans);
uint32_t aud_stream(uint32_t rate, uint32_t chans, uint32_t last, const uint8_t *s, uint32_t n);
void aud_decoded(uint32_t rate, uint32_t chans, uint32_t last, const uint8_t *s, uint32_t n);
void aud_finish(void);
void aud_stop(void);
void aud_tone_start(void);
void aud_tone_fill(void);
void aud_position_start(uint32_t id, uint32_t chans);
uint32_t aud_position(uint32_t id);

// ---- tone.c
#define TONE_VOLUME 7u                      // a tune's normal volume, of 15
struct tone_seg { uint16_t f1, f2; uint32_t ms; uint8_t volume; };
uint32_t tone_note(uint32_t s);             // Hz
uint32_t tone_play(const uint8_t *p, uint32_t n, uint32_t level, uint32_t key);     // ms
void tone_stop(void);
void tone_reset(void);
void tone_poll(void);
int tone_active(void);
int32_t tone_next(uint32_t rate);

// ---- ringtone.c
int is_ringtone(const uint8_t *p, uint32_t n);
uint32_t ringtone_load(const uint8_t *p, uint32_t n, struct tone_seg *seg, uint32_t max);

// ---- codec.c
uint32_t codec_of(uint32_t kind);
void codec_input(const struct node *n, uint32_t words);
int codec_wants_more(void);
void codec_drop(uint32_t node);
void codec_reset(void);
void codec_poll(void);

// ---- video.c
void video_reset(void);
void video_start(const struct node *n);
void video_drop(uint32_t node);
int video_running(void);
int video_message(uint32_t format, uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t *out);
int video_sync_message(uint32_t cmd, uint32_t a1, uint32_t a2, uint32_t *out);
uint32_t video_channel(void);
uint32_t video_wants(void);
int video_input(uint32_t words);
void video_poll(void);

#endif
