// SPDX-License-Identifier: GPL-3.0-or-later
// Decodes a whole compressed sound file to 24 kHz PCM with FFmpeg.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libswresample/swresample.h>
#include "n70_media_pcm.h"
#include "n70_wav.h"

// A short source can still expand considerably (e.g. low-rate AMR). Bound
// decoded memory, work and channels before taking ownership of a guest Player.
enum { MAX_FRAMES = N70_PCM_RATE * 60, IO_BYTES = 4096 };
struct input {
    const uint8_t *bytes;
    int64_t size, offset;
};

static int input_read(void *opaque, uint8_t *out, int requested)
{
    struct input *in = opaque;
    int64_t left = in->size - in->offset;
    if (!left)
        return AVERROR_EOF;
    if (requested > left)
        requested = (int)left;
    memcpy(out, in->bytes + in->offset, (size_t)requested);
    in->offset += requested;
    return requested;
}

static int64_t input_seek(void *opaque, int64_t offset, int mode)
{
    struct input *in = opaque;
    if (mode == AVSEEK_SIZE)
        return in->size;
    int64_t base;
    switch (mode & ~AVSEEK_FORCE) {
    case SEEK_SET: base = 0; break;
    case SEEK_CUR: base = in->offset; break;
    case SEEK_END: base = in->size; break;
    default: return AVERROR(EINVAL);
    }
    if (offset < -base || offset > in->size - base)
        return AVERROR(EINVAL);
    return in->offset = base + offset;
}

static int reject_external(AVFormatContext *f, AVIOContext **io, const char *path,
                           int flags, AVDictionary **options)
{
    (void)f; (void)io; (void)path; (void)flags; (void)options;
    return AVERROR(EACCES);
}

struct decode {
    SwrContext *resampler;
    struct n70_media_pcm pcm;
    uint32_t capacity;
    unsigned rate;
    enum AVSampleFormat format;
    AVChannelLayout layout;
};

static int convert(struct decode *d, const AVFrame *frame)
{
    if (!d->resampler) {
        if (!frame || frame->sample_rate < 4000 || frame->sample_rate > 96000 ||
            frame->ch_layout.nb_channels < 1 || frame->ch_layout.nb_channels > 2)
            return 0;
        d->rate = (unsigned)frame->sample_rate;
        d->format = frame->format;
        if (av_channel_layout_copy(&d->layout, &frame->ch_layout) < 0)
            return 0;
        d->pcm.channels = (unsigned)d->layout.nb_channels;
        AVChannelLayout target;
        av_channel_layout_default(&target, (int)d->pcm.channels);
        if (swr_alloc_set_opts2(&d->resampler, &target, AV_SAMPLE_FMT_S16, N70_PCM_RATE,
                               &d->layout, d->format, (int)d->rate, 0, NULL) < 0 ||
            swr_init(d->resampler) < 0)
            return 0;
    } else if (frame && (frame->sample_rate != (int)d->rate ||
                        frame->format != d->format ||
                        av_channel_layout_compare(&d->layout, &frame->ch_layout) != 0)) {
        return 0;
    }

    int bound = swr_get_out_samples(d->resampler, frame ? frame->nb_samples : 0);
    if (bound < 0 || (uint32_t)bound > MAX_FRAMES - d->pcm.frames)
        return 0;
    uint32_t needed = d->pcm.frames + (uint32_t)bound;
    if (needed > d->capacity) {
        uint32_t next = d->capacity ? d->capacity * 2u : 2048u;
        if (next < needed)
            next = needed;
        if (next > MAX_FRAMES)
            next = MAX_FRAMES;
        int16_t *samples = realloc(d->pcm.samples, next * d->pcm.channels * sizeof *samples);
        if (!samples)
            return 0;
        d->pcm.samples = samples;
        d->capacity = next;
    }
    if (!bound)
        return 1;
    uint8_t *out = (uint8_t *)(d->pcm.samples + d->pcm.frames * d->pcm.channels);
    int converted = swr_convert(d->resampler, &out, bound,
                                frame ? (const uint8_t **)frame->extended_data : NULL,
                                frame ? frame->nb_samples : 0);
    if (converted < 0)
        return 0;
    d->pcm.frames += (uint32_t)converted;
    return 1;
}

static int drain(AVCodecContext *codec, AVFrame *frame, struct decode *d)
{
    int rc;
    while ((rc = avcodec_receive_frame(codec, frame)) >= 0) {
        int ok = convert(d, frame);
        av_frame_unref(frame);
        if (!ok)
            return 0;
    }
    return rc == AVERROR(EAGAIN) || rc == AVERROR_EOF;
}

int n70_media_decode(struct n70_media_pcm *out, const uint8_t *data, uint32_t size)
{
    struct input input = {data, size, 0};
    struct decode d = {0};
    AVFormatContext *format = avformat_alloc_context();
    AVCodecContext *decoder = NULL;
    AVPacket *packet = NULL;
    AVFrame *frame = NULL;
    AVIOContext *io = NULL;
    uint8_t *buffer = av_malloc(IO_BYTES);
    int ok = 0;
    if (!format || !buffer)
        goto cleanup;
    io = avio_alloc_context(buffer, IO_BYTES, 0, &input, input_read, NULL, input_seek);
    if (!io)
        goto cleanup;
    buffer = NULL;  // avio may allocate a replacement buffer
    format->pb = io;
    format->flags |= AVFMT_FLAG_CUSTOM_IO;
    format->io_open = reject_external;
    format->probesize = size;
    format->max_streams = 2;
    if (avformat_open_input(&format, NULL, NULL, NULL) < 0)
        goto cleanup;

    // Only a single audio track can be managed as a Java sound player.
    if (format->nb_streams != 1)
        goto cleanup;
    AVCodecParameters *par = format->streams[0]->codecpar;
    // The WAV demuxer reads RIFX headers in big endian, but still assigns
    // the little-endian RIFF PCM codec IDs to their payload.
    if (size >= 12 && !memcmp(data, "RIFX", 4)) {
        switch (par->codec_id) {
        case AV_CODEC_ID_PCM_S16LE: par->codec_id = AV_CODEC_ID_PCM_S16BE; break;
        case AV_CODEC_ID_PCM_S24LE: par->codec_id = AV_CODEC_ID_PCM_S24BE; break;
        case AV_CODEC_ID_PCM_S32LE: par->codec_id = AV_CODEC_ID_PCM_S32BE; break;
        case AV_CODEC_ID_PCM_U8:
        case AV_CODEC_ID_PCM_ALAW:
        case AV_CODEC_ID_PCM_MULAW: break;
        default: goto cleanup;
        }
    }
    const AVCodec *codec = avcodec_find_decoder(par->codec_id);
    if (!codec || par->codec_type != AVMEDIA_TYPE_AUDIO)
        goto cleanup;
    decoder = avcodec_alloc_context3(codec);
    packet = av_packet_alloc();
    frame = av_frame_alloc();
    if (!decoder || !packet || !frame || avcodec_parameters_to_context(decoder, par) < 0)
        goto cleanup;
    decoder->err_recognition = AV_EF_EXPLODE;
    decoder->thread_count = 1;
    if (avcodec_open2(decoder, codec, NULL) < 0)
        goto cleanup;

    int rc;
    while ((rc = av_read_frame(format, packet)) >= 0) {
        int sent = packet->flags & AV_PKT_FLAG_CORRUPT ? AVERROR_INVALIDDATA :
                   avcodec_send_packet(decoder, packet);
        av_packet_unref(packet);
        if (sent < 0 || !drain(decoder, frame, &d))
            goto cleanup;
    }
    if (rc != AVERROR_EOF || avcodec_send_packet(decoder, NULL) < 0 ||
        !drain(decoder, frame, &d) || !convert(&d, NULL) || !d.pcm.frames)
        goto cleanup;
    *out = d.pcm;
    d.pcm.samples = NULL;
    ok = 1;

cleanup:
    free(d.pcm.samples);
    av_channel_layout_uninit(&d.layout);
    swr_free(&d.resampler);
    av_frame_free(&frame);
    av_packet_free(&packet);
    avcodec_free_context(&decoder);
    avformat_close_input(&format);
    if (io)
        av_freep(&io->buffer);
    avio_context_free(&io);
    av_free(buffer);
    return ok;
}
