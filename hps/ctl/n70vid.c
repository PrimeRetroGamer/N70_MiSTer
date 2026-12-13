// SPDX-License-Identifier: GPL-3.0-or-later
/* Decode complete pictures assembled from the phone's fragmented DSP input. */
#define _POSIX_C_SOURCE 200809L
#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <libavcodec/avcodec.h>
#include <libavutil/intreadwrite.h>
#include "../common/n70_video.h"
#include "../common/n70_status.h"

static volatile struct n70_video_bus *g_bus;
static uint32_t g_generation;

static void idle(long ns)
{
    const struct timespec delay = {0, ns};

    nanosleep(&delay, NULL);
}

static unsigned component(int value)
{
    return value < 0 ? 0u : (value > 255 ? 255u : (unsigned)value);
}

static void publish(const AVFrame *frame)
{
    while (g_bus->frame_write != g_bus->frame_read) {
        if (g_bus->generation != g_generation || g_bus->magic != N70VP_MAGIC)
            return;
        idle(1000000);
    }
    unsigned width = g_bus->width;
    unsigned height = g_bus->height;
    unsigned rotation = g_bus->rotation;
    if (!width || !height || width > N70VP_WIDTH || height > N70VP_HEIGHT ||
        (frame->format != AV_PIX_FMT_YUV420P && frame->format != AV_PIX_FMT_YUVJ420P) ||
        frame->pts == AV_NOPTS_VALUE)
        return;

    unsigned columns[N70VP_WIDTH], rows[N70VP_HEIGHT];
    for (unsigned x = 0; x < width; ++x) {
        if (rotation == 90u)
            columns[x] = (width - 1u - x) * (unsigned)frame->height / width;
        else if (rotation == 270u)
            columns[x] = x * (unsigned)frame->height / width;
        else
            columns[x] = x * (unsigned)frame->width / width;
    }
    for (unsigned y = 0; y < height; ++y) {
        if (rotation == 90u)
            rows[y] = y * (unsigned)frame->width / height;
        else if (rotation == 270u)
            rows[y] = (height - 1u - y) * (unsigned)frame->width / height;
        else
            rows[y] = y * (unsigned)frame->height / height;
    }
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            unsigned sx = rotation ? rows[y] : columns[x];
            unsigned sy = rotation ? columns[x] : rows[y];
            const uint8_t *luma = frame->data[0] + sy * frame->linesize[0];
            const uint8_t *u = frame->data[1] + (sy / 2) * frame->linesize[1];
            const uint8_t *v = frame->data[2] + (sy / 2) * frame->linesize[2];
            int l = 298 * ((int)luma[sx] - 16);
            int cb = (int)u[sx / 2] - 128;
            int cr = (int)v[sx / 2] - 128;
            uint32_t red = component((l + 409 * cr + 128) >> 8);
            uint32_t green = component((l - 100 * cb - 208 * cr + 128) >> 8);
            uint32_t blue = component((l + 516 * cb + 128) >> 8);

            g_bus->frame[y * width + x] = red << 16 | green << 8 | blue;
        }
    }
    g_bus->frame_generation = g_generation;
    g_bus->pts = (uint32_t)frame->pts;
    g_bus->frame_w = width;
    g_bus->frame_h = height;
    __sync_synchronize();
    ++g_bus->frame_write;
}

static enum AVCodecID detect_format(const uint8_t *picture, unsigned size)
{
    if (size < 4 || picture[0] || picture[1])
        return AV_CODEC_ID_NONE;
    if (picture[2] == 1u)
        return AV_CODEC_ID_MPEG4;
    if ((picture[2] & 0xfcu) == 0x80u)
        return AV_CODEC_ID_H263;
    return AV_CODEC_ID_NONE;
}

static int real_packet(const uint8_t *data, unsigned length, AVPacket *packet)
{
    enum { HEADER = 10, SLICE = 4 };

    if (length < HEADER)
        return 0;
    unsigned slices = AV_RL16(data + 8);
    unsigned header = HEADER + slices * SLICE;
    if (!slices || slices > 256u || header >= length)
        return 0;
    unsigned payload = length - header;
    unsigned offset = 1u + 8u * slices;
    if (av_new_packet(packet, offset + payload) < 0)
        return -1;

    packet->pts = (uint32_t)AV_RL16(data + 4) << 16 | AV_RL16(data + 6);
    packet->data[0] = (uint8_t)(slices - 1u);
    for (unsigned i = 0; i < slices; ++i) {
        AV_WL32(packet->data + 1u + 8u * i, AV_RL16(data + HEADER + SLICE * i));
        AV_WL32(packet->data + 5u + 8u * i, AV_RL16(data + HEADER + SLICE * i + 2u));
    }
    for (unsigned i = 0; i < payload; ++i)
        packet->data[offset + i] = data[header + ((i ^ 1u) < payload ? (i ^ 1u) : i)];   // swap bytes in pairs; an odd last byte stays
    return 1;
}

static AVCodecContext *open_real(void)
{
    AVCodecContext *context = avcodec_alloc_context3(avcodec_find_decoder(AV_CODEC_ID_RV30));
    unsigned width = g_bus->source_width, height = g_bus->source_height;

    if (!context || !width || !height || width > 352u || height > 288u)
        goto failed;
    context->width = context->coded_width = width;
    context->height = context->coded_height = height;
    context->extradata_size = 10;
    context->extradata = av_mallocz(context->extradata_size + AV_INPUT_BUFFER_PADDING_SIZE);
    if (!context->extradata)
        goto failed;
    // One resample size, equal to the node's coded size.
    context->extradata[1] = 1;
    context->extradata[8] = width / 4u;
    context->extradata[9] = height / 4u;
    if (avcodec_open2(context, NULL, NULL) >= 0)
        return context;
failed:
    avcodec_free_context(&context);
    return NULL;
}

static void drain(AVCodecContext *decoder, AVFrame *frame)
{
    if (decoder && avcodec_send_packet(decoder, NULL) >= 0) {
        while (avcodec_receive_frame(decoder, frame) >= 0) {
            publish(frame);
            av_frame_unref(frame);
        }
    }
    if (g_bus->magic == N70VP_MAGIC && g_bus->generation == g_generation) {
        __sync_synchronize();
        g_bus->end_generation = g_generation;
    }
}

int main(void)
{
    enum { HEADER = 16, MAX_PACKET = 1 << 19 };
    AVCodecContext *decoder = NULL;
    AVFrame *frame = av_frame_alloc();
    AVPacket *packet = av_packet_alloc();
    static uint8_t picture[MAX_PACKET];
    unsigned bytes = 0, nframe = 0;
    uint32_t decoder_session = 0;
    int lock = open("/tmp/n70vid.lock", O_CREAT | O_RDWR, 0644);
    if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB))
        return 1;
    int fd = open("/dev/mem", O_RDWR | O_SYNC);

    if (fd < 0 || !frame || !packet)
        return 1;
    g_bus = mmap(NULL, sizeof *g_bus, PROT_READ | PROT_WRITE, MAP_SHARED, fd, N70VP_BASE);
    volatile struct n70st *status = mmap(NULL, sizeof *status, PROT_READ, MAP_SHARED, fd, PL_STATUS_BASE);
    close(fd);
    if (g_bus == MAP_FAILED || status == MAP_FAILED)
        return 1;

    unsigned inactive = 0;
    for (;;) {
        if (status->magic != N70ST_MAGIC || status->state != N70ST_STATE_RUN) {
            if (++inactive >= 200u)
                return 0;
            idle(10000000);
            continue;
        }
        inactive = 0;
        if (g_bus->magic != N70VP_MAGIC) {
            if (g_generation) {
                avcodec_free_context(&decoder);
                g_generation = decoder_session = bytes = nframe = 0;
            }
            idle(10000000);
            continue;
        }
        if (g_bus->input_read == g_bus->input_write) {
            idle(1000000);
            continue;
        }
        __sync_synchronize();
        uint32_t input_generation = g_bus->generation;
        uint32_t sequence = g_bus->input_write;
        uint32_t length = g_bus->input_bytes;
        uint32_t format = g_bus->format;
        uint32_t session = g_bus->decoder_session;
        uint32_t input[N70VP_PACKET_WORDS];
        if (length <= sizeof input) {
            for (unsigned i = 0; i < (length + 3u) / 4u; ++i)
                input[i] = g_bus->input[i];
        }
        __sync_synchronize();
        if (g_bus->magic != N70VP_MAGIC || g_bus->generation != input_generation)
            continue;
        g_bus->input_read = sequence;
        if (g_generation != input_generation) {
            g_generation = input_generation;
            bytes = 0;
        }
        if (decoder_session != session) {
            decoder_session = session;
            nframe = 0;
            avcodec_free_context(&decoder);
        }
        if (format == N70VP_REALVIDEO && length && length <= sizeof input) {
            // The RV socket sends a four-word control record for end of input.
            if (length == 8u && input[0] == 1u) {
                drain(decoder, frame);
                fputs("RealVideo input ended\n", stderr);
                continue;
            }
            int rc = real_packet((const uint8_t *)input, length, packet);
            if (rc < 0)
                return 1;
            if (!rc)
                continue;
            if (!decoder) {
                decoder = open_real();
                if (!decoder) {
                    av_packet_unref(packet);
                    continue;
                }
                fprintf(stderr, "decoder rv30 generation %u, %dx%d\n", g_generation, decoder->width, decoder->height);
            }
            rc = avcodec_send_packet(decoder, packet);
            av_packet_unref(packet);
            if (rc < 0)
                continue;
            while (avcodec_receive_frame(decoder, frame) >= 0) {
                publish(frame);
                if (++nframe == 1 || nframe % 30 == 0)
                    fprintf(stderr, "decoded picture %u pts %" PRId64 "\n", nframe, frame->pts);
                av_frame_unref(frame);
            }
            continue;
        }
        if (length < HEADER || length > sizeof input)
            continue;
        unsigned chunk_type = input[0] & 0xffffu;
        unsigned chunk_bytes = input[0] >> 16;
        uint32_t pts = input[1] << 16 | input[1] >> 16;
        if (chunk_type > 2 || chunk_bytes > length - HEADER || chunk_bytes > MAX_PACKET - bytes) {
            bytes = 0;
            continue;
        }
        memcpy(picture + bytes, input + 4, chunk_bytes);
        bytes += chunk_bytes;
        if (chunk_type == 2 && !bytes) {
            drain(decoder, frame);
            continue;
        }
        if (!chunk_type || !bytes)
            continue;
        if (!decoder) {
            enum AVCodecID id = detect_format(picture, bytes);
            if (id == AV_CODEC_ID_NONE) {
                bytes = 0;
                continue;
            }
            const AVCodec *codec = avcodec_find_decoder(id);

            decoder = avcodec_alloc_context3(codec);
            if (!decoder || avcodec_open2(decoder, codec, NULL) < 0)
                return 1;
            fprintf(stderr, "decoder %s generation %u\n", codec->name, g_generation);
        }
        if (av_new_packet(packet, bytes) < 0)
            return 1;
        memcpy(packet->data, picture, bytes);
        packet->pts = pts;
        bytes = 0;
        int rc = avcodec_send_packet(decoder, packet);
        av_packet_unref(packet);
        if (rc < 0)
            continue;
        while (avcodec_receive_frame(decoder, frame) >= 0) {
            publish(frame);
            if (++nframe == 1 || nframe % 30 == 0)
                fprintf(stderr, "decoded picture %u pts %" PRId64 "\n", nframe, frame->pts);
            av_frame_unref(frame);
        }
    }
}
