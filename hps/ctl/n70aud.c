// SPDX-License-Identifier: GPL-3.0-or-later
// n70aud: the decoder half of the N70's compressed audio. The phone hands MP3, AAC (ADTS), AMR-NB and AMR-WB
// to decoder nodes on its DSP; the monitor's fake DSP (mon/dsp.c) passes the bytes on through the input ring
// at PL_CIN_BASE, this process decodes them on Linux (ARM core 0) and writes 16-bit PCM to the output ring at
// PL_COUT_BASE, which the monitor plays like the phone's own PCM streams. n70ctl boot starts it; it ends when
// the monitor stops.
//
// Decoders: minimp3 (CC0), FAAD2 (GPL-2.0-or-later), opencore-amr (Apache-2.0); ctl/build_aud.sh fetches them.
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define MINIMP3_IMPLEMENTATION
#define MINIMP3_ONLY_MP3
#include "minimp3.h"
#include <neaacdec.h>
#include <opencore-amrnb/interf_dec.h>
#include <opencore-amrwb/dec_if.h>
#include <libavcodec/avcodec.h>
#include <libavutil/intreadwrite.h>

#include "../common/n70_platform.h"
#include "../common/n70_status.h"

// ---- the rings: one strongly ordered (O_SYNC) mapping of the MB that holds both; word accesses only ----

static volatile uint8_t *g_mb;      // PL_CIN_BASE & ~0xFFFFF
static volatile struct n70st *g_st;

#define CIN ((volatile struct n70cin *)(g_mb + (PL_CIN_BASE & 0xFFFFFu)))
#define COUT ((volatile struct n70cout *)(g_mb + (PL_COUT_BASE & 0xFFFFFu)))

static void *map(int fd, uint32_t pa)
{
    void *p = mmap(NULL, 0x100000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, pa & ~0xFFFFFu);

    if (p == MAP_FAILED) {
        fprintf(stderr, "n70aud: mmap %08x: %s\n", pa, strerror(errno));
        exit(2);
    }
    return p;
}

static uint32_t in_word(uint32_t pos)
{
    return *(volatile uint32_t *)(g_mb + (PL_CIN_DATA & 0xFFFFFu) + (pos & (PL_CIN_DSIZE - 1u)));
}

// PCM bytes to the output ring (n is even; whole words except perhaps a last halfword, which the next write
// completes: kept in g_half)
static uint32_t g_wr, g_half, g_halfv;

static void out_put(const int16_t *s, uint32_t samples)
{
    volatile uint32_t *d = (volatile uint32_t *)(g_mb + (PL_COUT_DATA & 0xFFFFFu));
    uint32_t i = 0;

    if (g_half && samples) {
        d[((g_wr - 2u) & (PL_COUT_DSIZE - 1u)) >> 2] = g_halfv | (uint32_t)(uint16_t)s[0] << 16;
        g_half = 0;
        i = 1;
    }
    for (; i + 1u < samples; i += 2u) {
        d[(g_wr & (PL_COUT_DSIZE - 1u)) >> 2] = (uint32_t)(uint16_t)s[i] | (uint32_t)(uint16_t)s[i + 1u] << 16;
        g_wr += 4u;
    }
    if (i < samples) {
        g_halfv = (uint16_t)s[i];
        d[(g_wr & (PL_COUT_DSIZE - 1u)) >> 2] = g_halfv;
        g_wr += 4u;
        g_half = 1;
    }
    __sync_synchronize();
    COUT->wr = g_wr - (g_half ? 2u : 0u);
}

static uint32_t out_free(void)
{
    return PL_COUT_DSIZE - 8u - (g_wr - COUT->rd);
}

// ---- decoders ----

#define ACC 65536u
static struct {
    uint32_t gen, codec, rate, chans;
    uint8_t acc[ACC];       // MP3 / AAC: stream bytes not decoded yet
    uint32_t n;
    int end;                // the last packet is in acc (or was decoded)
    mp3dec_t mp3;
    NeAACDecHandle aac;
    int aac_init;
    void *amrnb, *amrwb;
    AVCodecContext *cook;
    AVFrame *cook_frame;
    AVPacket *cook_packet;
} g;

static int16_t g_pcm[MINIMP3_MAX_SAMPLES_PER_FRAME > 4096 ? MINIMP3_MAX_SAMPLES_PER_FRAME : 4096];

static void dec_close(void)
{
    if (g.aac)
        NeAACDecClose(g.aac);
    if (g.amrnb)
        Decoder_Interface_exit(g.amrnb);
    if (g.amrwb)
        D_IF_exit(g.amrwb);
    g.aac = NULL;
    g.amrnb = g.amrwb = NULL;
    g.aac_init = 0;
    avcodec_free_context(&g.cook);
    av_frame_free(&g.cook_frame);
    av_packet_free(&g.cook_packet);
}

static int cook_open(uint32_t config)
{
    uint32_t samples = config & 0x7ffu, bands = (config >> 11) & 0x3fu, bytes = config >> 17;

    if ((samples != 256u && samples != 512u && samples != 1024u) || !bands || bands > 50u || !bytes)
        return -1;
    g.cook = avcodec_alloc_context3(avcodec_find_decoder(AV_CODEC_ID_COOK));
    g.cook_frame = av_frame_alloc();
    g.cook_packet = av_packet_alloc();
    if (!g.cook || !g.cook_frame || !g.cook_packet)
        return -1;
    g.cook->sample_rate = g.rate;
    av_channel_layout_default(&g.cook->ch_layout, 1);
    g.cook->block_align = bytes;
    g.cook->extradata_size = 8;
    g.cook->extradata = av_mallocz(8u + AV_INPUT_BUFFER_PADDING_SIZE);
    if (!g.cook->extradata)
        return -1;
    AV_WB32(g.cook->extradata, 0x01000001u);
    AV_WB16(g.cook->extradata + 4, samples);
    AV_WB16(g.cook->extradata + 6, bands);
    return avcodec_open2(g.cook, NULL, NULL);
}

static void dec_open(uint32_t codec)
{
    dec_close();
    g.codec = codec;
    g.n = 0;
    g.end = 0;
    g.rate = CIN->rate;
    g.chans = CIN->chans ? CIN->chans : 1u;
    if (codec == N70COD_MP3)
        mp3dec_init(&g.mp3);
    if (codec == N70COD_AAC) {
        NeAACDecConfigurationPtr c;

        g.aac = NeAACDecOpen();
        if (g.aac) {
            c = NeAACDecGetCurrentConfiguration(g.aac);
            c->outputFormat = FAAD_FMT_16BIT;
            c->downMatrix = 1;    // the FPGA output has at most two channels
            if (!NeAACDecSetConfiguration(g.aac, c))
                dec_close();
        }
    }
    if (codec == N70COD_AMRNB) {
        g.amrnb = Decoder_Interface_init();
        g.rate = 8000;
        g.chans = 1;
    }
    if (codec == N70COD_AMRWB) {
        g.amrwb = D_IF_init();
        g.rate = 16000;
        g.chans = 1;
    }
    if (codec == N70COD_COOK && cook_open(CIN->codec_config) < 0)
        dec_close();
}

static void set_format(uint32_t rate, uint32_t chans)
{
    if (rate && chans && (rate != COUT->rate || chans != COUT->chans)) {
        COUT->rate = rate;
        COUT->chans = chans;
        __sync_synchronize();
    }
}

static int dec_cook(void)
{
    if (!g.cook) {
        COUT->errors += g.n != 0;
        g.n = 0;
        return 0;
    }
    uint32_t bytes = g.cook->block_align;
    if (g.n < bytes) {
        if (g.end)
            g.n = 0;
        return 0;
    }
    if (av_new_packet(g.cook_packet, bytes) < 0)
        return 0;
    memcpy(g.cook_packet->data, g.acc, bytes);
    memmove(g.acc, g.acc + bytes, g.n - bytes);
    g.n -= bytes;
    int rc = avcodec_send_packet(g.cook, g.cook_packet);
    av_packet_unref(g.cook_packet);
    if (rc < 0) {
        COUT->errors++;
        return 1;
    }
    while ((rc = avcodec_receive_frame(g.cook, g.cook_frame)) >= 0) {
        const float *source = (const float *)g.cook_frame->data[0];
        int samples = g.cook_frame->nb_samples;

        if (g.cook_frame->format == AV_SAMPLE_FMT_FLTP && samples <= (int)(sizeof g_pcm / sizeof g_pcm[0])) {
            for (int i = 0; i < samples; ++i) {
                float v = source[i] * 32768.0f;
                g_pcm[i] = v < -32768.0f ? -32768 : v > 32767.0f ? 32767 : (int16_t)v;
            }
            set_format(g.rate, 1);
            out_put(g_pcm, samples);
        }
        av_frame_unref(g.cook_frame);
    }
    COUT->errors += rc != AVERROR(EAGAIN) && rc != AVERROR_EOF;
    return 1;
}

// decode what acc holds; returns 0 when it needs more bytes (or the output ring is full)
static int dec_stream(void)
{
    if (out_free() < 2u * 2048u * 2u * 2u)
        return 0;
    if (g.codec == N70COD_COOK)
        return dec_cook();
    if (g.codec == N70COD_MP3) {
        mp3dec_frame_info_t fi;
        int s;

        if (!g.n || (g.n < 4096u && !g.end))
            return 0;
        s = mp3dec_decode_frame(&g.mp3, g.acc, (int)g.n, g_pcm, &fi);
        if (!fi.frame_bytes) {
            if (g.end)
                g.n = 0;        // nothing decodable is left
            return 0;
        }
        memmove(g.acc, g.acc + fi.frame_bytes, g.n - (uint32_t)fi.frame_bytes);
        g.n -= (uint32_t)fi.frame_bytes;
        if (s > 0) {
            set_format((uint32_t)fi.hz, (uint32_t)fi.channels);
            out_put(g_pcm, (uint32_t)(s * fi.channels));
        }
        return 1;
    }
    if (g.codec == N70COD_AAC) {
        NeAACDecFrameInfo fi;
        void *s;

        if (!g.n || (g.n < 2u * 768u * 2u && !g.end))
            return 0;
        if (!g.aac) {
            COUT->errors++;
            g.n = 0;
            return 0;
        }
        if (!g.aac_init) {
            unsigned long rate;
            unsigned char ch;
            long k = NeAACDecInit(g.aac, g.acc, g.n, &rate, &ch);

            if (k < 0 || (unsigned long)k > g.n) {
                COUT->errors++;
                g.n = 0;
                return 0;
            }
            memmove(g.acc, g.acc + k, g.n - (uint32_t)k);
            g.n -= (uint32_t)k;
            g.aac_init = 1;
            return 1;
        }
        s = NeAACDecDecode(g.aac, &fi, g.acc, g.n);
        // A word-aligned DSP packet can leave one pad byte inside the ADTS
        // frame after FAAD has decoded its single raw data block.
        if (!fi.error && fi.bytesconsumed && g.n >= 7u && g.acc[0] == 0xffu &&
            (g.acc[1] & 0xf6u) == 0xf0u && !(g.acc[6] & 3u)) {
            uint32_t frame_bytes = (g.acc[3] & 3u) << 11 | (uint32_t)g.acc[4] << 3 | g.acc[5] >> 5;
            if (frame_bytes == fi.bytesconsumed + 1u && frame_bytes <= g.n)
                fi.bytesconsumed = frame_bytes;
        }
        if (fi.bytesconsumed > g.n)
            fi.bytesconsumed = g.n;
        if (fi.error) {
            if (!COUT->errors)
                fprintf(stderr, "n70aud: AAC stream %u: %s (consumed %lu of %u bytes)\n",
                        g.gen, NeAACDecGetErrorMessage(fi.error), fi.bytesconsumed, g.n);
            COUT->errors++;
            if (!fi.bytesconsumed) {     // resync: drop a byte
                fi.bytesconsumed = 1;
            }
        }
        memmove(g.acc, g.acc + fi.bytesconsumed, g.n - (uint32_t)fi.bytesconsumed);
        g.n -= (uint32_t)fi.bytesconsumed;
        if (!fi.error && s && fi.samples && fi.channels >= 1 && fi.channels <= 2) {
            set_format((uint32_t)fi.samplerate, (uint32_t)fi.channels);
            out_put((const int16_t *)s, (uint32_t)fi.samples);
        }
        if (g.end && !fi.bytesconsumed)
            g.n = 0;  // Fewer than one frame's bytes remain. Let the player finish.
        return fi.bytesconsumed != 0;
    }
    return 0;
}

// one input packet
static void take_packet(uint32_t hdr, uint32_t pos)
{
    uint32_t len = hdr & 0xFFFFu, i, w = 0;
    uint8_t b[512];

    if (hdr & N70CPKT_END)
        g.end = 1;
    if (!len && (hdr & N70CPKT_END))
        return;
    if (g.codec == N70COD_AMRNB || g.codec == N70COD_AMRWB) {
        // one frame: its storage-format bytes (ToC first)
        if (len > sizeof b)
            len = sizeof b;
        for (i = 0; i < len; i++) {
            if (!(i & 3u))
                w = in_word(pos + i);
            b[i] = (uint8_t)(w >> (8u * (i & 3u)));
        }
        static const uint8_t nb[] = {13,14,16,18,20,21,27,32,6,1,1,1,1,1,1,1};
        static const uint8_t wb[] = {18,24,33,37,41,47,51,59,61,6,1,1,1,1,1,1};
        int wide = g.codec == N70COD_AMRWB;
        if (!len || len < (wide ? wb : nb)[(b[0] >> 3) & 15u] ||
            (wide ? !g.amrwb : !g.amrnb)) {
            COUT->errors++;
            return;
        }
        if (g.codec == N70COD_AMRNB) {
            Decoder_Interface_Decode(g.amrnb, b, g_pcm, 0);
            set_format(8000, 1);
            out_put(g_pcm, 160);
        } else {
            D_IF_decode(g.amrwb, b, g_pcm, 0);
            set_format(16000, 1);
            out_put(g_pcm, 320);
        }
    } else {
        for (i = 0; i < len && g.n < ACC; i++) {
            if (!(i & 3u))
                w = in_word(pos + i);
            g.acc[g.n++] = (uint8_t)(w >> (8u * (i & 3u)));
        }
    }
}

int main(void)
{
    int fd, lk = open("/tmp/n70aud.lock", O_CREAT | O_RDWR, 0644), idle = 0;
    uint32_t rd, wr, hdr;
    time_t t;

    setvbuf(stdout, NULL, _IOLBF, 0);
    if (lk < 0 || flock(lk, LOCK_EX | LOCK_NB)) {
        printf("n70aud already running\n");
        return 1;
    }
    fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("/dev/mem");
        return 2;
    }
    g_mb = map(fd, PL_CIN_BASE);
    g_st = (volatile struct n70st *)map(fd, PL_STATUS_BASE);
    COUT->magic = N70COUT_MAGIC;
    g.gen = COUT->gen = CIN->gen;
    t = time(0);
    printf("n70aud: decoding for the monitor %s", ctime(&t));
    for (;;) {
        if (g_st->magic != N70ST_MAGIC || g_st->state != N70ST_STATE_RUN) {
            if (++idle > 400) {     // 2 s: the monitor stopped (or is rebooting the guest)
                t = time(0);
                printf("n70aud: monitor stopped, ends %s", ctime(&t));
                return 0;
            }
            usleep(5000);
            continue;
        }
        idle = 0;
        if (CIN->magic != N70CIN_MAGIC) {
            usleep(5000);
            continue;
        }
        if (CIN->gen != g.gen) {
            // a new stream (or the old one stopped): start over from where the monitor's ring now is
            g.gen = CIN->gen;
            COUT->done = 0;
            COUT->errors = 0;
            g_wr = COUT->rd;
            g_half = 0;
            COUT->wr = g_wr;
            COUT->gen = g.gen;
            CIN->rd = CIN->start;
            dec_open(CIN->codec);
            __sync_synchronize();
            t = time(0);
            printf("n70aud: stream %u, codec %u, %u Hz x %u %.8s\n", g.gen, g.codec, CIN->rate, CIN->chans,
                   ctime(&t) + 11);
            continue;
        }
        rd = CIN->rd;
        wr = CIN->wr;
        // stream codecs: keep acc topped up; frame codecs: a packet each (if the output has room)
        while (rd != wr && CIN->gen == g.gen) {
            hdr = in_word(rd);
            if ((g.codec == N70COD_MP3 || g.codec == N70COD_AAC || g.codec == N70COD_COOK) && g.n + (hdr & 0xFFFFu) > ACC)
                break;
            if ((g.codec == N70COD_AMRNB || g.codec == N70COD_AMRWB) && out_free() < 2048u)
                break;
            take_packet(hdr, rd + 4u);
            rd += 4u + (((hdr & 0xFFFFu) + 3u) & ~3u);
            CIN->rd = rd;
        }
        while (CIN->gen == g.gen && dec_stream())
            ;
        if (g.end && !COUT->done && (g.codec == N70COD_AMRNB || g.codec == N70COD_AMRWB || !g.n) &&
            CIN->rd == CIN->wr && !g_half) {
            COUT->done = 1;
            t = time(0);
            printf("n70aud: stream %u decoded, %u PCM bytes, %u errors %.8s\n", g.gen, g_wr, COUT->errors,
                   ctime(&t) + 11);
        }
        usleep(2000);
    }
}
