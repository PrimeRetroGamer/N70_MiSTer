/* SPDX-License-Identifier: GPL-3.0-or-later */
#define main n70midid_main
#include "n70midid.c"
#undef main
#include <assert.h>
#include <string.h>

static void post(struct service *service, unsigned op, unsigned slot,
                 unsigned generation, int argument)
{
    volatile struct n70_midi_bus *bus = service->bus;
    unsigned n = bus->produced;
    bus->command[n & (N70_MIDI_QUEUE - 1u)] =
        (struct n70_midi_cmd){op, slot, generation, argument};
    bus->produced = n + 1u;
    commands(service);
    assert(bus->consumed == n + 1u);
}

static void wait_decode(struct service *service, unsigned slot)
{
    const struct timespec delay = {0, 1000000};
    for (unsigned i = 0; i < 500 && service->decoding[slot]; i++) {
        collect_decoded(service);
        nanosleep(&delay, NULL);
    }
    assert(!service->decoding[slot]);
}

static void test_rifx_samples(void)
{
    unsigned char rifx[44 + 128] = {
        'R','I','F','X', 0,0,0,164,'W','A','V','E',
        'f','m','t',' ', 0,0,0,16, 0,1,0,1,
        0,0,0x1f,0x40, 0,0,0x3e,0x80, 0,2,0,16,
        'd','a','t','a', 0,0,0,128
    };
    for (unsigned i = 44; i < sizeof rifx; i += 2)
        rifx[i] = 0x20; // 0x2000 as a signed big-endian sample
    struct n70_media_pcm pcm;
    assert(n70_media_decode(&pcm, rifx, sizeof rifx));
    assert(pcm.channels == 1 && pcm.frames == 192);
    assert(pcm.samples[96] >= 8190 && pcm.samples[96] <= 8194);
    free(pcm.samples);
}

static void test_decode_lifetime(struct service *service)
{
    static unsigned char au[] = {
        '.', 's', 'n', 'd', 0,0,0,24, 0,0,1,0, 0,0,0,1,
        0,0,0x1f,0x40, 0,0,0,1, [279] = 0xff
    };
    struct audio_worker worker = {
        .mutex = PTHREAD_MUTEX_INITIALIZER, .pending = PTHREAD_COND_INITIALIZER
    };
    service->worker = &worker;
    assert(!pthread_create(&worker.thread, NULL, decode_audio, &worker));
    memcpy((void *)n70_midi_payload(service->bus, 0), au, sizeof au);
    post(service, MIDI_LOAD, 0, 200, sizeof au);
    assert(service->decoding[0]);
    post(service, MIDI_CLOSE, 0, 200, 0);
    assert(service->retired[0]);
    wait_decode(service, 0);
    collect_retired(service);
    assert(service->bus->report[0].generation == 200 && service->bus->report[0].state == MIDI_FREE);
    post(service, MIDI_LOAD, 0, 201, sizeof au);
    wait_decode(service, 0);
    assert(service->bus->report[0].generation == 201 && service->bus->report[0].state == MIDI_READY);
    assert(service->wav[0].pcm.frames && service->wav[0].pcm.channels == 1);
    post(service, MIDI_CLOSE, 0, 201, 0);
    collect_retired(service);
    pthread_mutex_lock(&worker.mutex);
    worker.stop = 1;
    pthread_cond_signal(&worker.pending);
    pthread_mutex_unlock(&worker.mutex);
    pthread_join(worker.thread, NULL);
    pthread_cond_destroy(&worker.pending);
    pthread_mutex_destroy(&worker.mutex);
    service->worker = NULL;
}


static void test_default_percussion(struct service *service, unsigned frames)
{
    /* A standard GM note on channel 10, with no explicit patch change. */
    static const unsigned char midi[] = {
        'M','T','h','d', 0,0,0,6, 0,0, 0,1, 0,96,
        'M','T','r','k', 0,0,0,12,
        0,0x99,36,110, 96,0x89,36,0, 0,0xff,0x2f,0
    };
    memcpy((void *)n70_midi_payload(service->bus, 0), midi, sizeof midi);
    post(service, MIDI_LOAD, 0, 310, sizeof midi);
    assert(service->bus->report[0].state == MIDI_READY);
    post(service, MIDI_START, 0, 310, 0);
    assert(service->bus->report[0].state == MIDI_STARTED);
    int16_t pcm[1024];
    unsigned samples = frames * (service->stereo + 1u);
    int peak = 0;
    for (unsigned block = 0; block < 16; ++block) {
        render(service, pcm, frames);
        for (unsigned sample = 0; sample < samples; ++sample) {
            int magnitude = pcm[sample] < 0 ? -pcm[sample] : pcm[sample];
            if (magnitude > peak)
                peak = magnitude;
        }
    }
    assert(peak > 1000 && peak < 32000);
    post(service, MIDI_CLOSE, 0, 310, 0);
    collect_retired(service);
    assert(service->bus->report[0].state == MIDI_FREE);
    printf("Default GM drum peak: %d\n", peak);
}

int main(int argc, char **argv)
{
    assert(argc == 3);
    volatile struct n70_midi_bus *bus = calloc(1, N70_MIDI_BUS_SIZE);
    assert(bus);
    FILE *bank_file = fopen(argv[1], "rb");
    unsigned char *bank = malloc(1048576u);
    assert(bank_file && bank);
    uint32_t size = (uint32_t)fread(bank, 1, 1048576u, bank_file);
    assert(size && size < 1048576u && !ferror(bank_file));
    fclose(bank_file);
    struct service service = { .bank_owner = load_bank(bank, size), .bus = bus };
    assert(service.bank_owner);
    free(bank);
    while (prepare_mixer(&service))
        ;
    assert(service.prepared_count == N70_MIDI_SLOTS);
    FILE *input = fopen(argv[2], "rb");
    assert(input);
    unsigned length = fread((void *)n70_midi_payload(bus, 0), 1, N70_MIDI_BYTES, input);
    assert(length && length < N70_MIDI_BYTES && !ferror(input));
    fclose(input);

    post(&service, MIDI_CLOSE, 0, 7, 0);
    assert(bus->report[0].generation == 7 && bus->report[0].state == MIDI_FREE);
    bus->produced = bus->consumed = UINT32_MAX;
    post(&service, MIDI_LOAD, 0, 8, length);
    assert(bus->report[0].generation == 8 && bus->report[0].state == MIDI_READY);
    post(&service, MIDI_START, 0, 7, 0);
    assert(bus->report[0].state == MIDI_READY);
    post(&service, MIDI_START, 0, 8, 0);
    assert(bus->report[0].state == MIDI_STARTED);
    int16_t pcm[1024];
    assert(BAEMixer_MakeCurrent(service.mixer[0]) == BAE_NO_ERROR);
    unsigned frames = BAE_GetMaxSamplePerSlice();
    assert(frames && frames <= sizeof pcm / sizeof pcm[0]);
    unsigned nonzero = 0;
    for (unsigned i = 0; i < 600 && bus->report[0].state == MIDI_STARTED; i++) {
        render(&service, pcm, frames);
        for (unsigned f = 0; f < frames; f++)
            nonzero += pcm[f] != 0;
    }
    assert(nonzero && bus->report[0].completions == 1 && bus->report[0].state == MIDI_READY);
    post(&service, MIDI_START, 0, 8, 0);
    post(&service, MIDI_VOLUME, 0, 8, 30);
    assert(bus->report[0].state == MIDI_STARTED);
    post(&service, MIDI_SEEK, 0, 8, 1000000);
    assert(bus->report[0].state == MIDI_STARTED);
    assert(bus->report[0].position_ms >= 950 && bus->report[0].position_ms <= 1050);
    post(&service, MIDI_CLOSE, 0, 8, 0);
    assert(service.retired[0] && service.player[0].song);
    for (unsigned i = 0; i < 3; i++) {
        render(&service, pcm, frames);
        for (unsigned f = 0; f < frames; f++)
            assert(pcm[f] == 0);
    }
    collect_retired(&service);
    assert(bus->report[0].state == MIDI_FREE);
    post(&service, MIDI_LOAD, 0, 9, length - 1);
    assert(bus->report[0].generation == 9 && bus->report[0].state == MIDI_FAILED);
    post(&service, MIDI_CLOSE, 0, 9, 0);
    collect_retired(&service);
    assert(bus->report[0].state == MIDI_FREE);
    unsigned reserve = service.prepared_count;
    assert(reserve < N70_MIDI_SLOTS);
    prepare_launch_mixer(&service);
    assert(service.prepared_count == reserve);
    bus->launch_epoch++;
    prepare_launch_mixer(&service);
    assert(service.prepared_count == reserve + 1u);
    for (unsigned slot = 0; slot < 2; slot++) {
        volatile uint32_t *src = n70_midi_payload(bus, 0);
        volatile uint32_t *dst = n70_midi_payload(bus, slot);
        for (unsigned i = 0; i < (length + 3u) / 4u; i++)
            dst[i] = src[i];
        post(&service, MIDI_LOAD, slot, 10 + slot, length);
        assert(bus->report[slot].state == MIDI_READY);
        post(&service, MIDI_START, slot, 10 + slot, 0);
        assert(bus->report[slot].state == MIDI_STARTED);
    }
    for (unsigned i = 0; i < 20; i++)
        render(&service, pcm, frames);
    post(&service, MIDI_STOP, 0, 10, 0);
    assert(bus->report[0].state == MIDI_PAUSED && bus->report[1].state == MIDI_STARTED);
    uint32_t paused = bus->report[0].position_ms;
    uint32_t other = bus->report[1].position_ms;
    for (unsigned i = 0; i < 20; i++)
        render(&service, pcm, frames);
    assert(bus->report[0].position_ms == paused && bus->report[1].position_ms > other);
    uint32_t music_position = bus->report[1].position_ms;
    for (unsigned slot = 2; slot < N70_MIDI_SLOTS; slot++) {
        memcpy((void *)n70_midi_payload(bus, slot), (const void *)n70_midi_payload(bus, 0), length);
        post(&service, MIDI_LOAD, slot, 30 + slot, length);
        assert(bus->report[slot].state == MIDI_READY);
    }
    for (unsigned slot = 2; slot < N70_MIDI_SLOTS; slot++)
        post(&service, MIDI_CLOSE, slot, 30 + slot, 0);
    post(&service, MIDI_CLOSE, 0, 10, 0);
    collect_retired(&service);
    uint64_t max_load_us = 0;
    for (unsigned generation = 100; generation < 124; generation++) {
        uint64_t start = monotonic_us();
        post(&service, MIDI_LOAD, 0, generation, length);
        uint64_t elapsed = monotonic_us() - start;
        if (elapsed > max_load_us)
            max_load_us = elapsed;
        assert(bus->report[0].state == MIDI_READY);
        post(&service, MIDI_START, 0, generation, 0);
        assert(bus->report[0].state == MIDI_STARTED);
        render(&service, pcm, frames);
        post(&service, MIDI_CLOSE, 0, generation, 0);
        collect_retired(&service);
        assert(bus->report[0].state == MIDI_FREE);
        assert(bus->report[1].state == MIDI_STARTED);
    }
    assert(bus->report[1].position_ms > music_position);
    post(&service, MIDI_CLOSE, 1, 11, 0);
    collect_retired(&service);
    for (unsigned i = 0; i < 200; i++)
        render(&service, pcm, frames);
    post(&service, MIDI_LOAD, 0, 12, length);
    post(&service, MIDI_VOLUME, 0, 12, 0);
    post(&service, MIDI_START, 0, 12, 0);
    for (unsigned i = 0; i < 30; i++) {
        render(&service, pcm, frames);
        for (unsigned f = 0; f < frames; f++)
            assert(pcm[f] >= -1 && pcm[f] <= 1);
    }
    post(&service, MIDI_CLOSE, 0, 12, 0);
    collect_retired(&service);
    static const unsigned char wave[] = {
        'R','I','F','F', 40,0,0,0,'W','A','V','E',
        'f','m','t',' ', 16,0,0,0, 1,0,1,0,
        0x40,0x1f,0,0, 0x40,0x1f,0,0,1,0,8,0,
        'd','a','t','a', 4,0,0,0, 128,255,1,128,
    };
    memcpy((void *)n70_midi_payload(bus, 0), wave, sizeof wave);
    post(&service, MIDI_LOAD, 0, 13, sizeof wave - 1);
    assert(bus->report[0].state == MIDI_FAILED);
    post(&service, MIDI_CLOSE, 0, 13, 0);
    collect_retired(&service);
    post(&service, MIDI_LOAD, 0, 14, sizeof wave);
    assert(bus->report[0].state == MIDI_READY && !service.mixer[0]);
    post(&service, MIDI_LOOPS, 0, 14, 2);
    post(&service, MIDI_START, 0, 14, 0);
    post(&service, MIDI_VOLUME, 0, 14, 25);
    render(&service, pcm, frames);
    assert(pcm[0] == 0 && pcm[3] == 8128 && pcm[9] == 0 && pcm[15] == 8128);
    assert(pcm[24] == 0 && bus->report[0].state == MIDI_READY &&
           bus->report[0].completions == 1);
    post(&service, MIDI_CLOSE, 0, 14, 0);
    collect_retired(&service);
    assert(bus->report[0].state == MIDI_FREE);
    unsigned char *wrapped = calloc(1, length + 21u);
    assert(wrapped);
    unsigned riff_size = length + (length & 1u) + 12u;
    memcpy(wrapped, "RIFF", 4);
    memcpy(wrapped + 8, "RMIDdata", 8);
    for (unsigned i = 0; i < 4; i++) {
        wrapped[4 + i] = (uint8_t)(riff_size >> (i * 8));
        wrapped[16 + i] = (uint8_t)(length >> (i * 8));
    }
    input = fopen(argv[2], "rb");
    assert(input && fread(wrapped + 20, 1, length, input) == length);
    fclose(input);
    memcpy((void *)n70_midi_payload(bus, 0), wrapped, riff_size + 8u);
    free(wrapped);
    post(&service, MIDI_LOAD, 0, 15, riff_size + 8u);
    assert(bus->report[0].state == MIDI_READY && service.player[0].song);
    post(&service, MIDI_CLOSE, 0, 15, 0);
    collect_retired(&service);
    assert(bus->report[0].state == MIDI_FREE);
    test_default_percussion(&service, frames);
    test_rifx_samples();
    test_decode_lifetime(&service);
    for (unsigned i = 0; i < service.prepared_count; i++)
        delete_mixer(service.prepared[i]);
    delete_mixer(service.bank_owner);
    free((void *)bus);
    printf("MIDI service passed, %u nonzero samples, %u open slots, 24 reloads (max LOAD %llu us)\n",
           nonzero, N70_MIDI_SLOTS, (unsigned long long)max_load_us);
    return 0;
}
