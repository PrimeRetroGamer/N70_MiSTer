// SPDX-License-Identifier: GPL-3.0-or-later
#define _FILE_OFFSET_BITS 64
#include <fcntl.h>
#include <linux/sched.h>
#include <signal.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include "n70_midi_bus.h"
#include "n70_platform.h"
#include "n70_status.h"
#include "n70_midi_player.h"
#include "n70_wav.h"
#include "n70_media_type.h"
#include "n70_media_pcm.h"
#include "rofs_dls.h"

extern int16_t BAE_GetMaxSamplePerSlice(void);
extern BAEResult BAEMixer_ShareMainDLSBank(BAEMixer target, BAEMixer source);
static volatile sig_atomic_t g_stopping;

static void terminate(int sig) { (void)sig; g_stopping = 1; }

static uint64_t monotonic_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (unsigned long)t.tv_nsec / 1000u;
}

// The FPGA consumes one slice per period. Reserve the producer's CPU
// time on the shared Linux core and leave a fifth for the frontend.
// Call after starting the decode worker so it keeps normal scheduling.
static void reserve_playback_cpu(unsigned frames)
{
#if defined(SYS_sched_setattr) && defined(SCHED_DEADLINE)
    uint64_t period = frames * 1000000000ull / N70_PCM_RATE;
    // Version 0 of Linux's sched_attr ABI.
    struct {
        uint32_t size, policy;
        uint64_t flags;
        int32_t nice;
        uint32_t priority;
        uint64_t runtime, deadline, period;
    } attr = {
        .size = sizeof attr,
        .policy = SCHED_DEADLINE,
        .flags = SCHED_FLAG_RESET_ON_FORK,
        .runtime = period * 4 / 5,
        .deadline = period,
        .period = period
    };
    if (syscall(SYS_sched_setattr, 0, &attr, 0) < 0)
        perror("n70midid: playback CPU reservation unavailable");
    else
        fprintf(stderr, "n70midid: playback CPU budget %llu of %llu us\n",
                (unsigned long long)(attr.runtime / 1000),
                (unsigned long long)(period / 1000));
#else
    (void)frames;
    fputs("n70midid: playback CPU reservation unavailable\n", stderr);
#endif
}

enum job_stage { JOB_EMPTY, JOB_QUEUED, JOB_RUNNING, JOB_DONE };

struct audio_job {
    enum job_stage stage;
    uint8_t *bytes;
    uint32_t length;
    struct n70_media_pcm pcm;
};

struct audio_worker {
    pthread_mutex_t mutex;
    pthread_cond_t pending;
    pthread_t thread;
    int stop;
    struct audio_job job[N70_MIDI_SLOTS];
};

static void *decode_audio(void *opaque)
{
    struct audio_worker *worker = opaque;
    pthread_mutex_lock(&worker->mutex);
    while (!worker->stop) {
        unsigned i = 0;
        while (i < N70_MIDI_SLOTS && worker->job[i].stage != JOB_QUEUED)
            i++;
        if (i == N70_MIDI_SLOTS) {
            pthread_cond_wait(&worker->pending, &worker->mutex);
            continue;
        }
        struct audio_job *job = &worker->job[i];
        job->stage = JOB_RUNNING;
        pthread_mutex_unlock(&worker->mutex);
        struct n70_media_pcm pcm = {0};
        n70_media_decode(&pcm, job->bytes, job->length);
        pthread_mutex_lock(&worker->mutex);
        job->pcm = pcm;
        job->stage = JOB_DONE;
    }
    pthread_mutex_unlock(&worker->mutex);
    return NULL;
}

struct service {
    BAEMixer mixer[N70_MIDI_SLOTS];
    BAEMixer bank_owner;
    BAEMixer prepared[N70_MIDI_SLOTS];
    unsigned prepared_count;
    uint32_t playback_epoch;
    unsigned stereo;
    int32_t midi_gain;
    struct audio_worker *worker;
    uint8_t decoding[N70_MIDI_SLOTS];
    unsigned volume[N70_MIDI_SLOTS];
    uint8_t retired[N70_MIDI_SLOTS];
    struct {
        struct n70_wav view;
        uint8_t *file;
        struct n70_media_pcm pcm;
        uint64_t phase;
    } wav[N70_MIDI_SLOTS];
    struct n70_midi_player player[N70_MIDI_SLOTS];
    uint32_t generation[N70_MIDI_SLOTS];
    volatile struct n70_midi_bus *bus;
};

static void publish(struct service *service, unsigned slot, BAEResult result)
{
    struct n70_midi_player *player = &service->player[slot];
    volatile struct n70_midi_report *report = &service->bus->report[slot];
    const unsigned states[] = { MIDI_FREE, MIDI_READY, MIDI_STARTED, MIDI_PAUSED };
    uint64_t position = 0;
    if (service->wav[slot].file)
        position = (uint64_t)service->wav[slot].phase * 1000000u /
                   ((uint64_t)service->wav[slot].view.rate * N70_PCM_RATE);
    else if (player->song)
        BAESong_GetMicrosecondPosition64(player->song, &position);
    report->completions = player->ended;
    report->position_ms = (uint32_t)(position / 1000);
    report->generation = service->generation[slot];
    __sync_synchronize();
    report->state = result == BAE_NO_ERROR ? states[player->state] : MIDI_FAILED;
}

static BAEMixer open_mixer(void)
{
    BAEMixer mixer = BAEMixer_New();
    if (!mixer)
        return NULL;
    if (BAEMixer_Open(mixer, BAE_RATE_24K, BAE_LINEAR_INTERPOLATION,
                      BAE_USE_16, 64, 8, 64, FALSE) != BAE_NO_ERROR) {
        BAEMixer_Delete(mixer);
        return NULL;
    }
    return mixer;
}

static BAEMixer load_bank(const unsigned char *bank, uint32_t size)
{
    BAEMixer owner = open_mixer();
    BAEBankLoadInfo info;
    if (!owner)
        return NULL;
    if (BAEMixer_LoadBankFromMemory(owner, bank, size, "ensb.dls", &info) != BAE_NO_ERROR ||
        info.kind != BAE_BANK_KIND_DLS) {
        BAEMixer_UnloadAllInstrumentBanks(owner);
        BAEMixer_Delete(owner);
        return NULL;
    }
    return owner;
}

static BAEMixer new_player_mixer(const struct service *service)
{
    BAEMixer mixer = open_mixer();
    if (!mixer)
        return NULL;
    if (BAEMixer_ShareMainDLSBank(mixer, service->bank_owner) != BAE_NO_ERROR) {
        BAEMixer_Delete(mixer);
        return NULL;
    }
    return mixer;
}

static int prepare_mixer(struct service *service)
{
    if (service->prepared_count == N70_MIDI_SLOTS)
        return 0;
    BAEMixer mixer = new_player_mixer(service);
    if (!mixer)
        return 0;
    service->prepared[service->prepared_count++] = mixer;
    return 1;
}

static BAEMixer take_mixer(struct service *service)
{
    if (service->prepared_count)
        return service->prepared[--service->prepared_count];
    // The reserve covers a whole set of players. An app that replaces
    // those players without a quiet interval can still open fresh ones.
    return new_player_mixer(service);
}

static void prepare_launch_mixer(struct service *service)
{
    // Closing the last song often immediately precedes a WAV LOAD. Build
    // spare synths only during VM startup, until the first audio request.
    if (service->playback_epoch == service->bus->launch_epoch ||
        service->bus->consumed != service->bus->produced)
        return;
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++)
        if (service->player[i].song || service->wav[i].file)
            return;
    prepare_mixer(service);
}

static void delete_mixer(BAEMixer mixer)
{
    BAEMixer_UnloadDLSBank(mixer);
    BAEMixer_Delete(mixer);
}

static void close_player(struct service *service, unsigned slot)
{
    if (service->wav[slot].file) {
        free(service->wav[slot].file);
        free(service->wav[slot].pcm.samples);
        memset(&service->wav[slot], 0, sizeof service->wav[slot]);
        service->player[slot] = (struct n70_midi_player){0};
    } else {
        n70_midi_close(&service->player[slot]);
    }
    if (service->mixer[slot]) {
        delete_mixer(service->mixer[slot]);
        service->mixer[slot] = 0;
    }
}

static void accept_wave(struct service *service, unsigned slot, uint8_t *input)
{
    service->wav[slot].file = input;
    service->player[slot] = (struct n70_midi_player){ .state = N70_MIDI_READY, .loop_count = 1 };
    publish(service, slot, BAE_NO_ERROR);
}

static void finish_decode(struct service *service, unsigned slot, struct audio_job job)
{
    if (!service->retired[slot] && job.pcm.samples && (job.pcm.channels == 1u || service->stereo)) {
        service->wav[slot].pcm = job.pcm;
        service->wav[slot].view.count = job.pcm.frames;
        service->wav[slot].view.rate = N70_PCM_RATE;
        accept_wave(service, slot, job.bytes);
    } else {
        free(job.pcm.samples);
        free(job.bytes);
        if (!service->retired[slot])
            publish(service, slot, BAE_PARAM_ERR);
    }
}

static void collect_decoded(struct service *service)
{
    struct audio_worker *worker = service->worker;
    if (!worker)
        return;
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (!service->decoding[i])
            continue;
        pthread_mutex_lock(&worker->mutex);
        struct audio_job job = worker->job[i];
        int finished = job.stage == JOB_DONE ||
                       (job.stage == JOB_QUEUED && service->retired[i]);
        if (finished)
            worker->job[i] = (struct audio_job){0};
        pthread_mutex_unlock(&worker->mutex);
        if (finished) {
            service->decoding[i] = 0;
            finish_decode(service, i, job);
        }
    }
}

static void submit_decode(struct service *service, unsigned slot, uint8_t *data, unsigned length)
{
    struct audio_worker *worker = service->worker;
    struct audio_job job = { .stage = JOB_QUEUED, .bytes = data, .length = length };
    if (!worker) {
        n70_media_decode(&job.pcm, data, length);
        finish_decode(service, slot, job);
        return;
    }
    service->decoding[slot] = 1;
    pthread_mutex_lock(&worker->mutex);
    worker->job[slot] = job;
    pthread_cond_signal(&worker->pending);
    pthread_mutex_unlock(&worker->mutex);
}

static void collect_retired(struct service *service)
{
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (!service->retired[i] || service->decoding[i])
            continue;
        close_player(service, i);
        service->retired[i] = 0;
        publish(service, i, BAE_NO_ERROR);
    }
}

static BAEResult wave_command(struct service *service, struct n70_midi_cmd cmd)
{
    struct n70_midi_player *p = &service->player[cmd.slot];
    typeof(service->wav[0]) *wave = &service->wav[cmd.slot];
    switch (cmd.operation) {
    case MIDI_START:
        if (p->state == N70_MIDI_READY) {
            if (wave->phase / N70_PCM_RATE >= wave->view.count)
                wave->phase = 0;
            p->repeats_left = p->loop_count == -1 ? -1 : p->loop_count - 1;
        }
        p->state = N70_MIDI_PLAYING;
        return BAE_NO_ERROR;
    case MIDI_STOP:
        if (p->state == N70_MIDI_PLAYING)
            p->state = N70_MIDI_PAUSED;
        return BAE_NO_ERROR;
    case MIDI_SEEK: {
        if (cmd.argument < 0)
            return BAE_PARAM_ERR;
        uint64_t phase = (uint64_t)(uint32_t)cmd.argument * wave->view.rate * N70_PCM_RATE / 1000000u;
        uint64_t end = (uint64_t)wave->view.count * N70_PCM_RATE;
        wave->phase = phase < end ? phase : end;
        return BAE_NO_ERROR;
    }
    default:
        return BAE_PARAM_ERR;
    }
}

static void wave_render(struct service *service, unsigned slot, int32_t *mix, unsigned frames)
{
    struct n70_midi_player *p = &service->player[slot];
    typeof(service->wav[0]) *wave = &service->wav[slot];
    uint64_t end = (uint64_t)wave->view.count * N70_PCM_RATE;
    unsigned channels = service->stereo + 1u;
    int32_t volume = (int32_t)service->volume[slot];
    for (unsigned j = 0; j < frames; j++) {
        while (wave->phase >= end) {
            if (!p->repeats_left) {
                wave->phase = end;
                p->state = N70_MIDI_READY;
                p->ended++;
                return;
            }
            wave->phase -= end;
            if (p->repeats_left > 0)
                p->repeats_left--;
        }
        int32_t left, right;
        if (wave->pcm.samples) {
            uint32_t offset = (uint32_t)(wave->phase / N70_PCM_RATE) * wave->pcm.channels;
            left = wave->pcm.samples[offset];
            right = wave->pcm.samples[offset + wave->pcm.channels - 1u];
        } else {
            left = right = n70_wav_sample(&wave->view, (uint32_t)wave->phase);
        }
        mix[j * channels] += left * volume / 100;
        if (service->stereo)
            mix[j * channels + 1u] += right * volume / 100;
        wave->phase += wave->view.rate;
    }
}

static void apply(struct service *service, struct n70_midi_cmd cmd)
{
    unsigned slot = cmd.slot;
    if (slot >= N70_MIDI_SLOTS || !cmd.generation || service->retired[slot])
        return;
    struct n70_midi_player *player = &service->player[slot];
    BAEResult result = BAE_NO_ERROR;
    if (cmd.operation == MIDI_LOAD) {
        service->playback_epoch = service->bus->launch_epoch;
        if (player->song || service->wav[slot].file || service->decoding[slot])
            return;
        service->generation[slot] = cmd.generation;
        if (cmd.argument <= 0 || (unsigned)cmd.argument > N70_MIDI_BYTES) {
            publish(service, slot, BAE_PARAM_ERR);
            return;
        }
        unsigned length = (unsigned)cmd.argument;
        unsigned char *data = malloc((length + 3u) & ~3u);
        if (!data) {
            publish(service, slot, BAE_MEMORY_ERR);
            return;
        }
        volatile uint32_t *source = n70_midi_payload(service->bus, slot);
        for (unsigned i = 0; i < (length + 3u) / 4u; i++)
            ((uint32_t *)data)[i] = source[i];
        service->volume[slot] = 100;
        enum n70_media_type type = n70_media_type(data, length);
        if (type == N70_MEDIA_WAV && n70_wav_parse(&service->wav[slot].view, data, length)) {
            accept_wave(service, slot, data);
            return;
        }
        if (type == N70_MEDIA_WAV || type == N70_MEDIA_ENCODED) {
            submit_decode(service, slot, data, length);
            return;
        }
        if (type == N70_MEDIA_UNKNOWN) {
            free(data);
            publish(service, slot, BAE_PARAM_ERR);
            return;
        }
        service->mixer[slot] = take_mixer(service);
        result = service->mixer[slot] ?
                 n70_midi_load(player, service->mixer[slot], data, length) : BAE_MEMORY_ERR;
        if (result != BAE_NO_ERROR)
            close_player(service, slot);
        free(data);  // NeoBAE owns its SMF copy after LoadMidiFromMemory.
    } else {
        if (cmd.generation != service->generation[slot]) {
            // The monitor may be retiring players from before the daemon
            // restarted. Acknowledge CLOSE only when this slot is untouched.
            if (cmd.operation == MIDI_CLOSE && !service->generation[slot]) {
                service->generation[slot] = cmd.generation;
                publish(service, slot, BAE_NO_ERROR);
            }
            return;
        }
        switch (cmd.operation) {
        case MIDI_START:
            result = service->wav[slot].file ? wave_command(service, cmd) : n70_midi_start(player);
            break;
        case MIDI_STOP:
            result = service->wav[slot].file ? wave_command(service, cmd) : n70_midi_stop(player);
            break;
        case MIDI_CLOSE:
            // Reclaim after this command batch, before the next LOAD can
            // reuse the slot. The service retains the instrument bank.
            service->retired[slot] = 1;
            return;
        case MIDI_LOOPS: result = n70_midi_loops(player, cmd.argument); break;
        case MIDI_SEEK:
            if (service->wav[slot].file) {
                result = wave_command(service, cmd);
                break;
            }
            result = player->song && cmd.argument >= 0 ?
                     BAESong_SetMicrosecondPosition64(player->song, (uint32_t)cmd.argument) : BAE_PARAM_ERR;
            break;
        case MIDI_VOLUME:
            if ((!player->song && !service->wav[slot].file) || cmd.argument < 0 || cmd.argument > 100)
                result = BAE_PARAM_ERR;
            else
                service->volume[slot] = (unsigned)cmd.argument;
            break;
        default: return;
        }
    }
    publish(service, slot, result);
}

static void commands(struct service *service)
{
    volatile struct n70_midi_bus *bus = service->bus;
    uint32_t read = bus->consumed, write = bus->produced;
    __sync_synchronize();
    if (write - read > N70_MIDI_QUEUE)
        return;
    while (read != write) {
        struct n70_midi_cmd cmd = bus->command[read & (N70_MIDI_QUEUE - 1u)];
        apply(service, cmd);
        __sync_synchronize();
        bus->consumed = ++read;
    }
}

static void render(struct service *service, int16_t *pcm, unsigned frames)
{
    unsigned channels = service->stereo + 1u;
    int32_t mix[2048] = {0};
    int32_t midi[1024] = {0};
    int32_t isolated[1024];
    int has_midi = 0;
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (service->retired[i] || service->player[i].state != N70_MIDI_PLAYING)
            continue;
        if (service->wav[i].file) {
            wave_render(service, i, mix, frames);
            publish(service, i, BAE_NO_ERROR);
            continue;
        }
        BAEMixer_RenderWide(service->mixer[i], isolated, (int32_t)frames);
        for (unsigned j = 0; j < frames; j++)
            midi[j] += (int32_t)((int64_t)isolated[j] * service->volume[i] / 100);
        has_midi = 1;
        publish(service, i, n70_midi_update(&service->player[i]));
    }
    if (has_midi) {
        if (!service->midi_gain)
            service->midi_gain = N70_MIDI_UNITY;
        n70_midi_final_dynamics(midi, frames, &service->midi_gain);
    }
    for (unsigned j = 0; j < frames; j++) {
        int32_t song = midi[j] >> 8;
        for (unsigned ch = 0; ch < channels; ch++) {
            unsigned index = j * channels + ch;
            int32_t sample = mix[index] + song;
            pcm[index] = sample > INT16_MAX ? INT16_MAX : sample < INT16_MIN ? INT16_MIN : (int16_t)sample;
        }
    }
}

static int fpga_ready(const volatile uint32_t *gpi)
{
    return (*gpi & PL_N70_GPI_MASK) == PL_N70_GPI_READY;
}

int main(int argc, char **argv)
{
    if (argc != 2) {
        fprintf(stderr, "usage: %s ape.bin\n", argv[0]);
        return 1;
    }
    int lock = open("/tmp/n70midi-pcm.lock", O_CREAT | O_RDWR, 0600);
    int mem = open("/dev/mem", O_RDWR | O_SYNC);
    if (lock < 0 || mem < 0 || flock(lock, LOCK_EX | LOCK_NB)) {
        perror("n70midid");
        return 1;
    }
    const volatile uint32_t *gp = mmap(NULL, 4096, PROT_READ, MAP_SHARED, mem, PL_FPGAMGR_GPI & ~0xFFFu);
    if (gp == MAP_FAILED) {
        perror("n70midid: map the FPGA manager");
        return 1;
    }
    const volatile uint32_t *gpi = gp + (PL_FPGAMGR_GPI & 0xFFFu) / 4u;
    volatile uint32_t *regs = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, mem, PL_FPGA_REGS_PA);
    volatile uint32_t *ring = mmap(NULL, PL_MIDI_PCM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mem, PL_MIDI_PCM_BASE);
    volatile struct n70_midi_bus *bus = mmap(NULL, N70_MIDI_BUS_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mem, N70_MIDI_BUS_PA);
    volatile struct n70st *monitor = mmap(NULL, 4096, PROT_READ, MAP_SHARED, mem, PL_STATUS_BASE);
    if (regs == MAP_FAILED || ring == MAP_FAILED || bus == MAP_FAILED || monitor == MAP_FAILED ||
        !fpga_ready(gpi) || regs[0] != N70C_MAGIC || (regs[N70C_MIDI_CTL / 4] & 1u) ||
        monitor->magic != N70ST_MAGIC || monitor->state != N70ST_STATE_RUN) {
        fprintf(stderr, "n70midid requires a live monitor and an idle N70 MIDI input\n");
        return 1;
    }

    size_t size = 0;
    unsigned char *bank = n70_read_firmware_bank(argv[1], &size);
    if (!bank) {
        fprintf(stderr, "n70midid: cannot read the DLS bank from %s\n", argv[1]);
        return 1;
    }
    if (!fpga_ready(gpi)) {
        free(bank);
        fputs("n70midid: the FPGA core went away while the bank loaded\n", stderr);
        return 1;
    }
    struct service service = {
        .bank_owner = load_bank(bank, (uint32_t)size), .bus = bus,
        .stereo = 1u
    };
    free(bank);  // The DLS loader owns the decoded instruments and samples.
    if (!service.bank_owner) {
        fputs("n70midid: the DLS bank did not load\n", stderr);
        return 1;
    }
    BAEMixer_MakeCurrent(service.bank_owner);
    unsigned frames = BAE_GetMaxSamplePerSlice();
    while (prepare_mixer(&service))
        ;
    int16_t pcm[2048];
    if (!frames || frames > 1024u || frames % 4u) {
        fprintf(stderr, "n70midid: unsupported mixer slice of %u frames\n", frames);
        return 1;
    }
    struct audio_worker worker = {
        .mutex = PTHREAD_MUTEX_INITIALIZER, .pending = PTHREAD_COND_INITIALIZER
    };
    if (pthread_create(&worker.thread, NULL, decode_audio, &worker)) {
        fputs("n70midid: could not start the audio decoder worker\n", stderr);
        return 1;
    }
    service.worker = &worker;
    reserve_playback_cpu(frames);
    signal(SIGINT, terminate);
    signal(SIGTERM, terminate);
    for (unsigned i = 0; i < N70_MIDI_DATA_OFF / 4u; i++)
        ((volatile uint32_t *)bus)[i] = 0;
    unsigned channels = service.stereo + 1u;
    const uint32_t control = (128u * channels) << 16 | service.stereo << 1 | 1u;
    // Keep 72 ms of PCM queued ahead of the FPGA.
    const uint32_t queue_bytes = N70_PCM_RATE * 72u / 1000u * channels * sizeof pcm[0];
    const uint32_t mask = PL_MIDI_PCM_SIZE - 1u;
    const struct timespec interval = {0, 2000000};
    __sync_synchronize();
    bus->magic = N70_MIDI_MAGIC;

    uint32_t write = 0, drain_end = 0;
    uint32_t previous_under = 0;
    int output_on = 0, draining = 0;
    uint64_t last = monotonic_us(), gap_max = 0, command_max = 0, render_max = 0;
    while (!g_stopping && monitor->magic == N70ST_MAGIC && monitor->state == N70ST_STATE_RUN &&
           fpga_ready(gpi)) {
        if (output_on && regs[N70C_MIDI_CTL / 4] != control)
            break;
        uint64_t begin = monotonic_us();
        if (output_on && begin - last > gap_max)
            gap_max = begin - last;
        last = begin;
        bus->heartbeat++;
        commands(&service);
        collect_decoded(&service);
        collect_retired(&service);
        uint64_t command_us = monotonic_us() - begin;
        if (output_on && command_us > command_max)
            command_max = command_us;
        int playing = 0;
        for (unsigned slot = 0; slot < N70_MIDI_SLOTS; slot++)
            playing |= !service.retired[slot] && service.player[slot].state == N70_MIDI_PLAYING;
        if (!output_on && !playing) {
            prepare_launch_mixer(&service);
            nanosleep(&interval, NULL);
            continue;
        }
        if (!fpga_ready(gpi))
            break;
        if (!output_on) {
            if (regs[N70C_MIDI_CTL / 4] & 1u)
                break;
            previous_under = regs[N70C_MIDI_UNDER / 4];
            regs[N70C_MIDI_WR / 4] = write = 0;
            regs[N70C_MIDI_CTL / 4] = control;
            output_on = 1;
            nanosleep(&interval, NULL);
        }
        if (!fpga_ready(gpi))
            break;
        uint32_t read = regs[N70C_MIDI_RD / 4];
        if (playing) {
            draining = 0;
        } else if (!draining) {
            // The reader prefetches two words. Queue silence until the
            // final audible samples leave the interpolation taps.
            drain_end = (write + 16u) & mask;
            draining = 1;
        } else if (((read - drain_end) & mask) < PL_MIDI_PCM_SIZE / 2u) {
            regs[N70C_MIDI_CTL / 4] = 0;
            output_on = draining = 0;
            continue;
        }
        uint32_t under = regs[N70C_MIDI_UNDER / 4];
        if (under != previous_under) {
            fprintf(stderr, "MIDI underruns %u: playing %d queued %u bytes; max loop %llu us, commands %llu us, render %llu us\n",
                    under, playing, (write - read) & mask, (unsigned long long)gap_max,
                    (unsigned long long)command_max, (unsigned long long)render_max);
            gap_max = command_max = render_max = 0;
            previous_under = under;
        }
        unsigned queued = (write - read) & mask;
        if (queued < queue_bytes) {
            uint64_t render_start = monotonic_us();
            render(&service, pcm, frames);
            uint64_t render_us = monotonic_us() - render_start;
            if (render_us > render_max)
                render_max = render_us;
            for (unsigned i = 0; i < frames * channels; i += 2) {
                ring[write / 4u] = (uint16_t)pcm[i] | (uint32_t)(uint16_t)pcm[i + 1] << 16;
                write = (write + 4u) & mask;
            }
            __sync_synchronize();
            if (!fpga_ready(gpi))
                break;
            regs[N70C_MIDI_WR / 4] = write;
            continue;
        }
        nanosleep(&interval, NULL);
    }
    bus->magic = 0;
    __sync_synchronize();
    if (output_on && fpga_ready(gpi))
        regs[N70C_MIDI_CTL / 4] = 0;
    pthread_mutex_lock(&worker.mutex);
    worker.stop = 1;
    pthread_cond_signal(&worker.pending);
    pthread_mutex_unlock(&worker.mutex);
    pthread_join(worker.thread, NULL);
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        free(worker.job[i].bytes);
        free(worker.job[i].pcm.samples);
        close_player(&service, i);
    }
    pthread_cond_destroy(&worker.pending);
    pthread_mutex_destroy(&worker.mutex);
    for (unsigned i = 0; i < service.prepared_count; i++)
        delete_mixer(service.prepared[i]);
    delete_mixer(service.bank_owner);
    return 0;
}
