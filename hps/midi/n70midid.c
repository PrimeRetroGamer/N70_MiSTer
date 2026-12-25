// SPDX-License-Identifier: GPL-3.0-or-later
// Plays Java's MIDI and sound files on Linux, into the FPGA's MIDI ring.
#define _FILE_OFFSET_BITS 64
#include <fcntl.h>
#include <linux/sched.h>
#include <pthread.h>
#include <signal.h>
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

#define CHANNELS    2u
#define MAX_SLICE   1024u           // frames NeoBAE may render at a time
#define CONTROL     ((128u * CHANNELS) << 16 | 1u << 1 | 1u)    // N70C_MIDI_CTL: prime, stereo, on
#define QUEUE_BYTES (N70_PCM_RATE * 72u / 1000u * CHANNELS * 2u)    // 72 ms stay queued ahead of the FPGA
#define RING_MASK   (PL_MIDI_PCM_SIZE - 1u)

extern int16_t BAE_GetMaxSamplePerSlice(void);
extern BAEResult BAEMixer_ShareMainDLSBank(BAEMixer target, BAEMixer source);
static volatile sig_atomic_t g_stopping;

static void terminate(int sig)
{
    (void)sig;
    g_stopping = 1;
}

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

static int start_worker(struct audio_worker *worker)
{
    pthread_mutex_init(&worker->mutex, NULL);
    pthread_cond_init(&worker->pending, NULL);
    return pthread_create(&worker->thread, NULL, decode_audio, worker);
}

static void stop_worker(struct audio_worker *worker)
{
    pthread_mutex_lock(&worker->mutex);
    worker->stop = 1;
    pthread_cond_signal(&worker->pending);
    pthread_mutex_unlock(&worker->mutex);
    pthread_join(worker->thread, NULL);
    pthread_cond_destroy(&worker->pending);
    pthread_mutex_destroy(&worker->mutex);
}

struct wave {
    struct n70_wav view;
    uint8_t *file;
    struct n70_media_pcm pcm;
    uint64_t phase;
};

struct service {
    BAEMixer mixer[N70_MIDI_SLOTS];
    BAEMixer bank_owner;
    BAEMixer prepared[N70_MIDI_SLOTS];
    unsigned prepared_count;
    uint32_t playback_epoch;
    int32_t midi_gain;
    struct audio_worker worker;
    uint8_t decoding[N70_MIDI_SLOTS];
    unsigned volume[N70_MIDI_SLOTS];
    uint8_t retired[N70_MIDI_SLOTS];
    struct wave wav[N70_MIDI_SLOTS];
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
    if (!service->retired[slot] && job.pcm.samples) {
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
    struct audio_worker *worker = &service->worker;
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
    struct audio_worker *worker = &service->worker;
    service->decoding[slot] = 1;
    pthread_mutex_lock(&worker->mutex);
    worker->job[slot] = (struct audio_job){ .stage = JOB_QUEUED, .bytes = data, .length = length };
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
    struct wave *wave = &service->wav[cmd.slot];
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
    struct wave *wave = &service->wav[slot];
    uint64_t end = (uint64_t)wave->view.count * N70_PCM_RATE;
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
        mix[j * CHANNELS] += left * volume / 100;
        mix[j * CHANNELS + 1u] += right * volume / 100;
        wave->phase += wave->view.rate;
    }
}

static void load(struct service *service, struct n70_midi_cmd cmd)
{
    unsigned slot = cmd.slot;
    struct n70_midi_player *player = &service->player[slot];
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
    BAEResult result = service->mixer[slot] ?
                       n70_midi_load(player, service->mixer[slot], data, length) : BAE_MEMORY_ERR;
    if (result != BAE_NO_ERROR)
        close_player(service, slot);
    free(data);  // NeoBAE owns its SMF copy after LoadMidiFromMemory.
    publish(service, slot, result);
}

static void apply(struct service *service, struct n70_midi_cmd cmd)
{
    unsigned slot = cmd.slot;
    if (slot >= N70_MIDI_SLOTS || !cmd.generation || service->retired[slot])
        return;
    if (cmd.operation == MIDI_LOAD) {
        load(service, cmd);
        return;
    }
    if (cmd.generation != service->generation[slot]) {
        // The monitor may be retiring players from before the daemon
        // restarted. Acknowledge CLOSE only when this slot is untouched.
        if (cmd.operation == MIDI_CLOSE && !service->generation[slot]) {
            service->generation[slot] = cmd.generation;
            publish(service, slot, BAE_NO_ERROR);
        }
        return;
    }
    struct n70_midi_player *player = &service->player[slot];
    int is_wave = service->wav[slot].file != NULL;
    BAEResult result = BAE_NO_ERROR;
    switch (cmd.operation) {
    case MIDI_START: result = is_wave ? wave_command(service, cmd) : n70_midi_start(player); break;
    case MIDI_STOP: result = is_wave ? wave_command(service, cmd) : n70_midi_stop(player); break;
    case MIDI_CLOSE:
        // Reclaim after this command batch, before the next LOAD can
        // reuse the slot. The service retains the instrument bank.
        service->retired[slot] = 1;
        return;
    case MIDI_LOOPS: result = n70_midi_loops(player, cmd.argument); break;
    case MIDI_SEEK:
        if (is_wave)
            result = wave_command(service, cmd);
        else
            result = player->song && cmd.argument >= 0 ?
                     BAESong_SetMicrosecondPosition64(player->song, (uint32_t)cmd.argument) : BAE_PARAM_ERR;
        break;
    case MIDI_VOLUME:
        if ((!player->song && !is_wave) || cmd.argument < 0 || cmd.argument > 100)
            result = BAE_PARAM_ERR;
        else
            service->volume[slot] = (unsigned)cmd.argument;
        break;
    default: return;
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
    int32_t mix[MAX_SLICE * CHANNELS] = {0};
    int32_t midi[MAX_SLICE] = {0};
    int32_t isolated[MAX_SLICE];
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
        for (unsigned ch = 0; ch < CHANNELS; ch++) {
            unsigned index = j * CHANNELS + ch;
            int32_t sample = mix[index] + song;
            pcm[index] = sample > INT16_MAX ? INT16_MAX : sample < INT16_MIN ? INT16_MIN : (int16_t)sample;
        }
    }
}

static int fpga_ready(const volatile uint32_t *gpi)
{
    return (*gpi & PL_N70_GPI_MASK) == PL_N70_GPI_READY;
}

static int any_playing(const struct service *service)
{
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++)
        if (!service->retired[i] && service->player[i].state == N70_MIDI_PLAYING)
            return 1;
    return 0;
}

// The FPGA's MIDI ring
struct output {
    const volatile uint32_t *gpi;
    volatile uint32_t *regs, *ring;
    uint32_t write, drain_end, underruns;
    int on, draining;
    uint64_t gap_max, command_max, render_max;      // us, since the last underrun
};

static void longest(uint64_t *max, uint64_t us)
{
    if (us > *max)
        *max = us;
}

static void nap(void)
{
    const struct timespec interval = {0, 2000000};
    nanosleep(&interval, NULL);
}

static int switch_on(struct output *out)
{
    if (out->regs[N70C_MIDI_CTL / 4] & 1u)
        return 0;
    out->underruns = out->regs[N70C_MIDI_UNDER / 4];
    out->regs[N70C_MIDI_WR / 4] = out->write = 0;
    out->regs[N70C_MIDI_CTL / 4] = CONTROL;
    out->on = 1;
    return 1;
}

// Nothing plays: true once the FPGA has played what is queued.
static int drained(struct output *out, uint32_t read)
{
    if (!out->draining) {
        // The reader prefetches two words. Queue silence until the
        // final audible samples leave the interpolation taps.
        out->drain_end = (out->write + 16u) & RING_MASK;
        out->draining = 1;
        return 0;
    }
    return ((read - out->drain_end) & RING_MASK) < PL_MIDI_PCM_SIZE / 2u;
}

static void report_underruns(struct output *out, int playing, uint32_t read)
{
    uint32_t underruns = out->regs[N70C_MIDI_UNDER / 4];
    if (underruns == out->underruns)
        return;
    fprintf(stderr, "MIDI underruns %u: playing %d queued %u bytes; "
            "max loop %llu us, commands %llu us, render %llu us\n",
            underruns, playing, (out->write - read) & RING_MASK, (unsigned long long)out->gap_max,
            (unsigned long long)out->command_max, (unsigned long long)out->render_max);
    out->gap_max = out->command_max = out->render_max = 0;
    out->underruns = underruns;
}

// 0 if the core went away meanwhile
static int queue_slice(struct service *service, struct output *out, unsigned frames)
{
    int16_t pcm[MAX_SLICE * CHANNELS];
    uint64_t start = monotonic_us();
    render(service, pcm, frames);
    longest(&out->render_max, monotonic_us() - start);
    for (unsigned i = 0; i < frames * CHANNELS; i += 2) {
        out->ring[out->write / 4u] = (uint16_t)pcm[i] | (uint32_t)(uint16_t)pcm[i + 1] << 16;
        out->write = (out->write + 4u) & RING_MASK;
    }
    __sync_synchronize();
    if (!fpga_ready(out->gpi))
        return 0;
    out->regs[N70C_MIDI_WR / 4] = out->write;
    return 1;
}

// Until the phone stops or the core goes: no register is touched without a look at fpga_ready first.
static void play(struct service *service, struct output *out, const volatile struct n70st *monitor, unsigned frames)
{
    uint64_t last = monotonic_us();
    while (!g_stopping && monitor->magic == N70ST_MAGIC && monitor->state == N70ST_STATE_RUN &&
           fpga_ready(out->gpi)) {
        if (out->on && out->regs[N70C_MIDI_CTL / 4] != CONTROL)
            break;
        uint64_t begin = monotonic_us();
        if (out->on)
            longest(&out->gap_max, begin - last);
        last = begin;
        service->bus->heartbeat++;
        commands(service);
        collect_decoded(service);
        collect_retired(service);
        if (out->on)
            longest(&out->command_max, monotonic_us() - begin);
        int playing = any_playing(service);
        if (!out->on && !playing) {
            prepare_launch_mixer(service);
            nap();
            continue;
        }
        if (!fpga_ready(out->gpi))
            break;
        if (!out->on) {
            if (!switch_on(out))
                break;
            nap();
        }
        if (!fpga_ready(out->gpi))
            break;
        uint32_t read = out->regs[N70C_MIDI_RD / 4];
        if (playing) {
            out->draining = 0;
        } else if (drained(out, read)) {
            out->regs[N70C_MIDI_CTL / 4] = 0;
            out->on = out->draining = 0;
            continue;
        }
        report_underruns(out, playing, read);
        if (((out->write - read) & RING_MASK) >= QUEUE_BYTES)
            nap();
        else if (!queue_slice(service, out, frames))
            break;
    }
}

static volatile void *map(int mem, uint32_t pa, size_t size, int prot)
{
    void *p = mmap(NULL, size, prot, MAP_SHARED, mem, pa);
    if (p == MAP_FAILED) {
        perror("n70midid: map /dev/mem");
        exit(1);
    }
    return p;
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
    const int rw = PROT_READ | PROT_WRITE;
    const volatile uint32_t *manager = map(mem, PL_FPGAMGR_GPI & ~0xFFFu, 4096, PROT_READ);
    struct output out = {
        .gpi = manager + (PL_FPGAMGR_GPI & 0xFFFu) / 4u,
        .regs = map(mem, PL_FPGA_REGS_PA, 4096, rw),
        .ring = map(mem, PL_MIDI_PCM_BASE, PL_MIDI_PCM_SIZE, rw),
    };
    volatile struct n70_midi_bus *bus = map(mem, PL_MIDI_BUS_BASE, PL_MIDI_BUS_SIZE, rw);
    const volatile struct n70st *monitor = map(mem, PL_STATUS_BASE, 4096, PROT_READ);
    if (!fpga_ready(out.gpi) || out.regs[0] != N70C_MAGIC || (out.regs[N70C_MIDI_CTL / 4] & 1u) ||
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
    if (!fpga_ready(out.gpi)) {
        free(bank);
        fputs("n70midid: the FPGA core went away while the bank loaded\n", stderr);
        return 1;
    }
    static struct service service;
    service.bus = bus;
    service.bank_owner = load_bank(bank, (uint32_t)size);
    free(bank);  // The DLS loader owns the decoded instruments and samples.
    if (!service.bank_owner) {
        fputs("n70midid: the DLS bank did not load\n", stderr);
        return 1;
    }
    BAEMixer_MakeCurrent(service.bank_owner);
    unsigned frames = BAE_GetMaxSamplePerSlice();
    if (!frames || frames > MAX_SLICE || frames % 4u) {
        fprintf(stderr, "n70midid: unsupported mixer slice of %u frames\n", frames);
        return 1;
    }
    while (prepare_mixer(&service))
        ;
    if (start_worker(&service.worker)) {
        fputs("n70midid: could not start the audio decoder worker\n", stderr);
        return 1;
    }
    reserve_playback_cpu(frames);
    signal(SIGINT, terminate);
    signal(SIGTERM, terminate);
    for (unsigned i = 0; i < N70_MIDI_DATA_OFF / 4u; i++)
        ((volatile uint32_t *)bus)[i] = 0;
    __sync_synchronize();
    bus->magic = N70_MIDI_MAGIC;

    play(&service, &out, monitor, frames);

    bus->magic = 0;
    __sync_synchronize();
    if (out.on && fpga_ready(out.gpi))
        out.regs[N70C_MIDI_CTL / 4] = 0;
    stop_worker(&service.worker);
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        free(service.worker.job[i].bytes);
        free(service.worker.job[i].pcm.samples);
        close_player(&service, i);
    }
    for (unsigned i = 0; i < service.prepared_count; i++)
        delete_mixer(service.prepared[i]);
    delete_mixer(service.bank_owner);
    return 0;
}
