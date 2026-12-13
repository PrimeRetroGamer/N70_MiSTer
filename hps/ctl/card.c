// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE
#include "card.h"
#include "card_store.h"

#include <dirent.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/inotify.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define CARD_IDLE_MS   100u     // after this long without a request the worker polls less often
#define CARD_MARK_MS   1000u    // this long after its last write the phone's file updates are complete
#define CARD_SETTLE_MS 3000u    // folder changes: the card is reinserted after this long without another

struct worker {
    const char *path;
    volatile struct n70card_io *io;
    volatile uint32_t *shared;
    const volatile struct n70st *status;
    int (*core_ready)(void);
    void (*notice)(const char *text);
    struct card_store *card;
    uint32_t batch[N70CARD_BUFFER / sizeof(uint32_t)];
    uint32_t reads, writes;
    uint64_t last_write;
    bool started, inserted;
};

static uint64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + t.tv_nsec / 1000000u;
}

static bool attached(const struct worker *w)
{
    return !w->io->stop && (!w->core_ready || w->core_ready()) &&
           (!w->started || (w->status->magic == N70ST_MAGIC && w->status->state == N70ST_STATE_RUN));
}

// 1 if a request was served
static int request(struct worker *w)
{
    uint32_t sequence = w->io->request;
    if (sequence == w->io->response)
        return 0;
    __sync_synchronize();
    uint32_t lba = w->io->lba, count = w->io->count, op = w->io->op;
    int error = EINVAL;
    if (!w->card) {
        error = ENOMEDIUM;
    } else if (count && count <= N70CARD_BATCH && lba < N70CARD_SECTORS && count <= N70CARD_SECTORS - lba) {
        uint32_t words = count * N70CARD_SECTOR / sizeof(uint32_t);
        if (op == N70CARD_READ) {
            error = card_read(w->card, lba, count, w->batch) ? errno : 0;
            if (!error && attached(w))
                for (uint32_t i = 0; i < words; i++)
                    w->shared[i] = w->batch[i];
            if (!error)
                w->reads += count;
        } else if (op == N70CARD_WRITE) {
            for (uint32_t i = 0; i < words; i++)
                w->batch[i] = w->shared[i];
            __sync_synchronize();
            if (attached(w))
                error = card_write(w->card, lba, count, w->batch) ? errno : 0;
            if (!error) {
                w->writes += count;
                w->last_write = now_ms();
            }
        }
    }
    if (error)
        fprintf(stderr, "card: %s %u+%u: %s\n", op == N70CARD_WRITE ? "write" : "read", lba, count, strerror(error));
    if (attached(w)) {
        w->io->io_error = (uint32_t)error;
        __sync_synchronize();
        w->io->response = sequence;
    }
    return 1;
}

static int change_media(struct worker *w, bool insert, bool wait)
{
    if (!attached(w))
        return ECANCELED;
    if (insert)
        w->inserted = true;  // keep servicing the card even if the acknowledgement is delayed
    w->io->flags = insert && !card_writable(w->card) ? N70CARD_WP : 0;
    w->io->sectors = insert ? N70CARD_SECTORS : 0;
    uint32_t generation = w->io->media + 1u;
    __sync_synchronize();
    w->io->media = generation;
    if (!wait)
        return 0;
    uint64_t end = now_ms() + 2000u;
    while (w->io->media_ack != generation) {
        if (!attached(w))
            return ECANCELED;
        request(w);
        if (now_ms() >= end)
            return ETIMEDOUT;
        usleep(250);
    }
    __sync_synchronize();
    if (w->io->media_busy)
        return EBUSY;
    w->inserted = insert;
    return 0;
}

static int insert(struct worker *w, bool wait)
{
    if (w->card)
        return 0;
    w->card = card_open(w->path);
    if (!w->card && errno == ENOENT && (!mkdir(w->path, 0755) || errno == EEXIST))
        w->card = card_open(w->path);
    if (!w->card)
        return errno;
    int error = change_media(w, true, wait);
    if (error == ECANCELED) {
        card_close(w->card);
        w->card = NULL;
    }
    return error;
}

// Write the journal back and close the store. On failure the store stays open with its journal.
static int write_back(struct worker *w)
{
    if (card_commit(w->card)) {
        int error = errno;
        fprintf(stderr, "card: write-back failed (%s); the writes stay in the journal\n", strerror(error));
        return error;
    }
    card_close(w->card);
    w->card = NULL;
    return 0;
}

static int eject(struct worker *w)
{
    if (!w->card)
        return 0;
    int error = 0;
    if (w->inserted) {
        for (unsigned attempt = 0; attempt < 25; attempt++) {
            error = change_media(w, false, true);
            if (error != EBUSY)
                break;
            uint64_t until = now_ms() + 100u;
            while (attached(w) && now_ms() < until) {
                request(w);
                usleep(250);
            }
        }
    }
    if (error) {
        if (error == EBUSY)
            fprintf(stderr, "card: close applications using the memory card before ejecting\n");
        return error;
    }
    // The phone has dismounted the card: everything it wrote is complete.
    if (card_mark(w->card))
        return errno;
    return write_back(w);
}

static int command(struct worker *w, uint32_t op)
{
    switch (op) {
    case N70CARD_SYNC: return w->card && card_flush(w->card) ? errno : 0;
    case N70CARD_INSERT:
        // A failed eject retains its journal and can retry the export before attaching again.
        if (w->card && !w->inserted) {
            int error = eject(w);
            if (error)
                return error;
        }
        return insert(w, true);
    case N70CARD_EJECT: return eject(w);
    case N70CARD_REINSERT: {
        int error = eject(w);
        if (error) {
            if (w->card && !w->inserted)
                change_media(w, true, true);    // the write-back failed: give the phone its card back unchanged
            return error;
        }
        // Let the driver see removal and dismount the old E: before insertion.
        usleep(400000);
        return insert(w, true);
    }
    default: return EINVAL;
    }
}

// ---- Folder changes from the host (network share, ssh): the card is reinserted so the phone sees them ----
// Every folder of the card is watched; names starting with '.' are not part of the card (card_store.c scan).

#define WATCH_EVENTS (IN_CREATE | IN_DELETE | IN_MODIFY | IN_ATTRIB | IN_MOVED_FROM | IN_MOVED_TO)

static void watch_tree(int fd, const char *path, unsigned depth)
{
    if (inotify_add_watch(fd, path, WATCH_EVENTS | IN_ONLYDIR) < 0 || depth >= 16u)
        return;
    DIR *d = opendir(path);
    if (!d)
        return;
    for (struct dirent *e; (e = readdir(d));) {
        char sub[512];
        struct stat st;
        if (e->d_name[0] == '.' || (size_t)snprintf(sub, sizeof sub, "%s/%s", path, e->d_name) >= sizeof sub ||
            lstat(sub, &st) || !S_ISDIR(st.st_mode))
            continue;
        watch_tree(fd, sub, depth + 1u);
    }
    closedir(d);
}

// A new watch set (also drops events still queued, such as those of the worker's own write-back)
static void watch_reset(int *fd, const char *path)
{
    if (*fd >= 0)
        close(*fd);
    *fd = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    if (*fd < 0)
        perror("card: folder watch");
    else
        watch_tree(*fd, path, 0);
}

// true if the folder changed since the last call
static bool watch_changed(int *fd, const char *path)
{
    char buffer[4096] __attribute__((aligned(__alignof__(struct inotify_event))));
    bool changed = false, new_folder = false;
    ssize_t n;
    while (*fd >= 0 && (n = read(*fd, buffer, sizeof buffer)) > 0) {
        for (char *p = buffer; p < buffer + n;) {
            const struct inotify_event *e = (const void *)p;
            if ((e->mask & IN_Q_OVERFLOW) || (e->len && e->name[0] != '.')) {
                changed = true;
                new_folder |= (e->mask & (IN_ISDIR | IN_CREATE)) == (IN_ISDIR | IN_CREATE) ||
                              (e->mask & (IN_ISDIR | IN_MOVED_TO)) == (IN_ISDIR | IN_MOVED_TO);
            }
            p += sizeof *e + e->len;
        }
    }
    if (new_folder)
        watch_reset(fd, path);  // watch inside it too
    return changed;
}

int card_worker(const char *dir, volatile struct n70card_io *io, volatile uint32_t *buffer,
                const volatile struct n70st *status, int (*core_ready)(void), void (*notice)(const char *text))
{
    struct worker w = {.path = dir, .io = io, .shared = buffer, .status = status, .core_ready = core_ready,
                       .notice = notice};
    setvbuf(stdout, NULL, _IOLBF, 0);
    int error = insert(&w, false);
    if (error)
        fprintf(stderr, "card: %s: %s (slot left empty)\n", dir, strerror(error));
    if (!attached(&w)) {
        card_close(w.card);
        return 1;
    }
    __sync_synchronize();
    io->ready = N70CARD_MAGIC;
    int watch = -1;
    watch_reset(&watch, dir);
    // Poll every 250 us while the phone uses the card; after CARD_IDLE_MS without a request, every 2 ms. The
    // phone polls for completion, so an idle card only delays the first sector of the next burst by up to 2 ms.
    uint64_t boot_deadline = now_ms() + 16000u, last_request = now_ms(), changed_at = 0;
    bool told_busy = false;
    while (attached(&w)) {
        if (w.status->state == N70ST_STATE_RUN)
            w.started = true;
        else if (!w.started && now_ms() >= boot_deadline)
            break;
        if (request(&w))
            last_request = now_ms();
        uint32_t control = io->control;
        if (control != io->control_ack) {
            __sync_synchronize();
            error = command(&w, io->command);
            if (!attached(&w))
                break;
            io->control_error = (uint32_t)error;
            __sync_synchronize();
            io->control_ack = control;
            printf("card: command %u: %s (read %u, written %u sectors)\n", io->command,
                   error ? strerror(error) : "ok", w.reads, w.writes);
            if (io->command == N70CARD_REINSERT || io->command == N70CARD_INSERT)
                watch_reset(&watch, dir);
        }
        uint64_t now = now_ms();
        if (w.card && now - w.last_write >= CARD_MARK_MS && card_mark(w.card))
            perror("card: journal mark");
        if (watch_changed(&watch, dir))
            changed_at = now;
        if (changed_at && w.card && w.inserted && now - changed_at >= CARD_SETTLE_MS) {
            error = command(&w, N70CARD_REINSERT);
            printf("card: folder changed, reinsert: %s\n", error ? strerror(error) : "ok");
            if (error == EBUSY) {
                changed_at = now;   // the phone is using the card: try again later
                if (!told_busy && w.notice)
                    w.notice("Memory card in use.\nIts changes load when idle.");
                told_busy = true;
            } else {
                changed_at = 0;
                told_busy = false;
                if (!error && w.notice)
                    w.notice("Memory card refreshed");
            }
            watch_reset(&watch, dir);
        }
        usleep(now - last_request < CARD_IDLE_MS ? 250u : 2000u);
    }
    if (watch >= 0)
        close(watch);
    // The phone is gone (core change, stop): write back what it wrote up to its last mark.
    if (w.card)
        write_back(&w);
    card_close(w.card);
    printf("card: worker stopped (read %u, written %u sectors)\n", w.reads, w.writes);
    return 0;
}
