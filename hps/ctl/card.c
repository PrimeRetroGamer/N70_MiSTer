// SPDX-License-Identifier: GPL-3.0-or-later
// The memory card worker, a separate process (card_start.c). It serves the monitor's SD model
// (hps/mon/mmc.c) from card_store.c, reinserts the card when the folder changes on the MiSTer,
// and writes the phone's changes back into the folder when the phone goes.
#define _GNU_SOURCE

#include <dirent.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/inotify.h>
#include <sys/stat.h>
#include <unistd.h>
#include "card.h"
#include "card_store.h"
#include "ctl.h"

#define CARD_IDLE_MS   100u     // after this long without a request the worker polls less often
#define CARD_MARK_MS   1000u    // this long after its last write the phone's file updates are complete
#define CARD_SETTLE_MS 3000u    // folder changes: the card is reinserted after this long without another
#define CARD_START_MS  15000u   // the loading bar would replace a message sooner after the start

#define NOT_WRITTEN "Memory card not saved yet.\nIt is tried again\nat the next start."
#define NO_ROOM     "SD card too full to save\nthe card changes. Make room\noutside the memcard folder."
#define NOT_OPENED  "Memory card can't be opened.\nLog: " F_CARD_LOG
#define LEFT_OUT    "Card: some names don't fit.\nThey will be lost.\nLog: " F_CARD_LOG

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
    bool inserted_once;     // a card was inserted this session
    unsigned left_said;     // entries left out at the last write-back; noted again only if more
    bool full_said;         // the note that writes are refused was shown
    const char *note;       // to be shown at note_at
    uint64_t note_at;
};

static bool core_there(const struct worker *w) { return !w->core_ready || w->core_ready(); }

static bool attached(const struct worker *w)
{
    return !w->io->stop && core_there(w) &&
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
                w->last_write = mono_ms();
            } else if ((error == ENOSPC || error == EFBIG) && !w->full_said && w->notice) {
                w->full_said = true;    // once until a write-back; the phone now sees write errors
                w->notice(error == ENOSPC ? "MiSTer SD card full.\nPhone card writes stopped." :
                          "Too many card changes.\nReinsert the memory card\nto save them.");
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
    uint64_t end = mono_ms() + 2000u;
    while (w->io->media_ack != generation) {
        if (!attached(w))
            return ECANCELED;
        request(w);
        if (mono_ms() >= end)
            return ETIMEDOUT;
        usleep(250);
    }
    __sync_synchronize();
    if (w->io->media_busy)
        return EBUSY;
    w->inserted = insert;
    return 0;
}

static const char *not_written(int error) { return error == ENOSPC ? NO_ROOM : NOT_WRITTEN; }

static void tell_later(struct worker *w, const char *note, uint32_t ms)
{
    w->note = note;
    w->note_at = mono_ms() + ms;
}

static void tell(struct worker *w)
{
    if (w->note && w->notice)
        w->notice(w->note);
    w->note = NULL;
}

static int insert(struct worker *w, bool wait)
{
    if (w->card)
        return 0;
    // Inserts after the first get a new serial (card_renew_serial): the phone may remember the card differently.
    if (w->inserted_once && card_renew_serial(w->path))
        perror("card: new volume serial");
    w->card = card_open(w->path);
    if (!w->card && errno == ENOENT && (!mkdir(w->path, 0755) || errno == EEXIST))
        w->card = card_open(w->path);
    if (!w->card) {
        int error = errno;
        tell_later(w, error == ENOSPC ? NO_ROOM : NOT_OPENED, w->inserted_once ? 0 : CARD_START_MS);
        return error;
    }
    if (card_unsaved(w->card) || card_left_out(w->card))
        tell_later(w, card_unsaved(w->card) ? not_written(card_unsaved(w->card)) : LEFT_OUT,
                   w->inserted_once ? 0 : CARD_START_MS);
    w->inserted_once = true;
    w->full_said = false;
    int error = change_media(w, true, wait);
    if (error == ECANCELED) {
        card_close(w->card);
        w->card = NULL;
    }
    return error;
}

// Write the journal back and close the store. On failure the store stays open if it still has its journal.
static int write_back(struct worker *w)
{
    if (card_commit(w->card)) {
        int error = errno;
        fprintf(stderr, "card: write-back failed (%s); it is tried again\n", strerror(error));
        tell_later(w, not_written(error), 0);
        if (!card_writable(w->card)) {      // it has begun and can only be finished: the next open goes on with it
            card_close(w->card);
            w->card = NULL;
        }
        return error;
    }
    w->note = NULL;         // an earlier failure is settled, and the journal is empty again
    w->full_said = false;
    unsigned left = card_left_out(w->card);
    if (left > w->left_said)
        tell_later(w, LEFT_OUT, 0);
    w->left_said = left;    // if it drops, a later rise is noted again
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
            uint64_t until = mono_ms() + 100u;
            while (attached(w) && mono_ms() < until) {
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
        if (error && w->card) {
            if (!w->inserted)
                change_media(w, true, true);    // the write-back can't begin: give the phone its card back unchanged
            return error;
        }
        if (error)
            w->note = NULL;                     // the insert goes on with the write-back and says how it is then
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
    uint64_t boot_deadline = mono_ms() + 16000u, last_request = mono_ms(), changed_at = 0;
    bool told_busy = false;
    while (attached(&w)) {
        if (w.status->state == N70ST_STATE_RUN)
            w.started = true;
        else if (!w.started && mono_ms() >= boot_deadline)
            break;
        if (request(&w))
            last_request = mono_ms();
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
            if (io->command == N70CARD_REINSERT && w.notice)    // the OSD's item
                w.notice(error == EBUSY ? "Card busy.\nTry again when idle." :
                         error ? "Card reinsert failed.\nLog: " F_CARD_LOG : "Card reinserted.");
            if (io->command == N70CARD_REINSERT || io->command == N70CARD_INSERT)
                watch_reset(&watch, dir);
        }
        uint64_t now = mono_ms();
        if (w.note && now >= w.note_at)
            tell(&w);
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
                    w.notice("Card busy.\nReloads when idle.");
                told_busy = true;
            } else {
                changed_at = 0;
                told_busy = false;
                if (!error && w.notice)
                    w.notice("Card refreshed.");
            }
            watch_reset(&watch, dir);
        }
        usleep(now - last_request < CARD_IDLE_MS ? 250u : 2000u);
    }
    if (watch >= 0)
        close(watch);
    // The phone is gone: write back up to the last mark. If it shut itself down, all its writes are complete and
    // marked; after a core change, stop or fault, what came after the last mark may be half done.
    if (w.card && core_there(&w) && w.status->restart_req && card_mark(w.card))
        perror("card: journal mark");
    if (w.card)
        write_back(&w);
    tell(&w);
    card_close(w.card);
    printf("card: worker stopped (read %u, written %u sectors)\n", w.reads, w.writes);
    return 0;
}
