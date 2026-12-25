// SPDX-License-Identifier: GPL-3.0-or-later
// The journal (STATE_DIR/JOURNAL): what the folder held when the card was inserted, then the phone's sector writes
// since, each a record and its data. With the folder's list the card can be laid out again as it was, whatever
// happened to the folder meanwhile. A record with no sectors is a mark: the phone had finished its file updates
// there. A write-back takes only what came before the last mark, so a session that ended mid-update (power off,
// crash) loses the unfinished update instead of writing a half-changed folder table back.
// Sizes and names are made durable with syncfs: the exFAT driver of MiSTer's kernel leaves them in memory at fsync.
#define _GNU_SOURCE
#define _FILE_OFFSET_BITS 64

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "card_int.h"

uint64_t card_position(const struct card_store *c, uint32_t lba)
{
    const uint64_t *page = c->latest[lba / LOG_PAGE];
    return page ? page[lba % LOG_PAGE] : 0;
}

#define LOG_MAGIC 0x32434D4Eu
struct log_header { uint32_t magic, files; uint64_t bytes, checksum; };     // of the list that follows
struct log_file { uint64_t modified; uint32_t size; uint8_t is_dir, read_only, length; };       // and its path

static int index_space(struct card_store *c, uint32_t lba, uint32_t count)
{
    for (uint32_t i = lba / LOG_PAGE; i <= (lba + count - 1u) / LOG_PAGE; i++) {
        if (!c->latest[i]) {
            c->latest[i] = calloc(LOG_PAGE, sizeof *c->latest[i]);
            if (!c->latest[i])
                return -1;
        }
    }
    return 0;
}

static void index_set(struct card_store *c, uint32_t lba, uint32_t count, uint64_t offset)
{
    c->rewritten += card_first_written(c, lba, count, true);
    for (uint32_t i = 0; i < count; i++, lba++, offset += SECTOR)
        c->latest[lba / LOG_PAGE][lba % LOG_PAGE] = offset;
}

static uint32_t checksum(const struct log_record *r, const void *data)
{
    const uint32_t keys[] = {r->lba, r->count};
    return (uint32_t)card_hash(card_hash(HASH_START, keys, sizeof keys), data, r->count * SECTOR);
}

static void index_clear(struct card_store *c)
{
    for (uint32_t i = 0; i < SECTORS / LOG_PAGE; i++) {
        free(c->latest[i]);
        c->latest[i] = NULL;
    }
}

// Index the journal's records up to its last mark and cut off what follows.
int card_log_load(struct card_store *c)
{
    struct stat st;
    if (fstat(c->log, &st))
        return -1;
    uint64_t size = (uint64_t)st.st_size, pos = c->begin, marked = pos;
    uint8_t buffer[MAX_BATCH * SECTOR];
    while (pos + sizeof(struct log_record) <= size) {
        struct log_record r;
        if (card_io(c->log, &r, sizeof r, pos, 0))
            return -1;
        uint64_t next = pos + sizeof r + (uint64_t)r.count * SECTOR;
        if ((r.count ? !card_request_ok(r.lba, r.count) : r.lba != 0) || next > size)
            break;
        if (card_io(c->log, buffer, r.count * SECTOR, pos + sizeof r, 0))
            return -1;
        if (checksum(&r, buffer) != r.checksum)
            break;
        pos = next;
        if (!r.count)
            marked = pos;
    }
    index_clear(c);
    for (pos = c->begin; pos < marked;) {
        struct log_record r;
        if (card_io(c->log, &r, sizeof r, pos, 0))
            return -1;
        if (r.count) {
            if (index_space(c, r.lba, r.count))
                return -1;
            index_set(c, r.lba, r.count, pos + sizeof r);
        }
        pos += sizeof r + (uint64_t)r.count * SECTOR;
    }
    if (marked != size && (ftruncate(c->log, (off_t)marked) || syncfs(c->log)))
        return -1;
    c->end = c->marked = marked;
    return 0;
}

// The folder's list from a journal that holds writes. Without a whole list nothing can be done with it
static int list_read(struct card_store *c, int fd, uint64_t size)
{
    struct log_header head;
    if (size <= sizeof head)
        return 0;
    if (card_io(fd, &head, sizeof head, 0, 0))
        return -1;
    if (head.magic != LOG_MAGIC || head.files > MAX_ENTRIES || head.bytes > size - sizeof head) {
        printf("card: the last session's journal is not whole: dropped\n");
        return 0;
    }
    c->begin = sizeof head + head.bytes;
    if (c->begin == size)
        return 0;
    uint8_t *list = malloc(head.bytes + 1u), *p = list, *end = list + head.bytes;
    if (!list || card_io(fd, list, head.bytes, sizeof head, 0)) {
        free(list);
        return -1;
    }
    if (card_hash(HASH_START, list, head.bytes) != head.checksum) {
        printf("card: the last session's journal is damaged: dropped\n");
        free(list);
        return 0;
    }
    int rc = 0;
    for (uint32_t i = 0; !rc && i < head.files; i++) {
        struct log_file f;
        struct source s = {0};
        if ((size_t)(end - p) < sizeof f || (memcpy(&f, p, sizeof f), f.length >= sizeof s.fat.path) ||
            (size_t)(end - p) - sizeof f < f.length) {
            rc = fail(EIO);
            break;
        }
        memcpy(s.fat.path, p + sizeof f, f.length);
        s.fat.size = f.size;
        s.fat.is_dir = f.is_dir;
        s.fat.read_only = f.read_only;
        s.modified = f.modified;
        p += sizeof f + f.length;
        rc = card_source_add(c, &s);
    }
    free(list);
    c->replay = !rc;
    return rc;
}

// Before the folder is read: opens the journal. One that holds writes brings the folder's list of its time (replay)
int card_log_open(struct card_store *c)
{
    if (c->state < 0)
        return 0;
    struct stat st;
    if (fstat(c->root, &st))
        return -1;
    bool writable = st.st_mode & 0222;
    int fd = -1;
    if (writable) {
        fd = openat(c->state, JOURNAL, O_RDWR | O_CREAT | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC, 0600);
        writable = fd >= 0 || (errno != EROFS && errno != EACCES);
    }
    if (!writable)
        fd = openat(c->state, JOURNAL, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return !writable && errno == ENOENT ? 0 : -1;
    c->log = fd;
    if (fstat(fd, &st) || st.st_dev != c->device || !S_ISREG(st.st_mode) || st.st_nlink != 1)
        return fail(EINVAL);
    if (list_read(c, fd, (uint64_t)st.st_size))
        return -1;
    if (!writable && c->replay)
        return fail(EROFS);
    c->writable = writable;
    return 0;
}

// Once the card is laid out: reads the last session's journal, or starts a new one with the folder's list
int card_log_start(struct card_store *c)
{
    if (!c->writable)
        return 0;
    if (c->replay)
        return card_log_load(c);
    struct log_header head = {LOG_MAGIC, (uint32_t)c->n, 0, 0};
    uint8_t *list = malloc(c->n * (sizeof(struct log_file) + sizeof c->src->fat.path) + 1u), *p = list;
    if (!list)
        return -1;
    for (size_t i = 0; i < c->n; i++) {
        const struct source *s = &c->src[i];
        struct log_file f = {s->modified, s->fat.size, s->fat.is_dir, s->fat.read_only, (uint8_t)strlen(s->fat.path)};
        memcpy(p, &f, sizeof f);
        memcpy(p + sizeof f, s->fat.path, f.length);
        p += sizeof f + f.length;
    }
    head.bytes = (uint64_t)(p - list);
    head.checksum = card_hash(HASH_START, list, head.bytes);
    int rc = ftruncate(c->log, 0) || card_io(c->log, &head, sizeof head, 0, 1) ||
             card_io(c->log, list, head.bytes, sizeof head, 1) || syncfs(c->log) ? -1 : 0;
    free(list);
    c->begin = c->end = c->marked = sizeof head + head.bytes;
    return rc;
}

int card_write(struct card_store *c, uint32_t lba, uint32_t count, const void *data)
{
    if (!card_request_ok(lba, count))
        return fail(EINVAL);
    if (!card_writable(c))
        return fail(EROFS);
    // Formatting would replace the folder's geometry and can affect every file.
    if (!lba && memcmp(data, c->meta[0], SECTOR))
        return fail(EROFS);
    for (size_t i = card_first_extent(c, lba); i < c->extent_count && c->extents[i].lba < lba + count; i++) {
        const struct extent *e = &c->extents[i];
        if (e->lba + e->blocks > lba && c->src[e->index].fat.read_only)
            return fail(EROFS);
    }
    struct log_record r = {lba, count, 0};
    r.checksum = checksum(&r, data);
    uint64_t pos = c->end + sizeof r, end = pos + count * SECTOR;
    if (end + sizeof r > LOG_LIMIT)         // with room for the mark after it
        return fail(EFBIG);
    // The write-back makes each new or changed file beside the journal, so the host must keep the journal's size, that
    // of the folder's files the phone writes into, and the margin free. Otherwise the phone gets a write error (card.c
    // explains on the OSD).
    // The host is rechecked after each MiB of journal, and after a refusal at every write.
    if (!c->space_known || end > c->space_end + (1u << 20)) {
        if (card_host_free(c->log, &c->space_free))
            return -1;
        c->space_end = c->end;
        c->space_known = true;
    }
    if (c->space_free < (end - c->space_end) + end + c->rewritten + card_first_written(c, lba, count, false) +
                        HOST_MARGIN) {
        c->space_known = false;             // recheck next time: the host may have room by then
        return fail(ENOSPC);
    }
    if (index_space(c, lba, count))
        return -1;
    uint8_t record[sizeof r + MAX_BATCH * SECTOR];
    memcpy(record, &r, sizeof r);
    memcpy(record + sizeof r, data, count * SECTOR);
    if (card_io(c->log, record, sizeof r + count * SECTOR, c->end, 1)) {
        int error = errno;
        if (ftruncate(c->log, (off_t)c->end))
            c->poisoned = true;
        return fail(error);
    }
    index_set(c, lba, count, pos);
    c->end = end;
    c->dirty = true;
    return 0;
}

int card_flush(struct card_store *c)
{
    if (c->poisoned)
        return fail(EIO);
    if (c->dirty && syncfs(c->log))
        return -1;
    c->dirty = false;
    return 0;
}

int card_mark(struct card_store *c)
{
    if (c->end == c->marked)
        return 0;
    if (c->poisoned)
        return fail(EIO);
    struct log_record r = {0, 0, 0};
    r.checksum = checksum(&r, NULL);
    if (card_io(c->log, &r, sizeof r, c->end, 1) || syncfs(c->log)) {
        int error = errno;
        if (ftruncate(c->log, (off_t)c->end))
            c->poisoned = true;
        return fail(error);
    }
    c->end = c->marked = c->end + sizeof r;
    c->dirty = false;
    return 0;
}
