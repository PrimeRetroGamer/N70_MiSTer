// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE
#define _FILE_OFFSET_BITS 64
#include "card_store.h"
#include "n70_fat.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define SECTOR N70CARD_SECTOR
#define SECTORS N70CARD_SECTORS
#define FAT_SECTORS N70_FAT_SECTORS
#define ROOT_SECTORS N70_ROOT_SECTORS
#define ROOT_LBA N70_ROOT_LBA
#define DATA_LBA N70_DATA_LBA
#define MAX_BATCH N70CARD_BATCH
#define CLUSTER (N70_CLUSTER_SECTORS * SECTOR)
#define PAGE 2048u
#define LOG_PAGE 1024u
#define MAX_ENTRIES 32768u
#define MAX_DEPTH 16
#define STATE_DIR ".n70-storage"
#define JOURNAL "pending"
#define COMMIT "publishing"
#define LOG_MAGIC 0x31434d4eu
#define LOG_LIMIT ((uint64_t)SECTORS * SECTOR * 2u)
#define PLAN_LINE_MIN 11u      // "0 0 0 0 0 a": a line of the write-back's plan ("paths")
#define PLAN_LINE_MAX 256u
#define HASH_START UINT64_C(14695981039346656037)

struct source {
    struct n70_entry fat;
    struct stat identity;
};

struct extent {
    uint32_t lba, blocks;
    size_t index;
};

struct card_store {
    int root, state, log, cached_fd;
    dev_t device;
    size_t cached_index;
    struct source *src;
    size_t n, cap;
    struct extent *extents;
    size_t extent_count;
    uint8_t **meta;
    uint64_t **latest;
    uint64_t end, marked;   // journal offsets: its end, and the end of its last mark
    bool dirty, poisoned, writable;
};

// The journal (STATE_DIR/JOURNAL) is a header and the phone's sector writes since the card was inserted, each a
// record and its data. A record with no sectors is a mark: the phone had finished its file updates there. A write-back
// takes only what came before the last mark, so a session that ended mid-update (power off, crash) loses the unfinished
// update instead of writing a half-changed folder table back.
// Sizes and names are made durable with syncfs: the exFAT driver of MiSTer's kernel leaves them in memory at fsync.
struct log_header { uint32_t magic, sectors; uint64_t fingerprint; };
struct log_record { uint32_t lba, count, checksum; };

static int fail(int error)
{
    errno = error;
    return -1;
}

static uint32_t le(const uint8_t *p, unsigned bytes)
{
    uint32_t value = 0;
    while (bytes)
        value = (value << 8) | p[--bytes];
    return value;
}

static int valid_name(const char *name)
{
    size_t n = strlen(name);
    if (!n || n > 199 || name[0] == '.' || name[n - 1] == '.' || name[n - 1] == ' ')
        return 0;
    for (const unsigned char *p = (const unsigned char *)name; *p; p++)
        if (*p < 32 || *p == 127 || strchr("/\\:\"<>|?*", *p))
            return 0;
    size_t stem = strcspn(name, ".");
    static const char *const reserved[] = {"CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5",
                                          "COM6", "COM7", "COM8", "COM9", "LPT1", "LPT2", "LPT3", "LPT4",
                                          "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"};
    for (size_t i = 0; i < sizeof reserved / sizeof *reserved; i++)
        if (stem == strlen(reserved[i]) && !strncasecmp(name, reserved[i], stem))
            return 0;
    return 1;
}

// Every intermediate component is opened as a directory without following links.
static int parent_of(int root, const char *path, char name[200])
{
    char copy[sizeof ((struct n70_entry *)0)->path];
    if (strlen(path) >= sizeof copy)
        return fail(ENAMETOOLONG);
    strcpy(copy, path);
    struct stat root_st;
    if (fstat(root, &root_st))
        return -1;
    int fd = dup(root);
    if (fd < 0)
        return -1;
    char *part = copy;
    for (;;) {
        char *end = strchr(part, '/');
        if (end)
            *end = 0;
        if (!valid_name(part)) {
            close(fd);
            return fail(EINVAL);
        }
        if (!end) {
            strcpy(name, part);
            return fd;
        }
        int next = openat(fd, part, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        close(fd);
        if (next < 0)
            return -1;
        struct stat st;
        if (fstat(next, &st) || st.st_dev != root_st.st_dev) {
            close(next);
            return fail(EXDEV);
        }
        fd = next;
        part = end + 1;
    }
}

static int scan(struct card_store *c, int dir, const char *prefix, unsigned depth)
{
    int copy = openat(dir, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (copy < 0)
        return -1;
    DIR *d = fdopendir(copy);
    if (!d) {
        close(copy);
        return -1;
    }
    int rc = 0;
    while (!rc) {
        errno = 0;
        struct dirent *entry = readdir(d);
        if (!entry) {
            rc = errno ? -1 : 0;
            break;
        }
        if (entry->d_name[0] == '.')
            continue;
        struct stat st;
        if (fstatat(dir, entry->d_name, &st, AT_SYMLINK_NOFOLLOW)) {
            rc = -1;
            break;
        }
        if (st.st_dev != c->device || (!S_ISDIR(st.st_mode) && (!S_ISREG(st.st_mode) || st.st_nlink != 1))) {
            fprintf(stderr, "card: ignoring mount, link or special file %s\n", entry->d_name);
            continue;
        }
        struct source item = {0};
        int length = snprintf(item.fat.path, sizeof item.fat.path, "%s%s%s", prefix, *prefix ? "/" : "",
                              entry->d_name);
        if (!valid_name(entry->d_name) || length >= (int)sizeof item.fat.path || depth >= MAX_DEPTH ||
            c->n == MAX_ENTRIES || st.st_size > (off_t)SECTORS * SECTOR) {
            fprintf(stderr, "card: cannot represent %s\n", entry->d_name);
            rc = fail(EINVAL);
            break;
        }
        item.identity = st;
        item.fat.is_dir = S_ISDIR(st.st_mode);
        item.fat.size = item.fat.is_dir ? 0u : (uint32_t)st.st_size;
        item.fat.read_only = !(st.st_mode & 0222);
        if (c->n == c->cap) {
            size_t cap = c->cap ? c->cap * 2u : 128u;
            struct source *items = realloc(c->src, cap * sizeof *items);
            if (!items) {
                rc = -1;
                break;
            }
            c->src = items;
            c->cap = cap;
        }
        c->src[c->n++] = item;
        if (item.fat.is_dir) {
            int sub = openat(dir, entry->d_name, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
            rc = sub < 0 ? -1 : scan(c, sub, item.fat.path, depth + 1u);
            if (sub >= 0)
                close(sub);
        }
    }
    closedir(d);
    return rc;
}

static int source_order(const void *av, const void *bv)
{
    const struct source *a = av, *b = bv;
    return strcmp(a->fat.path, b->fat.path);
}

static int source_folded(const void *av, const void *bv)
{
    const struct source *a = av, *b = bv;
    return strcasecmp(a->fat.path, b->fat.path);
}

static int source_count(void *src) { return (int)((struct card_store *)src)->n; }
static const struct n70_entry *source_item(void *src, int i) { return &((struct card_store *)src)->src[i].fat; }

static int file_map(void *src, int i, uint64_t off)
{
    struct card_store *c = src;
    uint32_t blocks = (c->src[i].fat.size + SECTOR - 1u) / SECTOR;
    c->extents[c->extent_count++] = (struct extent){(uint32_t)(off / SECTOR), blocks, (size_t)i};
    return 0;
}

static int metadata(void *ctx, uint64_t off, const void *data, uint32_t len)
{
    struct card_store *c = ctx;
    const uint8_t *p = data;
    if (off + len > (uint64_t)SECTORS * SECTOR || off % SECTOR || len % SECTOR)
        return fail(EINVAL);
    while (len) {
        uint32_t in = (uint32_t)(off % PAGE), n = PAGE - in;
        if (n > len)
            n = len;
        unsigned i = (unsigned)(off / PAGE);
        uint32_t nonzero = 0;
        while (nonzero < n && !p[nonzero])
            nonzero++;
        if (nonzero < n && !c->meta[i]) {
            c->meta[i] = calloc(1, PAGE);
            if (!c->meta[i])
                return -1;
        }
        if (c->meta[i])
            memcpy(c->meta[i] + in, p, n);
        off += n;
        len -= n;
        p += n;
    }
    return 0;
}

static int identity_matches(const struct stat *a, const struct stat *b)
{
    return a->st_dev == b->st_dev && a->st_ino == b->st_ino && a->st_mode == b->st_mode &&
           (S_ISDIR(a->st_mode) || (a->st_nlink == b->st_nlink && a->st_size == b->st_size &&
            a->st_mtim.tv_sec == b->st_mtim.tv_sec && a->st_mtim.tv_nsec == b->st_mtim.tv_nsec &&
            a->st_ctim.tv_sec == b->st_ctim.tv_sec && a->st_ctim.tv_nsec == b->st_ctim.tv_nsec));
}

static int io(int fd, void *data, size_t bytes, uint64_t pos, int output)
{
    uint8_t *p = data;
    while (bytes) {
        ssize_t n = output ? pwrite(fd, p, bytes, (off_t)pos) : pread(fd, p, bytes, (off_t)pos);
        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0)
            return n < 0 ? -1 : fail(EIO);
        bytes -= (size_t)n;
        p += n;
        pos += (uint64_t)n;
    }
    return 0;
}

static uint64_t hash(uint64_t value, const void *data, size_t n)
{
    const uint8_t *p = data;
    while (n--)
        value = (value ^ *p++) * UINT64_C(1099511628211);
    return value;
}

static uint64_t fingerprint(const struct card_store *c)
{
    uint64_t value = HASH_START;
    for (size_t i = 0; i < c->n; i++) {
        const struct source *s = &c->src[i];
        uint64_t fields[] = {s->fat.size, s->fat.is_dir, s->fat.read_only,
                             s->fat.is_dir ? 0u : (uint64_t)s->identity.st_mtim.tv_sec,
                             s->fat.is_dir ? 0u : (uint64_t)s->identity.st_mtim.tv_nsec};
        value = hash(value, s->fat.path, strlen(s->fat.path) + 1u);
        value = hash(value, fields, sizeof fields);
    }
    return value;
}

static uint64_t position(const struct card_store *c, uint32_t lba)
{
    const uint64_t *page = c->latest[lba / LOG_PAGE];
    return page ? page[lba % LOG_PAGE] : 0;
}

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
    for (uint32_t i = 0; i < count; i++, lba++, offset += SECTOR)
        c->latest[lba / LOG_PAGE][lba % LOG_PAGE] = offset;
}

static uint32_t checksum(const struct log_record *r, const void *data)
{
    const uint32_t keys[] = {r->lba, r->count};
    return (uint32_t)hash(hash(HASH_START, keys, sizeof keys), data, r->count * SECTOR);
}

static int valid_request(uint32_t lba, uint32_t count)
{
    return count && count <= MAX_BATCH && lba < SECTORS && count <= SECTORS - lba;
}

static int finish_stage(struct card_store *c);

// STATE_DIR: created and locked for this store. A write-back that a power cut interrupted is settled first, so the
// folder scanned next is whole.
static int state_open(struct card_store *c)
{
    struct stat st;
    if (fstat(c->root, &st))
        return -1;
    if (!(st.st_mode & 0222) && fstatat(c->root, STATE_DIR, &st, AT_SYMLINK_NOFOLLOW))
        return errno == ENOENT ? 0 : -1;    // a read-only folder without journal: a read-only card
    if (mkdirat(c->root, STATE_DIR, 0700) && errno != EEXIST)
        return errno == EROFS || errno == EACCES ? 0 : -1;
    c->state = openat(c->root, STATE_DIR, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (c->state < 0)
        return -1;
    if (fstat(c->state, &st) || st.st_dev != c->device)
        return fail(EXDEV);
    // Keep ownership even when the journal has to be replaced after a commit.
    if (flock(c->state, LOCK_EX | LOCK_NB))
        return -1;
    return finish_stage(c);
}

static void index_clear(struct card_store *c)
{
    for (uint32_t i = 0; i < SECTORS / LOG_PAGE; i++) {
        free(c->latest[i]);
        c->latest[i] = NULL;
    }
}

// Index the journal's records up to its last mark and cut off what follows (see struct log_header).
static int log_load(struct card_store *c)
{
    struct stat st;
    if (fstat(c->log, &st))
        return -1;
    uint64_t size = (uint64_t)st.st_size, pos = sizeof(struct log_header), marked = pos;
    uint8_t buffer[MAX_BATCH * SECTOR];
    while (pos + sizeof(struct log_record) <= size) {
        struct log_record r;
        if (io(c->log, &r, sizeof r, pos, 0))
            return -1;
        uint64_t next = pos + sizeof r + (uint64_t)r.count * SECTOR;
        if ((r.count ? !valid_request(r.lba, r.count) : r.lba != 0) || next > size)
            break;
        if (io(c->log, buffer, r.count * SECTOR, pos + sizeof r, 0))
            return -1;
        if (checksum(&r, buffer) != r.checksum)
            break;
        pos = next;
        if (!r.count)
            marked = pos;
    }
    index_clear(c);
    for (pos = sizeof(struct log_header); pos < marked;) {
        struct log_record r;
        if (io(c->log, &r, sizeof r, pos, 0))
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

static int log_open(struct card_store *c)
{
    if (c->state < 0)
        return 0;
    struct stat st;
    if (fstat(c->root, &st))
        return -1;
    if (!(st.st_mode & 0222)) {
        if (fstatat(c->state, JOURNAL, &st, AT_SYMLINK_NOFOLLOW))
            return errno == ENOENT ? 0 : -1;
        return S_ISREG(st.st_mode) && st.st_size <= (off_t)sizeof(struct log_header) ? 0 : fail(EROFS);
    }
    struct log_header expected = {LOG_MAGIC, SECTORS, fingerprint(c)}, found;
    c->log = openat(c->state, JOURNAL, O_RDWR | O_CREAT | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC, 0600);
    if (c->log < 0) {
        int error = errno;
        if (error == EROFS || error == EACCES) {
            if (fstatat(c->state, JOURNAL, &st, AT_SYMLINK_NOFOLLOW))
                return errno == ENOENT ? 0 : -1;
            if (S_ISREG(st.st_mode) && st.st_size <= (off_t)sizeof(struct log_header))
                return 0;
        }
        return fail(error);
    }
    if (fstat(c->log, &st) || st.st_dev != c->device || !S_ISREG(st.st_mode) || st.st_nlink != 1 ||
        (uint64_t)st.st_size > LOG_LIMIT)
        return fail(EINVAL);
    c->writable = true;
    if (st.st_size >= (off_t)sizeof found) {
        if (io(c->log, &found, sizeof found, 0, 0))
            return -1;
        if (!memcmp(&found, &expected, sizeof found))
            return log_load(c);
    }
    // A journal written against other folder contents cannot be applied: its sectors point into the old layout.
    // The folder as it is now wins and the card starts with a fresh journal.
    if (st.st_size > (off_t)sizeof found)
        printf("card: the folder changed after the last session; its unsaved card writes (%llu KiB) are dropped\n",
               (unsigned long long)(st.st_size - (off_t)sizeof found + 1023) / 1024u);
    if (ftruncate(c->log, 0) || io(c->log, &expected, sizeof expected, 0, 1) || syncfs(c->log))
        return -1;
    c->end = c->marked = sizeof expected;
    return 0;
}

static struct card_store *card_open_once(const char *folder)
{
    struct card_store *c = calloc(1, sizeof *c);
    if (!c)
        return NULL;
    c->root = c->state = c->log = c->cached_fd = -1;
    c->root = open(folder, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    struct stat st;
    if (c->root < 0 || fstat(c->root, &st))
        goto failed;
    c->device = st.st_dev;
    if (state_open(c) || scan(c, c->root, "", 0))
        goto failed;
    if (c->n) {
        qsort(c->src, c->n, sizeof *c->src, source_folded);
        for (size_t i = 1; i < c->n; i++) {
            if (!source_folded(&c->src[i - 1], &c->src[i])) {
                errno = EEXIST;
                goto failed;
            }
        }
        qsort(c->src, c->n, sizeof *c->src, source_order);
    }
    c->extents = calloc(c->n ? c->n : 1u, sizeof *c->extents);
    c->meta = calloc(SECTORS * SECTOR / PAGE, sizeof *c->meta);
    c->latest = calloc(SECTORS / LOG_PAGE, sizeof *c->latest);
    if (!c->extents || !c->meta || !c->latest)
        goto failed;
    struct n70_report report;
    const struct n70_src_ops ops = {source_count, source_item};
    const struct n70_sink sink = {metadata, c};
    if (n70_fat_folder(&ops, c, &sink, file_map, &report)) {
        fprintf(stderr, "card: %s\n", report.err);
        errno = EINVAL;
        goto failed;
    }
    if (log_open(c))
        goto failed;
    printf("card: %u files, %u folders, 1 GiB%s\n", report.files, report.dirs, c->writable ? "" : " (read-only)");
    return c;

failed: {
        int error = errno;
        card_close(c);
        errno = error;
        return NULL;
    }
}

struct card_store *card_open(const char *folder)
{
    struct card_store *c = card_open_once(folder);
    if (!c || c->end == sizeof(struct log_header) || !c->writable)
        return c;
    // A session that ended without a write-back (power off, crash) left its writes in the journal: write them back
    // and open the folder again. If that fails the card keeps its journal, so the phone still sees its own files.
    printf("card: writing back the last session's card writes\n");
    if (card_commit(c)) {
        perror("card: write-back");
        return c;
    }
    card_close(c);
    return card_open_once(folder);
}

void card_close(struct card_store *c)
{
    if (!c)
        return;
    if (c->cached_fd >= 0)
        close(c->cached_fd);
    if (c->log >= 0)
        close(c->log);
    if (c->state >= 0)
        close(c->state);
    if (c->root >= 0)
        close(c->root);
    if (c->meta)
        for (uint32_t i = 0; i < SECTORS * SECTOR / PAGE; i++)
            free(c->meta[i]);
    if (c->latest)
        for (uint32_t i = 0; i < SECTORS / LOG_PAGE; i++)
            free(c->latest[i]);
    free(c->meta);
    free(c->latest);
    free(c->src);
    free(c->extents);
    free(c);
}

int card_writable(const struct card_store *c) { return c->writable && !c->poisoned; }

static int host_read(struct card_store *c, size_t i, void *buffer, uint32_t bytes, uint64_t offset)
{
    if (c->cached_fd < 0 || c->cached_index != i) {
        if (c->cached_fd >= 0)
            close(c->cached_fd);
        c->cached_fd = -1;
        char name[200];
        int parent = parent_of(c->root, c->src[i].fat.path, name);
        if (parent < 0)
            return -1;
        c->cached_fd = openat(parent, name, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
        close(parent);
        if (c->cached_fd < 0)
            return -1;
        c->cached_index = i;
    }
    struct stat st;
    if (fstat(c->cached_fd, &st) || !identity_matches(&st, &c->src[i].identity))
        return fail(ESTALE);
    return io(c->cached_fd, buffer, bytes, offset, 0);
}

static size_t first_extent(const struct card_store *c, uint32_t lba)
{
    size_t lo = 0, hi = c->extent_count;
    while (lo < hi) {
        size_t mid = lo + (hi - lo) / 2u;
        const struct extent *e = &c->extents[mid];
        if (e->lba + e->blocks <= lba)
            lo = mid + 1u;
        else
            hi = mid;
    }
    return lo;
}

static int base_read(struct card_store *c, uint32_t lba, uint32_t count, uint8_t *buffer)
{
    size_t lo = first_extent(c, lba);
    while (count) {
        const struct extent *e = lo < c->extent_count ? &c->extents[lo] : NULL;
        if (e && lba >= e->lba) {
            uint32_t n = e->lba + e->blocks - lba;
            if (n > count)
                n = count;
            uint32_t off = (lba - e->lba) * SECTOR, bytes = c->src[e->index].fat.size - off;
            if (bytes > n * SECTOR)
                bytes = n * SECTOR;
            if (host_read(c, e->index, buffer, bytes, off))
                return -1;
            memset(buffer + bytes, 0, n * SECTOR - bytes);
            lba += n;
            buffer += n * SECTOR;
            count -= n;
            if (lba == e->lba + e->blocks)
                lo++;
            continue;
        }
        const uint8_t *page = c->meta[lba / (PAGE / SECTOR)];
        if (page)
            memcpy(buffer, page + lba % (PAGE / SECTOR) * SECTOR, SECTOR);
        else
            memset(buffer, 0, SECTOR);
        lba++;
        buffer += SECTOR;
        count--;
    }
    return 0;
}

int card_read(struct card_store *c, uint32_t lba, uint32_t count, void *data)
{
    if (!valid_request(lba, count))
        return fail(EINVAL);
    uint8_t *p = data;
    while (count) {
        uint64_t pos = position(c, lba);
        uint32_t n = 1;
        while (n < count && position(c, lba + n) == (pos ? pos + n * SECTOR : 0))
            n++;
        if (pos ? io(c->log, p, n * SECTOR, pos, 0) : base_read(c, lba, n, p))
            return -1;
        p += n * SECTOR;
        lba += n;
        count -= n;
    }
    return 0;
}

int card_write(struct card_store *c, uint32_t lba, uint32_t count, const void *data)
{
    if (!valid_request(lba, count))
        return fail(EINVAL);
    if (!card_writable(c))
        return fail(EROFS);
    // Formatting would replace the folder's geometry and can affect every file.
    if (!lba && memcmp(data, c->meta[0], SECTOR))
        return fail(EROFS);
    for (size_t i = first_extent(c, lba); i < c->extent_count && c->extents[i].lba < lba + count; i++) {
        const struct extent *e = &c->extents[i];
        if (e->lba + e->blocks > lba && c->src[e->index].fat.read_only)
            return fail(EROFS);
    }
    struct log_record r = {lba, count, 0};
    r.checksum = checksum(&r, data);
    uint64_t pos = c->end + sizeof r, end = pos + count * SECTOR;
    if (end > LOG_LIMIT)
        return fail(ENOSPC);
    if (index_space(c, lba, count))
        return -1;
    uint8_t record[sizeof r + MAX_BATCH * SECTOR];
    memcpy(record, &r, sizeof r);
    memcpy(record + sizeof r, data, count * SECTOR);
    if (io(c->log, record, sizeof r + count * SECTOR, c->end, 1)) {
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
    if (io(c->log, &r, sizeof r, c->end, 1) || syncfs(c->log)) {
        int error = errno;
        if (ftruncate(c->log, (off_t)c->end))
            c->poisoned = true;
        return fail(error);
    }
    c->end = c->marked = c->end + sizeof r;
    c->dirty = false;
    return 0;
}

static void u16_to_utf8(const uint16_t *u, int n, char *out, size_t cap)
{
    size_t o = 0;
    int i;

    for (i = 0; i < n && u[i] && u[i] != 0xFFFF; i++) {
        uint32_t c = u[i];
        if (c >= 0xD800 && c < 0xDC00 && i + 1 < n && u[i + 1] >= 0xDC00 && u[i + 1] < 0xE000) {
            c = 0x10000 + ((c - 0xD800) << 10) + (u[i + 1] - 0xDC00);
            i++;
        }
        if (o + 4 >= cap)
            break;
        if (c < 0x80) {
            out[o++] = (char)c;
        } else if (c < 0x800) {
            out[o++] = (char)(0xC0 | c >> 6);
            out[o++] = (char)(0x80 | (c & 0x3F));
        } else if (c < 0x10000) {
            out[o++] = (char)(0xE0 | c >> 12);
            out[o++] = (char)(0x80 | (c >> 6 & 0x3F));
            out[o++] = (char)(0x80 | (c & 0x3F));
        } else {
            out[o++] = (char)(0xF0 | c >> 18);
            out[o++] = (char)(0x80 | (c >> 12 & 0x3F));
            out[o++] = (char)(0x80 | (c >> 6 & 0x3F));
            out[o++] = (char)(0x80 | (c & 0x3F));
        }
    }
    out[o] = 0;
}

static void short_name(const uint8_t *e, char *out)
{
    int i, o = 0, lo_base = e[12] & 0x08, lo_ext = e[12] & 0x10;

    for (i = 0; i < 8 && e[i] != ' '; i++) {
        int c = i == 0 && e[0] == 0x05 ? 0xE5 : e[i];
        out[o++] = (char)(lo_base && c >= 'A' && c <= 'Z' ? c + 32 : c);
    }
    if (e[8] != ' ') {
        out[o++] = '.';
        for (i = 8; i < 11 && e[i] != ' '; i++)
            out[o++] = (char)(lo_ext && e[i] >= 'A' && e[i] <= 'Z' ? e[i] + 32 : e[i]);
    }
    out[o] = 0;
}

struct entry {
    char path[200];
    uint32_t size, first;
    bool dir, changed;
};

struct view {
    struct card_store *card;
    uint8_t fat[FAT_SECTORS * SECTOR];
    uint8_t claimed[FAT_SECTORS * SECTOR / 2u];
    struct entry *list;
    size_t count, cap;
};

#define DATA_CLUSTERS ((SECTORS - DATA_LBA) / (CLUSTER / SECTOR))

static uint32_t cluster_lba(uint32_t cluster) { return DATA_LBA + (cluster - 2u) * (CLUSTER / SECTOR); }
static uint32_t next_cluster(const struct view *v, uint32_t c) { return le(v->fat + c * 2u, 2); }

static int claim(struct view *v, uint32_t cluster)
{
    if (cluster < 2u || cluster >= DATA_CLUSTERS + 2u || v->claimed[cluster])
        return fail(EINVAL);
    v->claimed[cluster] = 1;
    return 0;
}

static int directory(struct view *v, uint32_t cluster, const char *path, unsigned depth);

static int list_entry(struct view *v, const uint8_t *e, const char *name, const char *parent, unsigned depth)
{
    if (!strcmp(name, ".") || !strcmp(name, ".."))
        return 0;
    struct entry item = {0};
    int len = snprintf(item.path, sizeof item.path, "%s%s%s", parent, *parent ? "/" : "", name);
    if (!valid_name(name) || len >= (int)sizeof item.path || v->count == MAX_ENTRIES || le(e + 20, 2))
        return fail(EINVAL);
    item.dir = (e[11] & 16u) != 0;
    item.size = le(e + 28, 4);
    item.first = le(e + 26, 2);
    if (item.dir) {
        if (!item.first || item.size)
            return fail(EINVAL);
    } else {
        uint32_t left = item.size, cluster = item.first;
        if (item.size > DATA_CLUSTERS * CLUSTER || (!left && cluster))
            return fail(EINVAL);
        while (left) {
            if (claim(v, cluster))
                return -1;
            uint32_t n = left < CLUSTER ? left : CLUSTER;
            uint32_t lba = cluster_lba(cluster);
            for (uint32_t i = 0; i < (n + SECTOR - 1u) / SECTOR; i++)
                if (position(v->card, lba + i)) {
                    item.changed = true;
                    break;
                }
            left -= n;
            cluster = next_cluster(v, cluster);
            if ((!left && cluster < 0xfff8u) || (left && cluster >= 0xfff8u))
                return fail(EINVAL);
        }
    }
    if (v->count == v->cap) {
        size_t cap = v->cap ? v->cap * 2u : 128u;
        struct entry *p = realloc(v->list, cap * sizeof *p);
        if (!p)
            return -1;
        v->list = p;
        v->cap = cap;
    }
    v->list[v->count++] = item;
    return item.dir ? directory(v, item.first, item.path, depth + 1u) : 0;
}

struct long_name { uint16_t chars[260]; unsigned slots, next; uint8_t sum; };

static int dir_sector(struct view *v, const uint8_t *p, const char *path, unsigned depth,
                      struct long_name *lfn, bool *ended)
{
    static const unsigned offsets[] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
    for (unsigned i = 0; i < SECTOR; i += 32) {
        const uint8_t *e = p + i;
        if (!e[0]) {
            *ended = true;
            return 0;
        }
        if (e[0] == 0xe5) {
            lfn->slots = 0;
            continue;
        }
        if (e[11] == 0x0f) {
            unsigned seq = e[0] & 31u;
            if (e[0] & 64u) {
                lfn->slots = lfn->next = seq;
                lfn->sum = e[13];
            }
            if (!lfn->slots || !seq || seq > 20 || seq != lfn->next || e[13] != lfn->sum || e[12] || le(e + 26, 2))
                return fail(EINVAL);
            for (unsigned j = 0; j < 13; j++)
                lfn->chars[(seq - 1u) * 13u + j] = (uint16_t)le(e + offsets[j], 2);
            lfn->next--;
            continue;
        }
        if (e[11] & 8u) {
            lfn->slots = 0;
            continue;
        }
        char name[310];
        if (lfn->slots) {
            if (lfn->next || n70_fat_lfn_sum(e) != lfn->sum)
                return fail(EINVAL);
            u16_to_utf8(lfn->chars, (int)lfn->slots * 13, name, sizeof name);
        } else {
            short_name(e, name);
        }
        lfn->slots = 0;
        if (list_entry(v, e, name, path, depth))
            return -1;
    }
    return 0;
}

static int directory(struct view *v, uint32_t cluster, const char *path, unsigned depth)
{
    if (depth > MAX_DEPTH)
        return fail(ELOOP);
    struct long_name lfn = {0};
    bool root = !cluster, ended = false;
    uint8_t buffer[SECTOR];
    do {
        if (!root && claim(v, cluster))
            return -1;
        uint32_t lba = root ? ROOT_LBA : cluster_lba(cluster);
        uint32_t count = root ? ROOT_SECTORS : CLUSTER / SECTOR;
        for (uint32_t i = 0; i < count && !ended; i++) {
            if (card_read(v->card, lba + i, 1, buffer) || dir_sector(v, buffer, path, depth, &lfn, &ended))
                return -1;
        }
        if (root)
            break;
        // Check the whole directory allocation even if its entries ended earlier.
        cluster = next_cluster(v, cluster);
    } while (cluster < 0xfff8u);
    return lfn.slots ? fail(EINVAL) : 0;
}

static int entry_folded(const void *av, const void *bv)
{
    const struct entry *a = av, *b = bv;
    return strcasecmp(a->path, b->path);
}

static int entry_order(const void *av, const void *bv)
{
    const struct entry *a = av, *b = bv;
    return strcmp(a->path, b->path);
}

static const struct source *source_find(const struct card_store *c, const char *path)
{
    struct source key = {0};
    strcpy(key.fat.path, path);
    return c->n ? bsearch(&key, c->src, c->n, sizeof key, source_order) : NULL;
}

static uint32_t source_first(const struct card_store *c, const struct source *s)
{
    // Both tables follow the original sorted folder order.
    size_t i = (size_t)(s - c->src), lo = 0, hi = c->extent_count;
    while (lo < hi) {
        size_t mid = lo + (hi - lo) / 2u;
        if (c->extents[mid].index < i)
            lo = mid + 1u;
        else
            hi = mid;
    }
    return lo < c->extent_count && c->extents[lo].index == i ? (c->extents[lo].lba - DATA_LBA) / (CLUSTER / SECTOR) + 2u : 0;
}

static bool original_file(const struct view *v, const struct entry *e, const struct source *s)
{
    if (!s || s->fat.is_dir || e->changed || s->fat.size != e->size || source_first(v->card, s) != e->first)
        return false;
    uint32_t count = (e->size + CLUSTER - 1u) / CLUSTER;
    for (uint32_t i = 1; i < count; i++)
        if (next_cluster(v, e->first + i - 1u) != e->first + i)
            return false;
    return true;
}

static int export_data(struct view *v, const struct entry *e, int fd)
{
    uint8_t buffer[CLUSTER];
    uint32_t cluster = e->first, left = e->size, offset = 0;
    while (left) {
        uint32_t n = left < CLUSTER ? left : CLUSTER;
        if (card_read(v->card, cluster_lba(cluster), (n + SECTOR - 1u) / SECTOR, buffer) ||
            io(fd, buffer, n, offset, 1))
            return -1;
        offset += n;
        left -= n;
        cluster = next_cluster(v, cluster);
    }
    return fdatasync(fd);
}

enum action_kind { MAKE_DIR, EXPORT_FILE, REMOVE_FILE, REMOVE_DIR };
struct action {
    enum action_kind kind;
    const char *path;
    const struct source *original;
    const struct entry *entry;
    bool skip;      // the folder's version is kept (see conflict)
};

static int verify_target(int parent, const char *name, const struct action *a)
{
    struct stat st;
    if (fstat(parent, &st) || !(st.st_mode & 0222))
        return fail(EROFS);
    if (fstatat(parent, name, &st, AT_SYMLINK_NOFOLLOW))
        return errno == ENOENT && !a->original ? 0 : -1;
    if (!a->original || !identity_matches(&st, &a->original->identity) || a->original->fat.read_only)
        return fail(ESTALE);
    return 0;
}

static int rename_new(int from, const char *source, int to, const char *dest)
{
    return (int)syscall(SYS_renameat2, from, source, to, dest, 1u);  // RENAME_NOREPLACE
}

static int flags_unsupported(void) { return errno == EINVAL || errno == EOPNOTSUPP || errno == ENOSYS; }

static int move_private(int from, const char *source, int private, const char *dest)
{
    if (!rename_new(from, source, private, dest))
        return 0;
    if (!flags_unsupported())
        return -1;
    // exFAT and other file systems without RENAME_NOREPLACE. This destination is in a newly
    // created, locked private transaction directory.
    struct stat st;
    if (!fstatat(private, dest, &st, AT_SYMLINK_NOFOLLOW))
        return fail(EEXIST);
    return errno != ENOENT ? -1 : renameat(from, source, private, dest);
}

// Move a staged file to a vacant name in the folder, never over anything the folder holds. The file arrives whole.
static int install_new(int stage, const char *source, int parent, const char *name)
{
    if (!rename_new(stage, source, parent, name))
        return 0;
    if (!flags_unsupported())
        return -1;
    // exFAT has no no-replace rename: creating the name exclusively reserves it, and the rename then replaces that
    // empty file.
    int reserved = openat(parent, name, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0644);
    if (reserved < 0)
        return -1;
    close(reserved);
    if (!renameat(stage, source, parent, name))
        return 0;
    int error = errno;
    (void)unlinkat(parent, name, 0);
    return fail(error);
}

// Size and content hash of a file: how an interrupted write-back knows its own files again, on any file system.
static int digest(int dir, const char *name, uint64_t *size, uint64_t *sum)
{
    int fd = openat(dir, name, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0)
        return -1;
    uint8_t buffer[32768];
    ssize_t n;
    *size = 0;
    *sum = HASH_START;
    while ((n = read(fd, buffer, sizeof buffer)) > 0 || (n < 0 && errno == EINTR))
        if (n > 0) {
            *sum = hash(*sum, buffer, (size_t)n);
            *size += (uint64_t)n;
        }
    int error = errno;
    close(fd);
    return n ? fail(error) : 0;
}

// An entry that changed in the folder during the session as well (or whose name the folder took meanwhile) keeps the
// folder's version; the next insert shows it to the phone.
static bool conflict(int error) { return error == ESTALE || error == ENOENT || error == EEXIST || error == ENOTDIR; }

static void kept(const char *path)
{
    fprintf(stderr, "card: %s changed in the folder too; the folder's version is kept\n", path);
}

// FAT describes a move as a new directory entry and a missing old one.
// Retain the source if its destination lost a conflict, even at apply time.
static void skip_destination(struct card_store *c, struct action *a, size_t count)
{
    a->skip = true;
    kept(a->path);
    if (!a->entry)
        return;
    if (a->original && !a->entry->dir && a->entry->first == source_first(c, a->original))
        return;
    bool linked = false;
    for (size_t j = 1; j < count; j++) {
        struct action *del = a + j;
        if (del->kind == REMOVE_FILE && !a->entry->dir && a->entry->first &&
            source_first(c, del->original) == a->entry->first) {
            del->skip = true;
            linked = true;
        }
    }
    // Empty files, directory moves, and rewritten cluster chains have no
    // reliable source identity. Preserve possible sources in that case.
    if (!linked)
        for (size_t j = 1; j < count; j++)
            if (a[j].kind == REMOVE_FILE || a[j].kind == REMOVE_DIR)
                a[j].skip = true;
    if (a->kind == MAKE_DIR) {
        size_t len = strlen(a->path);
        for (size_t j = 1; j < count; j++)
            if (a[j].entry && !strncmp(a[j].path, a->path, len) && a[j].path[len] == '/')
                a[j].skip = true;
    }
}

// 0 done, 1 skipped (the target is not as the card saw it; nothing was changed), -1 error
static int apply(int root, int stage, const struct action *a, size_t index)
{
    char name[200], old[32], new[32];
    snprintf(old, sizeof old, "old-%zu", index);
    snprintf(new, sizeof new, "new-%zu", index);
    int parent = parent_of(root, a->path, name);
    if (parent < 0)
        return conflict(errno) ? 1 : -1;
    if (verify_target(parent, name, a)) {
        int error = errno;
        close(parent);
        errno = error;
        return conflict(error) ? 1 : -1;
    }
    int rc = 0;
    switch (a->kind) {
    case MAKE_DIR:
        rc = mkdirat(parent, name, 0755);
        if (rc && errno == EEXIST)
            rc = 1;
        break;
    case EXPORT_FILE:
        // The original must be safely in the stage before the new file takes its name.
        if (a->original)
            rc = move_private(parent, name, stage, old) || syncfs(stage) ? -1 : 0;
        if (!rc)
            rc = install_new(stage, new, parent, name);
        if (rc && !a->original && errno == EEXIST)
            rc = 1;
        break;
    case REMOVE_FILE:
        rc = move_private(parent, name, stage, old);
        break;
    case REMOVE_DIR:
        rc = unlinkat(parent, name, AT_REMOVEDIR);
        if (rc && errno == ENOTEMPTY)
            rc = 0;    // leave files added from the host or deliberately excluded from the card
        break;
    }
    if (!rc)
        rc = syncfs(stage);
    close(parent);
    return rc;
}

// Empty and remove the stage directory.
static int stage_clear(struct card_store *c, int stage)
{
    int copy = dup(stage);
    DIR *d = copy < 0 ? NULL : fdopendir(copy);
    if (!d) {
        if (copy >= 0)
            close(copy);
        return -1;
    }
    for (bool removed = true; removed;) {
        removed = false;
        rewinddir(d);
        for (struct dirent *e; (e = readdir(d));)
            if (strcmp(e->d_name, ".") && strcmp(e->d_name, "..") && !unlinkat(stage, e->d_name, 0))
                removed = true;
    }
    closedir(d);
    return unlinkat(c->state, COMMIT, AT_REMOVEDIR) || syncfs(c->state) ? -1 : 0;
}

// The write-back runs in two steps. Staging writes every new file into the stage and lists the actions in "paths",
// with each new file's size and hash; nothing in the folder changes yet. Then each action is applied: originals that are replaced or removed are moved
// into the stage first, so finish_stage can put them back if power is lost. Once all are applied the journal is
// emptied and the stage removed, originals included.
static int publish(struct view *v, struct action *actions, size_t count)
{
    struct card_store *c = v->card;
    if (mkdirat(c->state, COMMIT, 0700))
        return -1;
    int stage = openat(c->state, COMMIT, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (stage < 0)
        return -1;
    int rc = 0;
    bool publishing = false;
    int mapping = openat(stage, "preparing", O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (mapping < 0)
        rc = -1;
    for (size_t i = 0; !rc && i < count; i++) {
        struct action *a = &actions[i];
        if (a->skip)
            continue;
        if (a->original && a->original->fat.read_only) {
            rc = fail(EROFS);
            break;
        }
        char dest[200], name[32];
        snprintf(name, sizeof name, "new-%zu", i);
        int parent = parent_of(c->root, a->path, dest);
        if (parent >= 0) {
            // On exFAT a case-only rename resolves to the same host object. Pair
            // the new spelling with its removal before either can be skipped.
            struct stat st;
            if (!a->original && !fstatat(parent, dest, &st, AT_SYMLINK_NOFOLLOW)) {
                for (size_t j = i + 1; j < count; j++) {
                    struct action *del = &actions[j];
                    if (del->kind != REMOVE_FILE && del->kind != REMOVE_DIR)
                        continue;
                    const struct stat *was = &del->original->identity;
                    if (strcasecmp(del->path, a->path) || was->st_dev != st.st_dev || was->st_ino != st.st_ino)
                        continue;
                    if (del->skip || (del->kind == REMOVE_DIR) != (a->kind == MAKE_DIR)) {
                        close(parent);
                        rc = fail(EEXIST);
                        break;
                    }
                    del->skip = true;
                    a->original = del->original;
                    // Keep the host directory spelling. Its children still resolve.
                    a->skip = a->kind == MAKE_DIR;
                    break;
                }
                if (rc)
                    break;
                if (a->skip) {
                    close(parent);
                    continue;
                }
            }
            rc = verify_target(parent, dest, a);
            close(parent);
        } else if (errno != ENOENT || a->original) {
            rc = -1;    // a missing parent is fine for a new entry: an earlier action makes it
        }
        uint64_t size = 0, sum = 0;
        if (!rc && a->kind == EXPORT_FILE) {
            int fd = openat(stage, name, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
            rc = fd < 0 ? -1 : export_data(v, a->entry, fd);
            if (fd >= 0 && close(fd) && !rc)
                rc = -1;
            if (!rc)
                rc = digest(stage, name, &size, &sum);
        }
        if (rc && conflict(errno)) {
            skip_destination(c, a, count - i);
            (void)unlinkat(stage, name, 0);
            rc = 0;
            continue;
        }
        const char *undo_path = a->original ? a->original->fat.path : a->path;
        if (!rc && dprintf(mapping, "%zu %d %d %" PRIu64 " %" PRIx64 " %s\n", i, a->kind, a->original != NULL,
                           size, sum, undo_path) < 0)
            rc = -1;
    }
    if (mapping >= 0) {
        if (!rc)
            rc = fdatasync(mapping);
        if (close(mapping) && !rc)
            rc = -1;
    }
    if (!rc)
        rc = renameat(stage, "preparing", stage, "paths") || syncfs(stage) ? -1 : 0;
    if (!rc) {
        publishing = true;
        for (size_t i = 0; !rc && i < count; i++) {
            if (actions[i].skip)
                continue;
            rc = apply(c->root, stage, &actions[i], i);
            if (rc == 1) {
                skip_destination(c, actions + i, count - i);
                rc = 0;
            } else if (rc) {
                fprintf(stderr, "card: write-back stopped at %s: %s\n", actions[i].path, strerror(errno));
            }
        }
    }
    if (!rc && (ftruncate(c->log, sizeof(struct log_header)) || syncfs(c->log)))
        rc = -1;
    if (!rc)
        c->end = c->marked = sizeof(struct log_header);
    int error = errno;
    // A failed apply leaves the stage for finish_stage, which puts the folder back at the next insert.
    if ((!rc || !publishing) && stage_clear(c, stage) && !rc) {
        rc = -1;
        error = errno;
    }
    close(stage);
    return rc ? fail(error) : 0;
}

// The write-back's original loses to what the folder has under its name now (or to the folder having gone).
static int discard(int stage, const char *old, const char *path)
{
    kept(path);
    return unlinkat(stage, old, 0);
}

// Put one action back. The stage tells how far it got: an installed file has left it (new-N), a replaced or removed
// one is in it (old-N). Under the name only what the write-back put there is removed. Anything else was made since the
// power cut and stays, as every change on the host's side does.
static int undo_action(int root, int stage, const char *line)
{
    size_t i;
    int kind, original, used = 0;
    uint64_t size, sum;
    char path[200], name[200], old[32], new[32];
    struct stat st;
    // Consume exactly one separator. Whitespace in a scanf format would
    // silently strip leading spaces belonging to the filename.
    if (sscanf(line, "%zu %d %d %" SCNu64 " %" SCNx64 "%*1[ ]%199[^\n]%n", &i, &kind, &original, &size, &sum, path,
               &used) != 6 ||
        line[used] || kind < MAKE_DIR || kind > REMOVE_DIR || (original != 0 && original != 1))
        return fail(EINVAL);
    snprintf(old, sizeof old, "old-%zu", i);
    snprintf(new, sizeof new, "new-%zu", i);
    bool saved = !fstatat(stage, old, &st, AT_SYMLINK_NOFOLLOW);
    if (!saved && errno != ENOENT)
        return -1;
    bool staged = !fstatat(stage, new, &st, AT_SYMLINK_NOFOLLOW);
    if (!staged && errno != ENOENT)
        return -1;
    // A file that was to be replaced or removed and is not in the stage was never touched, or is already back.
    if (original && !saved && kind != REMOVE_DIR)
        return 0;
    int parent = parent_of(root, path, name);
    if (parent < 0) {
        if (errno != ENOENT && errno != ENOTDIR)
            return -1;
        return saved ? discard(stage, old, path) : 0;
    }
    int rc = 0;
    bool present = !fstatat(parent, name, &st, AT_SYMLINK_NOFOLLOW);
    if (!present && errno != ENOENT)
        rc = -1;
    else if (kind == MAKE_DIR) {
        if (unlinkat(parent, name, AT_REMOVEDIR) && errno != ENOENT && errno != ENOTEMPTY && errno != ENOTDIR)
            rc = -1;
    } else if (kind == REMOVE_DIR) {
        if (!present)
            rc = mkdirat(parent, name, 0755);
    } else if (kind == EXPORT_FILE && present && S_ISREG(st.st_mode)) {
        // While the file is still staged, at most the empty one that reserved the name can be there.
        bool ours = staged && !st.st_size;
        if (!staged && (uint64_t)st.st_size == size) {
            uint64_t now_size, now_sum;
            rc = digest(parent, name, &now_size, &now_sum);
            ours = !rc && now_size == size && now_sum == sum;
        }
        if (!rc && ours)
            rc = unlinkat(parent, name, 0);
        else if (!rc && !staged && !saved)
            kept(path);
    }
    if (!rc && saved) {
        rc = install_new(stage, old, parent, name);
        if (rc && errno == EEXIST)
            rc = discard(stage, old, path);
    }
    if (!rc)
        rc = syncfs(parent);
    close(parent);
    return rc;
}

// If the mapping is missing or incomplete, keep any unaccounted originals.
static int check_restored(int stage)
{
    int copy = dup(stage);
    DIR *dir = copy < 0 ? NULL : fdopendir(copy);
    if (!dir) {
        if (copy >= 0)
            close(copy);
        return -1;
    }
    rewinddir(dir);
    int error;
    for (;;) {
        errno = 0;
        struct dirent *e = readdir(dir);
        if (!e || !strncmp(e->d_name, "old-", 4)) {
            error = e ? EIO : errno;
            break;
        }
    }
    closedir(dir);
    return error ? fail(error) : 0;
}

// A write-back that a power cut interrupted. If the journal was already emptied it had finished and only the stage is
// left; otherwise its applied actions are undone in reverse, so the folder fits the journal again and the write-back
// runs once more.
static int finish_stage(struct card_store *c)
{
    int stage = openat(c->state, COMMIT, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (stage < 0)
        return errno == ENOENT ? 0 : -1;
    struct stat st;
    int fd = -1, rc = -1;
    char *text = NULL, **lines = NULL;
    if (fstatat(c->state, JOURNAL, &st, AT_SYMLINK_NOFOLLOW) || !S_ISREG(st.st_mode) ||
        st.st_size < (off_t)sizeof(struct log_header))
        goto done;
    if (st.st_size > (off_t)sizeof(struct log_header)) {
        fd = openat(stage, "paths", O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
        if (fd < 0) {
            if (errno != ENOENT)
                goto done;
            if (check_restored(stage))
                goto done;
            goto clear;
        }
        if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_size < 0 ||
            (uint64_t)st.st_size > 2ull * MAX_ENTRIES * PLAN_LINE_MAX ||
            !(text = malloc((size_t)st.st_size + 1u)) ||
            !(lines = calloc((size_t)st.st_size / PLAN_LINE_MIN + 1u, sizeof *lines)) ||
            io(fd, text, (size_t)st.st_size, 0, 0))
            goto done;
        close(fd);
        fd = -1;
        if ((st.st_size && text[st.st_size - 1] != '\n') || memchr(text, 0, (size_t)st.st_size)) {
            errno = EINVAL;
            goto done;
        }
        printf("card: undoing a write-back that was cut off\n");
        text[st.st_size] = 0;
        size_t count = 0;
        char *save;
        for (char *s = strtok_r(text, "\n", &save); s; s = strtok_r(NULL, "\n", &save)) {
            if (strlen(s) < PLAN_LINE_MIN) {
                errno = EINVAL;
                goto done;
            }
            lines[count++] = s;
        }
        while (count)
            if (undo_action(c->root, stage, lines[--count]))
                goto done;
        if (check_restored(stage) || syncfs(stage) || unlinkat(stage, "paths", 0) || syncfs(stage))
            goto done;
    }
clear:
    rc = stage_clear(c, stage);
done:
    if (fd >= 0)
        close(fd);
    free(lines);
    free(text);
    close(stage);
    return rc;
}

int card_commit(struct card_store *c)
{
    if (c->poisoned)
        return fail(EIO);
    if (c->end != c->marked && log_load(c))     // drop an update the phone had not finished
        return -1;
    if (c->end <= sizeof(struct log_header))
        return 0;
    struct view *v = calloc(1, sizeof *v);
    if (!v)
        return -1;
    v->card = c;
    struct action *actions = NULL;
    int rc = -1;
    if (card_read(c, 1, FAT_SECTORS, v->fat) || directory(v, 0, "", 0))
        goto done;
    if (v->count) {
        qsort(v->list, v->count, sizeof *v->list, entry_folded);
        for (size_t i = 1; i < v->count; i++)
            if (!entry_folded(&v->list[i - 1u], &v->list[i])) {
                errno = EINVAL;
                goto done;
            }
        qsort(v->list, v->count, sizeof *v->list, entry_order);
    }
    actions = calloc(v->count + c->n + 1u, sizeof *actions);
    if (!actions)
        goto done;
    size_t count = 0;
    // Parents are created first. A name changing type or aliasing another name
    // is a conflict, not a reason to unlink an unrelated host entry.
    for (size_t i = 0; i < v->count; i++) {
        const struct entry *e = &v->list[i];
        const struct source *s = source_find(c, e->path);
        if (s && e->dir != s->fat.is_dir) {
            errno = EEXIST;
            goto done;
        }
        if (e->dir ? !s : !original_file(v, e, s))
            actions[count++] = (struct action){e->dir ? MAKE_DIR : EXPORT_FILE, e->path, s, e, false};
    }
    for (size_t i = c->n; i-- > 0;) {
        const struct source *s = &c->src[i];
        struct entry key = {0};
        strcpy(key.path, s->fat.path);
        if (!v->count || !bsearch(&key, v->list, v->count, sizeof key, entry_order))
            actions[count++] = (struct action){s->fat.is_dir ? REMOVE_DIR : REMOVE_FILE, s->fat.path, s, NULL, false};
    }
    rc = publish(v, actions, count);
done:
    free(actions);
    free(v->list);
    free(v);
    return rc;
}
