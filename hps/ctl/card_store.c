// SPDX-License-Identifier: GPL-3.0-or-later
// The memory card the phone sees: a FAT card made from the files of a folder
#define _GNU_SOURCE
#define _FILE_OFFSET_BITS 64

#include <dirent.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/file.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>
#include "card_int.h"

bool card_name_ok(const char *name)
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
int card_parent(int root, const char *path, char name[200])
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
        if (!card_name_ok(part)) {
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

int card_source_add(struct card_store *c, const struct source *s)
{
    if (c->n == c->cap) {
        size_t cap = c->cap ? c->cap * 2u : 128u;
        struct source *items = realloc(c->src, cap * sizeof *items);
        if (!items)
            return -1;
        c->src = items;
        c->cap = cap;
    }
    c->src[c->n++] = *s;
    return 0;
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
        // Left out with a log line: bad FAT names, files larger than the card, too deep or too many.
        // Nothing is lost: the write-back only touches what the card showed.
        if (!card_name_ok(entry->d_name) || !n70_fat_name_ok(entry->d_name) || length >= (int)sizeof item.fat.path ||
            depth >= MAX_DEPTH || c->n == MAX_ENTRIES || st.st_size > (off_t)SECTORS * SECTOR) {
            fprintf(stderr, "card: left out (FAT can't hold it): %s%s%s\n", prefix, *prefix ? "/" : "", entry->d_name);
            continue;
        }
        item.modified = card_modified(&st);
        item.fat.is_dir = S_ISDIR(st.st_mode);
        item.fat.size = item.fat.is_dir ? 0u : (uint32_t)st.st_size;
        item.fat.read_only = !(st.st_mode & 0222);
        if (card_source_add(c, &item)) {
            rc = -1;
            break;
        }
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

int card_source_order(const void *av, const void *bv)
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
    uint32_t blocks = (uint32_t)(((uint64_t)c->src[i].fat.size + SECTOR - 1u) / SECTOR);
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

// The modification time as exFAT keeps it, in steps of 2 seconds. Linux shows the exact time only until it drops the
// file's inode from memory; the next lookup makes a new inode with another number, the rounded time and another change
// time. So neither the inode number nor the change time can tell whether a file is still the same one.
uint64_t card_modified(const struct stat *st) { return (uint64_t)st->st_mtim.tv_sec & ~UINT64_C(1); }

// The file is as it was. A change of the same size within the same 2 seconds is not noticed.
bool card_same(const struct stat *st, const struct source *was)
{
    return S_ISREG(st->st_mode) && st->st_nlink == 1 && st->st_size == (off_t)was->fat.size &&
           card_modified(st) == was->modified;
}

int card_io(int fd, void *data, size_t bytes, uint64_t pos, int output)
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

int card_host_free(int fd, uint64_t *bytes)       // on the folder's file system
{
    struct statvfs vfs;
    if (fstatvfs(fd, &vfs))
        return -1;
    *bytes = (uint64_t)vfs.f_bavail * vfs.f_frsize;
    return 0;
}

uint64_t card_hash(uint64_t value, const void *data, size_t n)
{
    const uint8_t *p = data;
    while (n--)
        value = (value ^ *p++) * UINT64_C(1099511628211);
    return value;
}

size_t card_first_extent(const struct card_store *c, uint32_t lba)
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

// The size of the folder's files that a write there would be the first into; note: it is made. Files stay noted when
// the end of the journal is dropped, which only keeps more room than needed.
uint64_t card_first_written(struct card_store *c, uint32_t lba, uint32_t count, bool note)
{
    uint64_t bytes = 0;
    for (size_t i = card_first_extent(c, lba); i < c->extent_count && c->extents[i].lba < lba + count; i++) {
        struct source *s = &c->src[c->extents[i].index];
        if (!s->written)
            bytes += s->fat.size;
        s->written |= note;
    }
    return bytes;
}

int card_request_ok(uint32_t lba, uint32_t count)
{
    return count && count <= MAX_BATCH && lba < SECTORS && count <= SECTORS - lba;
}

// STATE_DIR/SERIAL: the volume serial as 8 hex digits and a newline
static int serial_put(int state, uint32_t serial)
{
    char text[16];
    int n = snprintf(text, sizeof text, "%08" PRIx32 "\n", serial);
    int fd = openat(state, SERIAL ".tmp", O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0)
        return -1;
    int bad = card_io(fd, text, (size_t)n, 0, 1) || fsync(fd);
    bad |= close(fd);
    if (!bad)
        unlinkat(state, SERIAL, 0);         // renamed over it, exFAT would lose its room
    if (bad || renameat(state, SERIAL ".tmp", state, SERIAL) || syncfs(state))
        return -1;
    return 0;
}

static int serial_read(int state, uint32_t *serial)
{
    char text[16] = {0};
    int fd = openat(state, SERIAL, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0)
        return -1;
    ssize_t n = read(fd, text, sizeof text - 1);
    close(fd);
    char *end;
    unsigned long v = n == 9 ? strtoul(text, &end, 16) : 0;
    if (n != 9 || end != text + 8 || *end != '\n' || !v)
        return fail(EINVAL);
    *serial = (uint32_t)v;
    return 0;
}

// The volume serial the phone sees: always the same, as on a real card, until card_renew_serial changes it
static uint32_t serial_get(const struct card_store *c)
{
    uint32_t serial;
    if (c->state < 0 || serial_read(c->state, &serial))
        return N70_FAT_SERIAL;
    return serial;
}

int card_renew_serial(const char *folder)
{
    int root = open(folder, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (root < 0)
        return -1;
    int state = openat(root, STATE_DIR, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    close(root);
    if (state < 0)
        return errno == ENOENT ? 0 : -1;    // never opened: there is nothing the phone remembers
    uint32_t old = 0, serial;
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    serial_read(state, &old);
    uint64_t mix = card_hash(HASH_START, &old, sizeof old);
    mix = card_hash(mix, &t, sizeof t);
    serial = (uint32_t)(mix ^ mix >> 32);
    if (!serial || serial == old)
        serial = old + 1u ? old + 1u : 1u;
    int rc = serial_put(state, serial);
    int error = errno;
    close(state);
    errno = error;
    return rc;
}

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
    return card_finish(c);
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
    if (state_open(c) || card_log_open(c) || (!c->replay && scan(c, c->root, "", 0)))
        goto failed;
    if (c->n) {
        qsort(c->src, c->n, sizeof *c->src, source_folded);
        for (size_t i = 1; i < c->n; i++) {
            if (!source_folded(&c->src[i - 1], &c->src[i])) {
                errno = EEXIST;
                goto failed;
            }
        }
        qsort(c->src, c->n, sizeof *c->src, card_source_order);
    }
    c->extents = calloc(c->n ? c->n : 1u, sizeof *c->extents);
    c->meta = calloc(SECTORS / (PAGE / SECTOR), sizeof *c->meta);
    c->latest = calloc(SECTORS / LOG_PAGE, sizeof *c->latest);
    if (!c->extents || !c->meta || !c->latest)
        goto failed;
    struct n70_report report;
    const struct n70_src_ops ops = {source_count, source_item};
    const struct n70_sink sink = {metadata, c};
    if (n70_fat_folder(&ops, c, &sink, file_map, serial_get(c), &report)) {
        fprintf(stderr, "card: %s\n", report.err);
        errno = EINVAL;
        goto failed;
    }
    if (card_log_start(c))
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
    if (!c || !c->replay)
        return c;
    // A session that ended without a write-back (power off, crash) left its writes in the journal: write them back
    // and open the folder again. If that can't begin, the card keeps its journal and the phone still sees its own
    // files. Once begun it can only be finished, so until then there is no card.
    printf("card: writing back the last session's card writes\n");
    if (card_commit(c)) {
        int error = errno;
        perror("card: write-back");
        c->unsaved = error;
        if (!c->planned)
            return c;
        card_close(c);
        errno = error;
        return NULL;
    }
    unsigned left_out = c->left_out;
    card_close(c);
    c = card_open_once(folder);
    if (c)
        c->left_out = left_out;
    return c;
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
        for (uint32_t i = 0; i < SECTORS / (PAGE / SECTOR); i++)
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

int card_writable(const struct card_store *c) { return c->writable && !c->poisoned && !c->planned; }
unsigned card_left_out(const struct card_store *c) { return c->left_out; }
int card_unsaved(const struct card_store *c) { return c->unsaved; }

static int host_read(struct card_store *c, size_t i, void *buffer, uint32_t bytes, uint64_t offset)
{
    if (c->cached_fd < 0 || c->cached_index != i) {
        if (c->cached_fd >= 0)
            close(c->cached_fd);
        c->cached_fd = -1;
        char name[200];
        int parent = card_parent(c->root, c->src[i].fat.path, name);
        if (parent < 0)
            return -1;
        c->cached_fd = openat(parent, name, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
        close(parent);
        if (c->cached_fd < 0)
            return -1;
        c->cached_index = i;
    }
    struct stat st;
    if (fstat(c->cached_fd, &st) || !card_same(&st, &c->src[i]))
        return fail(ESTALE);
    return card_io(c->cached_fd, buffer, bytes, offset, 0);
}

static int base_read(struct card_store *c, uint32_t lba, uint32_t count, uint8_t *buffer)
{
    size_t lo = card_first_extent(c, lba);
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
    if (!card_request_ok(lba, count))
        return fail(EINVAL);
    uint8_t *p = data;
    while (count) {
        uint64_t pos = card_position(c, lba);
        uint32_t n = 1;
        while (n < count && card_position(c, lba + n) == (pos ? pos + n * SECTOR : 0))
            n++;
        if (pos ? card_io(c->log, p, n * SECTOR, pos, 0) : base_read(c, lba, n, p))
            return -1;
        p += n * SECTOR;
        lba += n;
        count -= n;
    }
    return 0;
}
