// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's changes back into the folder: lists the card's folders, then makes the folder the same
#define _GNU_SOURCE
#define _FILE_OFFSET_BITS 64

#include <dirent.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include "card_int.h"

// false: half a surrogate pair, which the folder refuses
static bool u16_to_utf8(const uint16_t *u, int n, char *out, size_t cap)
{
    size_t o = 0;
    int i;

    for (i = 0; i < n && u[i] && u[i] != 0xFFFF; i++) {
        uint32_t c = u[i];
        if (c >= 0xD800 && c < 0xDC00 && i + 1 < n && u[i + 1] >= 0xDC00 && u[i + 1] < 0xE000) {
            c = 0x10000 + ((c - 0xD800) << 10) + (u[i + 1] - 0xDC00);
            i++;
        } else if (c >= 0xD800 && c < 0xE000) {
            return false;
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
    return true;
}

// A letter of the phone's code page becomes '_' and its number, so that no two names become one.
static void short_name(const uint8_t *e, char *out)
{
    for (int i = 0; i < 11; i++) {
        int c = e[i], small = e[12] & (i < 8 ? 0x08 : 0x10);
        if (i == 8 && c != ' ')
            *out++ = '.';
        if (c == ' ') {
            if (i >= 8)
                break;
            i = 7;          // the name ends, the extension follows
        } else if (c >= 0x80 || (i == 0 && c == 5)) {
            out += sprintf(out, "_%02X", c == 5 ? 0xE5 : c);
        } else {
            *out++ = (char)(small && c >= 'A' && c <= 'Z' ? c + 32 : c);
        }
    }
    *out = 0;
}

struct entry {
    char path[200];
    uint32_t size, first;
    bool dir, changed;
};

struct view {
    struct card_store *card;
    uint8_t fat[FAT_SECTORS * SECTOR];
    uint8_t claimed[DATA_CLUSTERS + 2u];
    struct entry *list;
    size_t count, cap;
    unsigned left_out;
};

static uint32_t cluster_lba(uint32_t cluster) { return DATA_LBA + (cluster - 2u) * (CLUSTER / SECTOR); }
static uint32_t next_cluster(const struct view *v, uint32_t c)
{
    return c < DATA_CLUSTERS + 2u ? le(v->fat + c * 2u, 2) : CHAIN_END;
}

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
    // Names the folder can't hold (scan's tests) are lost with what is under them: the screen and the log say so.
    // The folder has nothing there to remove, and the rest still gets written back.
    if (!card_name_ok(name) || len >= (int)sizeof item.path || depth >= MAX_DEPTH) {
        fprintf(stderr, "card: lost (the folder can't hold it): %s%s%.*s\n", parent,
                *parent ? "/" : "", 200, name);
        v->left_out++;
        return 0;
    }
    if (v->count == 2u * MAX_ENTRIES)        // the phone may add to a folder with the most
        return fail(EINVAL);
    item.dir = (e[11] & 16u) != 0;
    item.size = le(e + 28, 4);
    item.first = le(e + 26, 2);
    if (item.dir) {
        if (!item.first || item.size)
            return fail(EINVAL);
    } else {
        // A file the phone had open for writing may have more clusters than its size says: they are not part of it yet
        uint32_t left = item.size, cluster = item.first;
        if (!left)
            item.first = 0;
        while (left) {
            if (claim(v, cluster))
                return -1;
            uint32_t n = left < CLUSTER ? left : CLUSTER;
            uint32_t lba = cluster_lba(cluster);
            for (uint32_t i = 0; i < (n + SECTOR - 1u) / SECTOR; i++)
                if (card_position(v->card, lba + i)) {
                    item.changed = true;
                    break;
                }
            left -= n;
            cluster = next_cluster(v, cluster);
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

// A long name counts only if it is whole and its sum is the short entry's, as everywhere; else the file has its short
// name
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
        if (e[0] == 0xE5) {
            lfn->slots = 0;
            continue;
        }
        if (e[11] == 0x0F) {
            unsigned seq = e[0] & 31u;
            if (e[0] & 64u) {
                lfn->slots = lfn->next = seq;
                lfn->sum = e[13];
            }
            if (!lfn->slots || !seq || seq > 20 || seq != lfn->next || e[13] != lfn->sum || e[12] || le(e + 26, 2)) {
                lfn->slots = 0;
                continue;
            }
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
        if (!lfn->slots || lfn->next || n70_fat_lfn_sum(e) != lfn->sum ||
            !u16_to_utf8(lfn->chars, (int)lfn->slots * 13, name, sizeof name))
            short_name(e, name);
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
    } while (cluster < CHAIN_END);
    return 0;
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
    return c->n ? bsearch(&key, c->src, c->n, sizeof key, card_source_order) : NULL;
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
    if (lo == c->extent_count || c->extents[lo].index != i)
        return 0;
    return (c->extents[lo].lba - DATA_LBA) / (CLUSTER / SECTOR) + 2u;
}

static bool unchanged(const struct view *v, const struct entry *e, const struct source *s)
{
    if (!s || s->fat.is_dir || e->changed || s->fat.size != e->size || source_first(v->card, s) != e->first)
        return false;
    uint32_t count = (uint32_t)(((uint64_t)e->size + CLUSTER - 1u) / CLUSTER);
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
            card_io(fd, buffer, n, offset, 1))
            return -1;
        offset += n;
        left -= n;
        cluster = next_cluster(v, cluster);
    }
    return fdatasync(fd);
}

// ---- the way back into the folder. In STATE_DIR, beside the journal:
//   new-N     a new or changed file of the phone, whole
//   plan      its checksum, then what to do in the folder, a line each
//   started   new-N and the plan are whole: from here on they count, and not the journal
//   placing   the plan's removals are done
//   copy-N    new-N is being copied to its name: what is there is ours, maybe cut off
// After a power cut the next start goes through the plan again, so each step can run twice. Files are copied, never
// renamed: a rename that a power cut stops can leave two names with the same data on exFAT, and removing one then
// damages the other.

enum step_kind { REMOVE_FILE = 'R', REMOVE_DIR = 'D', MAKE_DIR = 'M', PLACE_FILE = 'P' };
#define PLAN "plan"
#define STARTED "started"
#define PLACING "placing"

struct step {
    char kind;
    unsigned n;             // PLACE_FILE: of new-N
    bool replaces;          // `was` is the folder's file it removes or replaces
    struct source was;      // and always the path
};

static bool gone(int error) { return error == ENOENT || error == ENOTDIR || error == ELOOP; }

// 1 if the marker is there, 0 if not
static int marked(int state, const char *name)
{
    return !faccessat(state, name, F_OK, AT_SYMLINK_NOFOLLOW) ? 1 : errno == ENOENT ? 0 : -1;
}

static int mark(int state, const char *name)
{
    int fd = openat(state, name, O_WRONLY | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0600);
    return fd < 0 || close(fd) || syncfs(state) ? -1 : 0;
}

static int stage_clear(int state)
{
    int copy = openat(state, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    DIR *d = copy < 0 ? NULL : fdopendir(copy);
    if (!d) {
        if (copy >= 0)
            close(copy);
        return -1;
    }
    if (unlinkat(state, STARTED, 0) && errno != ENOENT) {       // first: without it the rest means nothing
        closedir(d);
        return -1;
    }
    int rc = 0;
    for (bool removed = true; removed;) {
        removed = false;
        rc = 0;
        rewinddir(d);
        for (struct dirent *e; (e = readdir(d));) {
            if (strncmp(e->d_name, "new-", 4) && strncmp(e->d_name, "copy-", 5) && strcmp(e->d_name, PLAN) &&
                strcmp(e->d_name, PLACING))
                continue;
            if (unlinkat(state, e->d_name, 0))
                rc = -1;
            else
                removed = true;
        }
    }
    int error = errno;
    closedir(d);
    return rc ? fail(error) : syncfs(state);
}

// Makes the folders a path lies in, and the path itself too if it is one
static int make_dirs(int root, const char *path, bool itself)
{
    char part[200], name[200];
    size_t len = strlen(path);
    for (size_t i = 1; i <= len; i++) {
        if (path[i] != '/' && !(itself && i == len))
            continue;
        memcpy(part, path, i);
        part[i] = 0;
        int parent = card_parent(root, part, name);
        if (parent < 0)
            return -1;
        int rc = mkdirat(parent, name, 0755);
        int error = errno;
        close(parent);
        if (rc && error != EEXIST)
            return fail(error);
    }
    return 0;
}

// 1 if this file is all of ours; or, not whole, if it is the beginning of ours
static int is_ours(int parent, const char *name, int from, bool whole)
{
    uint8_t a[CLUSTER], b[CLUSTER];
    struct stat st, ours;
    int fd = openat(parent, name, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return -1;
    int rc = fstat(fd, &st) || fstat(from, &ours) ? -1 :
             whole ? st.st_size == ours.st_size : st.st_size <= ours.st_size;
    for (off_t pos = 0; rc == 1 && pos < st.st_size; pos += CLUSTER) {
        size_t n = st.st_size - pos < CLUSTER ? (size_t)(st.st_size - pos) : CLUSTER;
        if (card_io(fd, a, n, (uint64_t)pos, 0) || card_io(from, b, n, (uint64_t)pos, 0))
            rc = -1;
        else if (memcmp(a, b, n))
            rc = 0;
    }
    close(fd);
    return rc;
}

// Never over a file: one that appeared meanwhile is the host's (EEXIST)
static int copy_file(int from, int parent, const char *name)
{
    uint8_t buffer[CLUSTER];
    struct stat st;
    int fd = openat(parent, name, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0644);
    if (fd < 0)
        return -1;
    int rc = fstat(from, &st);
    for (off_t pos = 0; !rc && pos < st.st_size; pos += CLUSTER) {
        size_t n = st.st_size - pos < CLUSTER ? (size_t)(st.st_size - pos) : CLUSTER;
        rc = card_io(from, buffer, n, (uint64_t)pos, 0) || card_io(fd, buffer, n, (uint64_t)pos, 1) ? -1 : 0;
    }
    if (!rc)
        rc = syncfs(fd);
    int error = errno;
    if (close(fd) && !rc)
        return -1;
    return rc ? fail(error) : 0;
}

// Copies new-N to its name if that is free, holds the file new-N was made from, or an earlier copy that was cut off.
// 1: the name is the host's
static int place_as(int parent, const char *to, int state, int from, const struct step *s)
{
    char copying[32];
    struct stat st;
    snprintf(copying, sizeof copying, "copy-%u", s->n);
    int begun = marked(state, copying), there = !fstatat(parent, to, &st, AT_SYMLINK_NOFOLLOW);
    if (begun < 0 || (!there && errno != ENOENT))
        return -1;
    if (there) {
        if (!S_ISREG(st.st_mode) || !(st.st_mode & 0222))
            return 1;
        int ours = s->replaces && card_same(&st, &s->was) ? 1 : begun ? is_ours(parent, to, from, false) : 0;
        if (ours <= 0)
            return ours ? -1 : 1;
    }
    if ((!begun && mark(state, copying)) || (there && (unlinkat(parent, to, 0) || syncfs(state))))
        return -1;
    if (copy_file(from, parent, to) && errno != EEXIST)
        return -1;
    // Looked at again: the host may have taken the name during the copy
    int ours = is_ours(parent, to, from, true);
    if (ours > 0)
        return 0;
    if (ours < 0 && !gone(errno))
        return -1;
    return unlinkat(state, copying, 0) ? -1 : 1;
}

// Puts new-N under its name. What the host put there meanwhile wins
static int place(int root, int state, const struct step *s)
{
    char staged[32], name[200];
    snprintf(staged, sizeof staged, "new-%u", s->n);
    int from = openat(state, staged, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (from < 0)
        return errno == ENOENT ? 0 : -1;        // done before the power cut
    int rc = make_dirs(root, s->was.fat.path, false);
    int parent = rc ? -1 : card_parent(root, s->was.fat.path, name);
    if (parent >= 0)
        rc = place_as(parent, name, state, from, s);
    else
        rc = gone(errno) ? 1 : -1;              // a file has the name of its folder
    if (rc == 1) {
        printf("card: %s changed in the folder too: the phone's is dropped\n", s->was.fat.path);
        rc = 0;
    }
    if (!rc)
        rc = unlinkat(state, staged, 0) || syncfs(state) ? -1 : 0;
    int error = errno;
    if (parent >= 0)
        close(parent);
    close(from);
    return rc ? fail(error) : 0;
}

static int remove_entry(int root, const struct step *s)
{
    char name[200];
    struct stat st;
    int parent = card_parent(root, s->was.fat.path, name), rc = 0;
    if (parent < 0)
        return gone(errno) ? 0 : -1;
    if (s->kind == REMOVE_DIR) {
        // files added from outside, or that the card could not show, keep their folder
        if (unlinkat(parent, name, AT_REMOVEDIR) && errno != ENOTEMPTY && !gone(errno))
            rc = -1;
    } else if (fstatat(parent, name, &st, AT_SYMLINK_NOFOLLOW)) {
        rc = errno == ENOENT ? 0 : -1;
    } else if (card_same(&st, &s->was) && st.st_mode & 0222) {
        rc = unlinkat(parent, name, 0);
    } else {
        fprintf(stderr, "card: %s changed in the folder too, or is read-only: kept\n", s->was.fat.path);
    }
    int error = errno;
    close(parent);
    return rc ? fail(error) : 0;
}

static int step_read(const char *line, struct step *s)
{
    long long size;
    int at = 0;
    *s = (struct step){0};
    if (sscanf(line, "%c %u %lld %" SCNu64 "%n", &s->kind, &s->n, &size, &s->was.modified, &at) != 4 ||
        line[at] != ' ' || strlen(line + at + 1) >= sizeof s->was.fat.path)
        return fail(EINVAL);
    strcpy(s->was.fat.path, line + at + 1);
    s->replaces = size >= 0;
    s->was.fat.size = s->replaces ? (uint32_t)size : 0;
    return 0;
}

static int step_run(int root, int state, const struct step *s)
{
    switch (s->kind) {
    case REMOVE_FILE:
    case REMOVE_DIR: return remove_entry(root, s);
    case MAKE_DIR: return make_dirs(root, s->was.fat.path, true) && !gone(errno) ? -1 : 0;
    case PLACE_FILE: return place(root, state, s);
    default: return fail(EINVAL);
    }
}

// The plan's lines. One that has started is all there is of the phone's changes: if it can't be read nothing is touched
static char *plan_read(int state)
{
    struct stat st;
    uint64_t sum;
    int fd = openat(state, PLAN, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0)
        return NULL;
    char *text = NULL;
    size_t size = 0;
    int rc = fstat(fd, &st) ? -1 : st.st_size < (off_t)sizeof sum ? fail(EIO) : 0;
    if (!rc) {
        size = (size_t)st.st_size - sizeof sum;
        text = malloc(size + 1u);
        rc = !text || card_io(fd, &sum, sizeof sum, 0, 0) || card_io(fd, text, size, sizeof sum, 0) ? -1 : 0;
    }
    if (!rc && card_hash(HASH_START, text, size) != sum)
        rc = fail(EIO);
    int error = errno;
    close(fd);
    if (rc) {
        free(text);
        errno = error;
        return NULL;
    }
    text[size] = 0;
    return text;
}

static int plan_write(int state, char *text, size_t size)
{
    uint64_t sum = card_hash(HASH_START, text, size);
    int fd = openat(state, PLAN, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0)
        return -1;
    int rc = card_io(fd, &sum, sizeof sum, 0, 1) || card_io(fd, text, size, sizeof sum, 1) || syncfs(state);
    return close(fd) || rc || mark(state, STARTED) ? -1 : 0;
}

// Carries out a plan that has started. Without one the journal still has everything
int card_finish(struct card_store *c)
{
    int started = marked(c->state, STARTED), placing = marked(c->state, PLACING);
    if (started < 0 || placing < 0)
        return -1;
    if (!started)
        return stage_clear(c->state) && errno != EROFS ? -1 : 0;
    char *text = plan_read(c->state), *save;
    if (!text) {
        fprintf(stderr, "card: the write-back's plan can't be read: %s\n", strerror(errno));
        return -1;
    }
    // The journal goes first: its room is needed, as each new-N is there twice while it is copied
    int journal = openat(c->state, JOURNAL, O_WRONLY | O_TRUNC | O_NOFOLLOW | O_CLOEXEC), rc = 0;
    if ((journal < 0 ? errno != ENOENT : close(journal)) || syncfs(c->state))
        rc = -1;
    bool removed = placing;
    for (char *line = strtok_r(text, "\n", &save); !rc && line; line = strtok_r(NULL, "\n", &save)) {
        struct step s;
        rc = step_read(line, &s);
        if (rc)
            break;
        if (s.kind == REMOVE_FILE || s.kind == REMOVE_DIR) {
            if (removed)
                continue;       // the name may be a new file's by now
        } else if (!placing) {
            rc = mark(c->state, PLACING);
            placing = 1;
        }
        if (!rc && step_run(c->root, c->state, &s)) {
            fprintf(stderr, "card: write-back stopped at %s: %s\n", s.was.fat.path, strerror(errno));
            rc = -1;
        }
    }
    free(text);
    return rc ? -1 : stage_clear(c->state);
}

static int plan_line(FILE *plan, enum step_kind kind, size_t n, const struct source *was, const char *path)
{
    return fprintf(plan, "%c %zu %lld %" PRIu64 " %s\n", kind, n, was ? (long long)was->fat.size : -1,
                   was ? was->modified : 0u, path) < 0 ? -1 : 0;
}

// A new or changed file, whole, into new-N. 1: it needs parts of a file that changed in the folder meanwhile
static int stage_file(struct view *v, const struct entry *e, size_t n)
{
    char name[32];
    snprintf(name, sizeof name, "new-%zu", n);
    int fd = openat(v->card->state, name, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0)
        return -1;
    int rc = export_data(v, e, fd), error = errno;
    if (close(fd) && !rc)
        return -1;
    if (rc && (error == ESTALE || gone(error))) {
        fprintf(stderr, "card: %s changed in the folder too: the phone's changes in it are lost\n", e->path);
        return unlinkat(v->card->state, name, 0) ? -1 : 1;
    }
    return rc ? fail(error) : 0;
}

static const struct source *source_was(const struct view *v, const struct entry *e)
{
    const struct source *s = source_find(v->card, e->path);
    return s && s->fat.is_dir == e->dir ? s : NULL;
}

static bool listed(const struct view *v, const struct source *s)
{
    struct entry key = {0};
    strcpy(key.path, s->fat.path);
    const struct entry *e = v->count ? bsearch(&key, v->list, v->count, sizeof key, entry_order) : NULL;
    return e && e->dir == s->fat.is_dir;
}

// Stages the phone's files and writes the plan. The folder is not touched
static int prepare(struct view *v)
{
    struct card_store *c = v->card;
    // Each new or changed file is there twice while it is put in place. The journal and what the phone deleted or
    // renamed make room for that, and so does the file it replaces.
    uint64_t room, need = STAGE_MARGIN, twice = 0, freed = c->end;
    for (size_t i = 0; i < v->count; i++) {
        const struct entry *e = &v->list[i];
        const struct source *was = source_was(v, e);
        if (e->dir || unchanged(v, e, was))
            continue;
        uint64_t size = (uint64_t)e->size + HOST_CLUSTER, old = was && !was->fat.read_only ? was->fat.size : 0;
        need += size;
        if (size > old && size - old > twice)
            twice = size - old;
    }
    for (size_t i = v->left_out ? 0 : c->n; i-- > 0;)
        if (!c->src[i].fat.is_dir && !c->src[i].fat.read_only && !listed(v, &c->src[i]))
            freed += c->src[i].fat.size;
    if (twice > freed)
        need += twice - freed;
    if (stage_clear(c->state) || card_host_free(c->state, &room))
        return -1;
    if (room < need)
        return fail(ENOSPC);
    char *text = NULL;
    size_t size = 0;
    FILE *plan = open_memstream(&text, &size);
    if (!plan)
        return -1;
    int rc = 0;
    // Entries the folder can't hold may be files that were renamed: then nothing is removed
    for (size_t i = v->left_out ? 0 : c->n; !rc && i-- > 0;)
        if (!listed(v, &c->src[i]))
            rc = plan_line(plan, c->src[i].fat.is_dir ? REMOVE_DIR : REMOVE_FILE, 0, &c->src[i], c->src[i].fat.path);
    for (size_t i = 0; !rc && i < v->count; i++)
        if (v->list[i].dir && !source_was(v, &v->list[i]))
            rc = plan_line(plan, MAKE_DIR, 0, NULL, v->list[i].path);
    for (size_t i = 0; !rc && i < v->count; i++) {
        const struct entry *e = &v->list[i];
        const struct source *was = source_was(v, e);
        if (e->dir || unchanged(v, e, was))
            continue;
        rc = stage_file(v, e, i);
        if (!rc)
            rc = plan_line(plan, PLACE_FILE, i, was, e->path);
        else if (rc == 1)
            rc = 0;
    }
    int error = errno;
    if (fclose(plan) && !rc)
        rc = -1;
    else
        errno = error;
    if (!rc)        // the staged files are on the disk first
        rc = syncfs(c->state) || plan_write(c->state, text, size) ? -1 : 0;
    error = errno;
    free(text);
    if (rc) {
        c->poisoned |= stage_clear(c->state) != 0;      // a plan that may have started must not meet later writes
        return fail(error);
    }
    return 0;
}

int card_commit(struct card_store *c)
{
    if (c->planned)
        goto finish;
    if (c->poisoned)
        return fail(EIO);
    if (c->end != c->marked && card_log_load(c))     // drop an update the phone had not finished
        return -1;
    if (c->end <= c->begin)
        return 0;
    struct view *v = calloc(1, sizeof *v);
    if (!v)
        return -1;
    v->card = c;
    int rc = -1;
    for (uint32_t done = 0; done < FAT_SECTORS; done += MAX_BATCH)
        if (card_read(c, FAT_LBA + done, FAT_SECTORS - done < MAX_BATCH ? FAT_SECTORS - done : MAX_BATCH,
                      v->fat + done * SECTOR))
            goto done;
    if (directory(v, 0, "", 0))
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
    rc = prepare(v);
    c->left_out = v->left_out;
done:
    free(v->list);
    free(v);
    if (rc)
        return -1;
    c->planned = true;
    if (c->cached_fd >= 0)
        close(c->cached_fd);        // a deleted file that is open still takes its room
    c->cached_fd = -1;
finish:
    if (card_finish(c))
        return -1;
    c->planned = false;
    c->end = c->marked = c->begin;
    return 0;
}
