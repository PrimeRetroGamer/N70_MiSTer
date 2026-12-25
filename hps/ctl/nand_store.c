// SPDX-License-Identifier: GPL-3.0-or-later
// N70 redo log. A durable .wal name commits one batch, .wal.tmp is never replayed.
// Only this controller writes the image. Keep the image and any pending log together.
// Names are made durable with syncfs: the exFAT driver of MiSTer's kernel leaves folder entries and the allocation
// map in memory at fsync, for up to half a minute, while file data goes to the card at once. The image would change
// before its log is on the card, and a log's old name could outlive its content.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include "../common/n70_platform.h"
#include "nand_store.h"

// Little-endian armhf. CRC covers header, strictly ascending block numbers and bytes.
struct header { uint32_t magic, count, blocks, bytes; };
struct record { uint32_t block; uint8_t data[PL_NAND_BLOCK]; };
#define WAL_MAGIC 0x314C574EU /* NWL1 */
_Static_assert(sizeof(struct header) == 16 && sizeof(struct record) == PL_NAND_BLOCK + 4, "WAL layout");
_Static_assert(PL_NAND_BLOCKS * PL_NAND_BLOCK == PL_NAND_SIZE, "NAND geometry");

static uint32_t checksum(const void *buf, size_t len)
{
    uint32_t table[256], crc = ~0u;
    const uint8_t *p = buf;
    for (unsigned i = 0; i < 256; i++) {
        uint32_t x = i;
        for (int j = 0; j < 8; j++)
            x = (x >> 1) ^ ((x & 1) ? 0xEDB88320u : 0);
        table[i] = x;
    }
    while (len--)
        crc = table[(crc ^ *p++) & 255] ^ (crc >> 8);
    return ~crc;
}

static int transfer(int fd, void *buf, size_t len, off_t pos, int writing)
{
    uint8_t *p = buf;
    while (len) {
        ssize_t n = writing ? pwrite(fd, p, len, pos) : pread(fd, p, len, pos);
        if (n < 0 && errno == EINTR)
            continue;
        if (!n)
            errno = EIO;
        if (n <= 0)
            return -1;
        p += n;
        pos += n;
        len -= n;
    }
    return 0;
}

static int finish(int fd, int rc)
{
    if (!rc)
        rc = fsync(fd);
    int err = errno;
    if (close(fd) && !rc)
        return -1;
    errno = err;
    return rc;
}

static int invalid(void)
{
    errno = EBADMSG;
    return -1;
}

static int apply(int dir, const char *path, const char *wal, struct record *r, unsigned n)
{
    int fd = open(path, O_WRONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0)
        return -1;
    int rc = 0;
    for (unsigned i = 0; i < n; i++) {
        rc = transfer(fd, r[i].data, PL_NAND_BLOCK, (off_t)r[i].block * PL_NAND_BLOCK, 1);
        if (rc)
            break;
    }
    if (finish(fd, rc))
        return -1;
    if (unlink(wal))
        return -1;
    return syncfs(dir);
}

static int recover(int dir, const char *path, const char *wal)
{
    struct stat st;
    int exists = !lstat(path, &st);
    if (!exists && errno != ENOENT)
        return -1;
    if (exists && (!S_ISREG(st.st_mode) || st.st_size != PL_NAND_SIZE))
        return invalid();
    int fd = open(wal, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0)
        return errno == ENOENT ? exists : -1;
    int result = -1;
    struct header h;
    void *buf = NULL;
    if (fstat(fd, &st))
        goto done;
    if (!S_ISREG(st.st_mode) || st.st_size < (off_t)sizeof h) {
        invalid();
        goto done;
    }
    if (transfer(fd, &h, sizeof h, 0, 0))
        goto done;
    size_t len = sizeof h + (size_t)h.count * sizeof(struct record);
    if (!exists || h.magic != WAL_MAGIC || h.bytes != PL_NAND_BLOCK ||
        h.blocks != PL_NAND_BLOCKS || !h.count || h.count > PL_NAND_BLOCKS ||
        st.st_size != (off_t)(len + sizeof(uint32_t))) {
        invalid();
        goto done;
    }
    // Validate the entire batch before touching even the first block.
    buf = malloc(len);
    uint32_t stored;
    if (!buf || transfer(fd, buf, len, 0, 0) || transfer(fd, &stored, sizeof stored, len, 0))
        goto done;
    if (memcmp(buf, &h, sizeof h) || checksum(buf, len) != stored) {
        invalid();
        goto done;
    }
    struct record *r = (struct record *)((uint8_t *)buf + sizeof h);
    for (unsigned i = 0; i < h.count; i++) {
        if (r[i].block >= PL_NAND_BLOCKS || (i && r[i].block <= r[i-1].block)) {
            invalid();
            goto done;
        }
    }
    // A previous attempt may have failed at directory sync immediately after rename.
    if (syncfs(dir) || apply(dir, path, wal, r, h.count))
        goto done;
    printf("nand: replayed %u blocks from %s\n", h.count, wal);
    result = 1;
done:
    free(buf);
    close(fd);
    return result;
}

// A damaged file steps aside as NAME.b1 and so on, never deleted: someone may still rescue it. 0: gone from here.
// Short: names over 15 characters are at risk on exFAT when the power goes (they take another folder entry).
static int set_aside(const char *path)
{
    char to[512];
    struct stat st;

    for (unsigned i = 1; i < 100; i++) {
        if ((size_t)snprintf(to, sizeof to, "%s.b%u", path, i) >= sizeof to)
            break;
        if (!lstat(to, &st))
            continue;
        if (errno != ENOENT)
            return -1;
        if (rename(path, to))
            return errno == ENOENT ? 0 : -1;
        printf("nand: %s is damaged: kept as %s\n", path, to);
        return 0;
    }
    errno = EEXIST;
    return -1;
}

// After recover found damage: the image without its damaged log, or no image at all
static int rescue(int dir, const char *path, const char *wal)
{
    struct stat st;
    int image = !lstat(path, &st);

    if (!image && errno != ENOENT)
        return -1;
    image = image && S_ISREG(st.st_mode) && st.st_size == (off_t)PL_NAND_SIZE;
    if (set_aside(wal) || (!image && set_aside(path)) || syncfs(dir))
        return -1;
    return image ? NAND_OLDER : NAND_LOST;
}

static int save(int dir, const char *path, const char *wal, const char *tmp, int exists,
                volatile uint8_t *dirty, int (*prepare)(void), int (*read_block)(unsigned, void *))
{
    uint8_t todo[PL_NAND_BLOCKS] = {0};
    unsigned n = 0;
    int full = !exists || !dirty;
    for (unsigned b = 0; b < PL_NAND_BLOCKS; b++) {
        if (full || dirty[b]) {
            todo[b] = 1;
            if (dirty)
                dirty[b] = 0;
            n++;
        }
    }
    if (!n)
        return 0;
    __sync_synchronize();
    int rc = -1;
    struct header h = {WAL_MAGIC, n, PL_NAND_BLOCKS, PL_NAND_BLOCK};
    size_t len = sizeof h + n * sizeof(struct record);
    uint8_t *buf = malloc(full ? PL_NAND_BLOCK : len);
    if (!buf)
        goto done;
    if (prepare && prepare()) {
        errno = EIO;
        goto done;
    }
    // Discard only an unpublished temporary file from an earlier attempt.
    if (unlink(tmp) && errno != ENOENT)
        goto done;
    int fd = open(tmp, O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC, 0644);
    if (fd < 0)
        goto done;
    struct record *r = (struct record *)(buf + sizeof h);
    if (full) {
        rc = 0;
        for (unsigned b = 0; b < PL_NAND_BLOCKS; b++) {
            if (read_block(b, buf)) {
                errno = EIO;
                rc = -1;
                break;
            }
            rc = transfer(fd, buf, PL_NAND_BLOCK, (off_t)b * PL_NAND_BLOCK, 1);
            if (rc)
                break;
        }
    } else {
        memcpy(buf, &h, sizeof h);
        unsigned i = 0;
        for (unsigned b = 0; b < PL_NAND_BLOCKS; b++) {
            if (!todo[b])
                continue;
            r[i].block = b;
            if (read_block(b, r[i].data)) {
                errno = EIO;
                break;
            }
            i++;
        }
        if (i == n) {
            uint32_t crc = checksum(buf, len);
            rc = transfer(fd, buf, len, 0, 1);
            if (!rc)
                rc = transfer(fd, &crc, sizeof crc, len, 1);
        }
    }
    if (finish(fd, rc)) {
        int err = errno;
        unlink(tmp);    // a full card: leave the space to other files
        errno = err;
        rc = -1;
        goto done;
    }
    rc = rename(tmp, full ? path : wal);
    if (rc || (rc = syncfs(dir)))
        goto done;
    if (!full)
        rc = apply(dir, path, wal, r, n);
done:
    free(buf);
    // Never clear a mark the guest set again while we were writing.
    if (rc && dirty)
        for (unsigned b = 0; b < PL_NAND_BLOCKS; b++)
            if (todo[b])
                dirty[b] = 1;
    return rc ? -1 : (int)n;
}

int nand_commit(const char *path, volatile uint8_t *dirty, int (*prepare)(void),
                int (*read_block)(unsigned, void *))
{
    char *parent = strdup(path);
    char *wal = malloc(strlen(path) + sizeof ".wal");
    char *tmp = malloc(strlen(path) + sizeof ".wal.tmp");
    int rc = -1;
    if (!parent || !wal || !tmp)
        goto out;
    sprintf(wal, "%s.wal", path);
    sprintf(tmp, "%s.wal.tmp", path);
    char *slash = strrchr(parent, '/');
    if (slash)
        slash[slash == parent] = 0;
    int dir = open(slash ? parent : ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dir < 0)
        goto out;
    // Serialize autosave, explicit export and recovery across controller processes.
    if (!flock(dir, LOCK_EX)) {
        rc = recover(dir, path, wal);
        // Not for an export: that may name any file. The blocks of a log that failed in this run are still marked.
        if (rc < 0 && errno == EBADMSG && (!read_block || dirty))
            rc = rescue(dir, path, wal);
        if (rc >= 0 && read_block)
            rc = save(dir, path, wal, tmp, rc == NAND_READY || rc == NAND_OLDER, dirty, prepare, read_block);
    }
    close(dir);
out:
    if (rc < 0)
        perror(path);
    free(tmp);
    free(wal);
    free(parent);
    return rc;
}

int nand_recover(const char *path)
{
    return nand_commit(path, NULL, NULL, NULL);
}
