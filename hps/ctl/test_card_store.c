// SPDX-License-Identifier: GPL-3.0-or-later
// Run with a fresh disposable directory on the filesystem being tested.
#define _GNU_SOURCE
#include "card_store.h"
#include "../common/n70_card.h"

#include <assert.h>
#include <dirent.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

enum { ROOT = 257, DATA = 289, SPC = 64, BS = 512 };

static void put(uint8_t *p, uint32_t v, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; i++, v >>= 8)
        p[i] = v;
}

static uint32_t get16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t lba(uint32_t cluster) { return DATA + (cluster - 2) * SPC; }

static void path(char *p, const char *root, const char *name)
{
    assert(snprintf(p, 1024, "%s/%s", root, name) < 1024);
}

static void file(const char *root, const char *name, const char *content, off_t off)
{
    char p[1024];
    path(p, root, name);
    int fd = open(p, O_CREAT | O_WRONLY | O_EXCL, 0644);
    assert(fd >= 0);
    assert(pwrite(fd, content, strlen(content), off) == (ssize_t)strlen(content));
    assert(!close(fd));
}

static void verify(const char *root, const char *name, const char *value)
{
    char p[1024], contents[128];
    path(p, root, name);
    int fd = open(p, O_RDONLY);
    assert(fd >= 0);
    assert(read(fd, contents, sizeof contents) == (ssize_t)strlen(value));
    assert(!memcmp(contents, value, strlen(value)));
    assert(!close(fd));
}

static uint32_t locate(uint8_t *root, const char *alias, unsigned *slot)
{
    for (unsigned i = 0; i < BS / 32; i++) {
        if (!memcmp(root + 32 * i, alias, 11)) {
            if (slot)
                *slot = i;
            return get16(root + 32 * i + 26);
        }
    }
    abort();
}

// What the worker does when the phone dismounts the card: mark the journal, then write it back.
static int eject(struct card_store *c) { return card_mark(c) || card_commit(c); }

static int exists(const char *root, const char *name)
{
    char p[1024];
    path(p, root, name);
    return !access(p, F_OK);
}

static void guest_create(struct card_store *c, uint32_t cluster, const char *alias, const char *content)
{
    uint8_t root[BS], fat[BS], data[BS] = {0};
    assert(!card_read(c, ROOT, 1, root));
    assert(!card_read(c, 1 + cluster / 256, 1, fat));
    unsigned slot = 0;
    while (slot < BS / 32 && root[32 * slot] && root[32 * slot] != 0xe5)
        slot++;
    assert(slot < BS / 32);
    uint8_t *e = root + 32 * slot;
    memset(e, 0, 32);
    memcpy(e, alias, 11);
    e[11] = 0x20;
    put(e + 26, cluster, 2);
    put(e + 28, (uint32_t)strlen(content), 4);
    put(fat + (cluster % 256) * 2, 0xffff, 2);
    memcpy(data, content, strlen(content));
    assert(!card_write(c, lba(cluster), 1, data));
    assert(!card_write(c, 1 + cluster / 256, 1, fat));
    assert(!card_write(c, 129 + cluster / 256, 1, fat));
    assert(!card_write(c, ROOT, 1, root));
}

// Power cuts: a child process ends at its Nth syncfs, the last thing it does.
static int cut_after;

int syncfs(int fd)
{
    int rc = (int)syscall(SYS_syncfs, fd);
    if (cut_after && !--cut_after)
        _exit(7);
    return rc;
}

// Replace a file, remove one and add one, then cut the write-back off at each of its syncs in turn. Every time the
// next open has to end with the folder as the phone left it.
static void interrupted_write_backs(const char *parent)
{
    for (int n = 1;; n++) {
        char home[1024], name[32];
        snprintf(name, sizeof name, "cut-%d", n);
        path(home, parent, name);
        assert(!mkdir(home, 0755));
        file(home, "CHANGE.DAT", "before", 0);
        file(home, "GONE.DAT", "to be removed", 0);
        pid_t child = fork();
        assert(child >= 0);
        if (!child) {
            uint8_t root[BS], data[BS] = {0};
            unsigned changed, gone;
            struct card_store *c = card_open(home);
            assert(c && !card_read(c, ROOT, 1, root));
            uint32_t cluster = locate(root, "CHANGE  DAT", &changed);
            locate(root, "GONE    DAT", &gone);
            memcpy(data, "after!", 6);
            assert(!card_write(c, lba(cluster), 1, data));
            root[32 * gone] = 0xe5;
            assert(!card_write(c, ROOT, 1, root));
            guest_create(c, 4000, "NEW     DAT", "added");
            assert(!card_mark(c));
            cut_after = n;
            assert(!card_commit(c));
            _exit(0);
        }
        int status;
        assert(waitpid(child, &status, 0) == child && WIFEXITED(status));
        struct card_store *c = card_open(home);
        assert(c);
        card_close(c);
        verify(home, "CHANGE.DAT", "after!");
        verify(home, "NEW.DAT", "added");
        assert(!exists(home, "GONE.DAT") && !exists(home, ".n70-storage/publishing"));
        if (!WEXITSTATUS(status)) {
            printf("interrupted write-back: recovered from %d cuts\n", n - 1);
            return;
        }
        assert(WEXITSTATUS(status) == 7);
    }
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *home = argv[1];
    assert(home[0] && strcmp(home, "/"));
    DIR *dir = opendir(home);
    assert(dir);
    for (struct dirent *e; (e = readdir(dir));)
        assert(!strcmp(e->d_name, ".") || !strcmp(e->d_name, ".."));
    assert(!closedir(dir));
    uint8_t buf[BS], root[BS], save[BS] = {0};
    uint32_t sector;
    const uint32_t big_offset = 68u * 1024u * 1024u;
    const char *value = "E: can save and read this";
    char p[1024];
    file(home, "LARGE.BIN", "past 64 MiB", big_offset);
    file(home, "lowercase.txt", "case and names", 0);
    // Verify that the open handle is independent from host reads and refuses races with host writes.
    struct card_store *c = card_open(home);
    assert(c && card_writable(c));
    assert(!card_read(c, 0, 1, buf));
    assert(buf[13] == SPC && buf[510] == 0x55 && buf[511] == 0xaa);
    assert((uint32_t)(buf[32] | buf[33] << 8 | buf[34] << 16 | buf[35] << 24) == N70CARD_SECTORS);
    assert(!card_read(c, ROOT, 1, root));
    uint32_t file_start = locate(root, "LARGE   BIN", NULL);
    assert(!card_read(c, lba(file_start) + big_offset / BS, 1, buf));
    assert(!memcmp(buf, "past 64 MiB", 11));
    assert(!card_read(c, N70CARD_SECTORS - 1, 1, buf) && !buf[0]);
    assert(card_read(c, N70CARD_SECTORS - 1, 2, buf));
    assert(card_write(c, 0, 1, buf));
    guest_create(c, 4000, "SAVE    DAT", value);
    assert(!card_mark(c));
    guest_create(c, 4064, "HALF    DAT", "unfinished update");    // no mark after it
    card_close(c);
    // Power lost: also only part of the next record header reached disk. Opening writes the journal back up to its
    // last mark; the unfinished update and the torn record are dropped.
    path(p, home, ".n70-storage/pending");
    int journal = open(p, O_WRONLY | O_APPEND);
    assert(journal >= 0 && write(journal, "torn", 4) == 4 && !close(journal));
    c = card_open(home);
    assert(c);
    verify(home, "SAVE.DAT", value);
    assert(!exists(home, "HALF.DAT"));
    struct stat js;
    assert(!stat(p, &js) && js.st_size == 16);
    file(home, "NEW.MP3", "host added this while mounted", 0);
    guest_create(c, 4000, "MORE    DAT", "written while the host added a file");
    assert(!eject(c));
    card_close(c);
    verify(home, "MORE.DAT", "written while the host added a file");
    verify(home, "NEW.MP3", "host added this while mounted");
    verify(home, "lowercase.txt", "case and names");

    // Power lost, then the folder edited before the next start: the old journal cannot apply and is dropped.
    c = card_open(home);
    assert(c);
    guest_create(c, 4000, "LOST    DAT", "never written back");
    assert(!card_mark(c));
    card_close(c);
    file(home, "PC.TXT", "added on a PC", 0);
    c = card_open(home);
    assert(c);
    assert(!exists(home, "LOST.DAT"));
    assert(!stat(p, &js) && js.st_size == 16);
    card_close(c);

    // A write-back cut off by power loss after it had replaced MORE.DAT: the next open puts the original back and
    // runs the write-back again.
    c = card_open(home);
    assert(c && !card_read(c, ROOT, 1, root));
    sector = lba(locate(root, "MORE    DAT", NULL));
    memset(save, 'M', strlen("written while the host added a file"));
    assert(!card_write(c, sector, 1, save));
    assert(!card_mark(c));
    card_close(c);
    char stage[1024], more[1024], old[1024];
    path(stage, home, ".n70-storage/publishing");
    path(more, home, "MORE.DAT");
    path(old, home, ".n70-storage/publishing/old-0");
    // Here between reserving the name (exFAT, see install_new) and the rename: the new file is still staged.
    assert(!mkdir(stage, 0700) && !rename(more, old));
    file(home, "MORE.DAT", "", 0);
    file(stage, "new-0", (char *)save, 0);
    file(stage, "paths", "0 1 1 35 0 MORE.DAT\n", 0);
    c = card_open(home);
    assert(c);
    verify(home, "MORE.DAT", (char *)save);
    assert(access(stage, F_OK));
    card_close(c);
    // Planned operations never ran. A file and a folder made under those names since belong to the host.
    c = card_open(home);
    assert(c);
    guest_create(c, 4064, "NEWF    DAT", "a new phone file");
    assert(!card_mark(c));
    card_close(c);
    assert(!mkdir(stage, 0700));
    file(stage, "new-0", "a new phone file", 0);
    file(stage, "paths", "0 1 0 16 0 NEWF.DAT\n1 0 0 0 0 HOSTDIR\n", 0);
    path(p, home, "HOSTDIR");
    assert(!mkdir(p, 0755));
    file(p, "OWN.TXT", "the host's", 0);
    file(home, "NEWF.DAT", "a new", 0);
    c = card_open(home);
    assert(c);
    verify(home, "NEWF.DAT", "a new");
    verify(home, "HOSTDIR/OWN.TXT", "the host's");
    assert(access(stage, F_OK));
    card_close(c);

    // A file under an installed file's name that is not what was installed stays; the backup gives way to it.
    assert(!mkdir(stage, 0700));
    file(stage, "old-0", "the original", 0);
    file(stage, "paths", "0 1 1 8 0 NEWF.DAT\n", 0);
    c = card_open(home);
    assert(c);
    card_close(c);
    // The journal was already empty there, so only the stage is removed. With writes pending it is undone first.
    verify(home, "NEWF.DAT", "a new");
    assert(access(stage, F_OK));
    c = card_open(home);
    assert(c);
    guest_create(c, 4064, "LATE    DAT", "pending");
    assert(!card_mark(c));
    card_close(c);
    assert(!mkdir(stage, 0700));
    file(stage, "old-0", "the original", 0);
    file(stage, "paths", "0 1 1 8 0 NEWF.DAT\n", 0);
    c = card_open(home);
    assert(c);
    verify(home, "NEWF.DAT", "a new");
    assert(access(stage, F_OK));
    card_close(c);

    // Changed on both sides: the folder's version is kept, the phone's other changes are written back.
    c = card_open(home);
    assert(c && !card_read(c, ROOT, 1, root));
    sector = lba(locate(root, "MORE    DAT", NULL));
    memset(save, 'P', strlen("written while the host added a file"));
    assert(!card_write(c, sector, 1, save));
    guest_create(c, 4064, "OTHER   DAT", "phone only");
    assert(!unlink(more));
    file(home, "MORE.DAT", "host version", 0);
    assert(!eject(c));
    card_close(c);
    verify(home, "MORE.DAT", "host version");
    verify(home, "OTHER.DAT", "phone only");

    c = card_open(home);
    unsigned renamed;
    assert(c && !card_read(c, ROOT, 1, root));
    locate(root, "OTHER   DAT", &renamed);
    memcpy(root + 32 * renamed, "MOVED   DAT", 11);
    assert(!card_write(c, ROOT, 1, root));
    file(home, "MOVED.DAT", "host destination", 0);
    assert(!eject(c));
    card_close(c);
    verify(home, "OTHER.DAT", "phone only");
    verify(home, "MOVED.DAT", "host destination");

    c = card_open(home);
    assert(c && !card_read(c, ROOT, 1, root));
    unsigned save_slot = 0;
    sector = lba(locate(root, "SAVE    DAT", &save_slot));
    assert(!card_read(c, sector, 1, buf) && !memcmp(buf, value, strlen(value)));
    // Same-size in-place change, with no change to FAT timestamps or directory metadata.
    memset(save, 0, sizeof save);
    memset(save, 'A', strlen(value));
    assert(!card_write(c, sector, 1, save));
    assert(!eject(c));
    card_close(c);
    verify(home, "SAVE.DAT", (char *)save);

    c = card_open(home);
    assert(c && !card_read(c, ROOT, 1, root));
    (void)locate(root, "SAVE    DAT", &save_slot);
    root[32 * save_slot] = 0xe5;
    assert(!card_write(c, ROOT, 1, root));
    assert(!eject(c));
    card_close(c);
    path(p, home, "SAVE.DAT");
    assert(access(p, F_OK));

    char readonly[1024];
    path(readonly, home, "readonly");
    assert(!mkdir(readonly, 0755));
    file(readonly, "TEST.TXT", "protected", 0);
    path(p, readonly, "TEST.TXT");
    struct stat mode;
    assert(!stat(p, &mode));
    assert(!chmod(p, mode.st_mode & 0555));
    c = card_open(readonly);
    assert(c && !card_read(c, ROOT, 1, root));
    sector = lba(locate(root, "TEST    TXT", &save_slot));
    assert(root[32 * save_slot + 11] & 1);
    assert(card_write(c, sector, 1, save));
    root[32 * save_slot] = 0xe5;  // A raw directory write cannot bypass host protection either.
    assert(!card_write(c, ROOT, 1, root));
    assert(eject(c));
    verify(readonly, "TEST.TXT", "protected");
    card_close(c);
    c = card_open(readonly);
    assert(c && !card_read(c, sector, 1, buf) && !memcmp(buf, "protected", 9));
    card_close(c);

    char unsafe[1024];
    path(unsafe, home, "unsafe");
    assert(!mkdir(unsafe, 0755));
    path(p, unsafe, "SECRET.TXT");
    // exFAT does not implement symlinks. The Linux native run exercises this case.
    if (!symlink("../NEW.MP3", p)) {
        c = card_open(unsafe);
        assert(c);
        guest_create(c, 4000, "SECRET  TXT", "do not overwrite target");
        assert(!eject(c));      // the link keeps its name: the phone's file is not written through it
        verify(home, "NEW.MP3", "host added this while mounted");
        card_close(c);
    }

    char damaged[1024];
    path(damaged, home, "damaged");
    assert(!mkdir(damaged, 0755));
    file(damaged, "A.DAT", "keep this file", 0);
    c = card_open(damaged);
    assert(c && !card_read(c, ROOT, 1, root));
    uint32_t first = locate(root, "A       DAT", &save_slot);
    uint8_t *duplicate = root + 32 * (save_slot + 1);
    memcpy(duplicate, root + 32 * save_slot, 32);
    duplicate[0] = 'B';
    assert(!card_write(c, ROOT, 1, root));
    assert(eject(c));
    verify(damaged, "A.DAT", "keep this file");
    path(p, damaged, "B.DAT");
    assert(access(p, F_OK));
    path(p, damaged, "A.DAT");
    int change = open(p, O_WRONLY | O_APPEND);
    assert(change >= 0 && write(change, "!", 1) == 1 && !close(change));
    // An external writer changed a mounted file; stale sector mappings must fail.
    assert(card_read(c, lba(first), 1, buf));
    card_close(c);
    // The journal no longer fits the changed folder: the card opens with the folder as it is.
    c = card_open(damaged);
    assert(c);
    card_close(c);
    verify(damaged, "A.DAT", "keep this file!");
    assert(!exists(damaged, "B.DAT"));
    interrupted_write_backs(home);
    puts("PASS 1 GiB streaming, saves, update, delete, marks, power-loss recovery, folder edits, conflicts, "
         "protection and corrupted-FAT rejection");
    return 0;
}
