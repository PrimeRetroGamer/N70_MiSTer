// SPDX-License-Identifier: GPL-3.0-or-later
// Saves the phone's flash (nand_store.c), wallet and clock while it runs and after it stopped.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include "ctl.h"
#include "nand_store.h"

// Saves a small file, whole or not at all: temp file, fsync, rename, and syncfs, because the exFAT driver keeps folder
// entries in memory for a while (nand_store.c). 0: done
int save_file(const char *path, const void *data, size_t n)
{
    char tmp[128];
    int fd, error = 0;

    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0)
        return -1;
    errno = EIO;                            // what a short write leaves
    if (write(fd, data, n) != (ssize_t)n || fsync(fd) || rename(tmp, path) || syncfs(fd)) {
        error = errno;
        unlink(tmp);
    }
    close(fd);
    errno = error;
    return error ? -1 : 0;
}

uint64_t file_size(const char *path)        // 0: none there
{
    struct stat sb;

    return stat(path, &sb) ? 0 : (uint64_t)sb.st_size;
}

int wallet_save(void)                       // 1: saved, 0: empty, -1: failed
{
    static union {
        struct n70wallet wallet;
        uint8_t bytes[PL_WALLET_SIZE];
    } copy;
    static uint8_t old[PL_WALLET_SIZE + 1];     // one more: a longer file is not the same

    errno = EIO;
    if (ddr_read(PL_WALLET_BASE, copy.bytes, sizeof copy.bytes))
        return -1;
    if (copy.wallet.magic != N70WALLET_MAGIC || !copy.wallet.n || copy.wallet.n > N70WALLET_SLOTS)
        return 0;
    // The phone writes its key once, at its first start: a file left alone can't be hurt by a power cut
    FILE *f = fopen(F_WALLET, "rb");
    size_t n = f ? fread(old, 1, sizeof old, f) : 0;
    if (f)
        fclose(f);
    if (n == sizeof copy.bytes && !memcmp(old, copy.bytes, n))
        return 1;
    if (save_file(F_WALLET, copy.bytes, sizeof copy.bytes)) {
        perror(F_WALLET);
        return -1;
    }
    say("wallet: %u entries saved", copy.wallet.n);
    return 1;
}

static int clean_nand(void) { return mon_cmd(N70CMD_CLEAN, 0); }

// Refused once the core isn't ours: the DDR may then be another core's
static int read_nand_block(unsigned block, void *data)
{
    return ddr_read(PL_NAND_BASE + block * PL_NAND_BLOCK, data, PL_NAND_BLOCK) || !core_ready(0) ? -1 : 0;
}

// Saves the changed blocks: how many, or -1. live: the phone runs, so its caches are written out first
int nand_sync(int live)
{
    if (mrd(PL_NAND_SAVE_MARK) != N70_NSAVE_MAGIC)
        return 0;
    int n = nand_commit(F_NAND, pa_ptr(PL_NAND_DIRTY_BASE), live ? clean_nand : NULL, read_nand_block);
    if (n > 0)
        say("nand: saved %d blocks", n);
    return n;
}

static uint32_t nand_dirty_count(void)
{
    volatile uint8_t *dirty = pa_ptr(PL_NAND_DIRTY_BASE);
    uint32_t n = 0;

    for (uint32_t b = 0; b < PL_NAND_BLOCKS; b++)
        n += dirty[b] != 0;
    return n;
}

// A failed save is tried again, but play goes on and its progress would be lost: say so, once a minute.
static void save_failed(int err)
{
    static uint64_t next;

    if (mono_ms() < next)
        return;
    next = mono_ms() + 60000u;
    osd("info 6000", err == ENOSPC ? "Can't save.\nMiSTer's SD card is full." :
                                     "Can't save.\nLog: /tmp/n70autosave.log");
}

// what the phone's small stores were at when they were last saved
struct small_saves {
    uint32_t wallet, clock;
};

static uint32_t wallet_gen(void) { return mrd(PL_WALLET_BASE + (uint32_t)offsetof(struct n70wallet, gen)); }

// The wallet and the clock are saved at once: few writes, and the wallet's key must not be lost
static void save_small(struct small_saves *done)
{
    uint32_t gen = wallet_gen();

    if (gen != done->wallet) {
        int rc = wallet_save();
        if (rc > 0)
            done->wallet = gen;
        else if (rc < 0)
            save_failed(errno);
    }
    gen = mrd(ST(clock_gen));
    if (gen != done->clock) {
        if (!clock_save())
            done->clock = gen;
        else
            save_failed(errno);
    }
}

// Saves the flash once the set of changed blocks stops growing (the phone's file server writes in bursts), or after
// 30 s of steady writing. Called every 2 s
static void save_nand(void)
{
    static uint32_t last, age;
    uint32_t n;

    if (mrd(PL_NAND_SAVE_MARK) != N70_NSAVE_MAGIC)
        return;
    n = nand_dirty_count() + (access(F_NAND, F_OK) ? 1u : 0u);
    if (!n) {
        last = age = 0;
        return;
    }
    age += 2;
    if (n != last && age < 30) {
        last = n;
        return;
    }
    if (nand_sync(1) < 0)
        save_failed(errno);
    last = age = 0;
}

// The monitor stopped: the last save. Not when it parked because the core went: what is in DDR may soon be another
// core's, even before Main updates CORENAME
static void save_parked(const struct small_saves *done)
{
    if (mrd(ST(state)) != N70ST_STATE_PARKED || mrd(ST(park_reason)) == N70ST_PARK_CORE_EXIT)
        return;
    if (wallet_gen() != done->wallet)
        wallet_save();
    if (mrd(ST(clock_gen)) != done->clock)
        clock_save();
    nand_sync(0);
}

// MiSTer got its time after the phone started: passes it on, as of the monitor's start, just before ours. The phone
// asks the user only if it has none by its second clock read (mon/clock.c).
static void pass_time(uint64_t started)
{
    uint32_t now;

    if (mrd(ST(clock_unix)) || !(now = clock_now()))
        return;
    uint32_t late = (uint32_t)((mono_ms() - started) / 1000u);
    mwr(ST(clock_unix), now - late);
    say("clock: MiSTer's time arrived %u s after the phone started", late);
}

// Runs beside the phone, as a process of its own, until the monitor stops
int cmd_autosave(void)
{
    int lock = open(F_SAVE_LOCK, O_CREAT | O_RDWR, 0644);
    struct small_saves done = { .wallet = wallet_gen(), .clock = mrd(ST(clock_gen)) };
    uint64_t started = mono_ms();

    if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB)) {
        puts("autosave already running");
        return 1;
    }
    for (;;) {
        sleep(2);
        if (!core_ready(0)) {
            // another core replaced ours (CORENAME can lag behind the FPGA): what is in DDR now may be its
            say("autosave: the core has gone: ends without saving");
            return 0;
        }
        if (!mon_live()) {
            save_parked(&done);
            say("autosave: the monitor stopped");
            return 0;
        }
        pass_time(started);
        save_small(&done);
        save_nand();
    }
}
