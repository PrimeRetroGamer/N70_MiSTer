// SPDX-License-Identifier: GPL-3.0-or-later
// Starts the phone with its helpers, and stops and saves it.
#include <errno.h>
#include <fcntl.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include "../common/n70_keyboard.h"
#include "../common/n70_net.h"
#include "ctl.h"
#include "nand_store.h"

#define ROM_AT          0x00100000u     // the ROM image's place in the phone's SDRAM
#define ROM_SIZE        0x01000000u
#define NAND_PAGES      131072u
#define NAND_USER       (0xAC0u * 32u)  // the first page after the firmware's, which the phone formats itself
#define PAGE            512u
#define PAGE_SPARE      528u            // with its spare bytes
#define START_REASON    0xC08u          // in the phone's SRAM, where its boot loader leaves it
#define START_POWER_ON  0x1u

struct start {
    const char *nand;                   // the saved phone, NULL: a new one
    uint32_t opts;                      // N70BOOT_*
    int internet;
};

static int load_file(const char *path, uint32_t pa, uint32_t max)       // 0: loaded
{
    static uint8_t buf[1 << 20];
    FILE *f = fopen(path, "rb");
    uint32_t off = 0;
    const char *why = NULL;
    size_t n;

    if (!f) {
        say("%s: %s", path, strerror(errno));
        return -1;
    }
    while (!why && (n = fread(buf, 1, sizeof buf, f)) > 0) {
        if (off + n > max)
            why = "larger than its slot";
        else if (ddr_write(pa + off, buf, (uint32_t)n))
            why = "no access to DDR";
        off += (uint32_t)n;
        prog_add((uint32_t)n);
    }
    if (!why && ferror(f))
        why = strerror(errno);
    if (!why && !off)
        why = "empty file";
    fclose(f);
    if (why) {
        say("%s: %s", path, why);
        return -1;
    }
    say("loaded %s: %u bytes at %08x", path, off, pa);
    return 0;
}

// A new phone's flash: ape.bin in its main area up to NAND_USER, spares and everything above erased. The phone formats
// the rest at its first start.
static int build_nand(const char *ape)
{
    static uint8_t in[PAGE * 64], out[PAGE_SPARE * 64];
    FILE *f = fopen(ape, "rb");
    const char *why = NULL;

    if (!f) {
        say("%s: %s", ape, strerror(errno));
        return -1;
    }
    _Static_assert(NAND_USER % 64u == 0, "whole groups of pages");
    for (uint32_t page = 0; page < NAND_PAGES && !why; page += 64) {
        memset(in, 0xFF, sizeof in);
        if (page < NAND_USER) {
            size_t n = fread(in, 1, sizeof in, f);      // the file may end early: the rest stays erased

            if (ferror(f)) {
                why = strerror(errno);
                break;
            }
            if (!page && !n) {
                why = "empty file";
                break;
            }
        }
        for (uint32_t k = 0; k < 64; k++) {
            memcpy(out + k * PAGE_SPARE, in + k * PAGE, PAGE);
            memset(out + k * PAGE_SPARE + PAGE, 0xFF, PAGE_SPARE - PAGE);
        }
        if (ddr_write(PL_NAND_BASE + page * PAGE_SPARE, out, sizeof out))
            why = "no access to DDR";
        prog_add(sizeof out);
    }
    fclose(f);
    if (why) {
        say("%s: %s", ape, why);
        return -1;
    }
    say("new flash from %s", ape);
    return 0;
}

// Runs a program detached, with its output added to `log`
static void spawn(const char *path, const char *name, const char *argument, const char *log)
{
    pid_t child;

    if (access(path, X_OK)) {
        say("%s: not there", path);
        return;
    }
    child = fork();
    if (child == 0) {
        int fd = open(log, O_WRONLY | O_CREAT | O_APPEND, 0644);
        setsid();
        if (fd >= 0) {
            dup2(fd, STDOUT_FILENO);
            dup2(fd, STDERR_FILENO);
            close(fd);
        }
        execl(path, name, argument, (char *)NULL);
        _exit(1);
    }
    if (child > 0)
        say("%s started (log %s)", argument && !strcmp(name, "n70ctl") ? argument : name, log);
    else
        perror(name);
}

static void start_helper(const char *name, const char *argument)
{
    char path[64], log[64];

    snprintf(path, sizeof path, GAMES "/bin/%s", name);
    snprintf(log, sizeof log, "/tmp/%s.log", name);
    spawn(path, name, argument, log);
}

static uint32_t menu_options(void)      // the OSD's, as N70BOOT_*
{
    uint32_t osd = mrd(PL_FPGA_REGS_PA + N70C_OPTS);

    return ((osd >> N70C_OPT_BATTERY_SHIFT) & 15u) << N70BOOT_BATTERY_SHIFT |
           (osd & N70C_OPT_NO_SIM ? N70BOOT_NO_SIM : 0u);
}

static uint64_t bytes_to_load(const struct start *s)
{
    return file_size(F_MON) + file_size(F_ROM) + file_size(F_PATCH) +
           (s->nand ? file_size(s->nand) : NAND_PAGES * PAGE_SPARE);
}

static int load_phone(const struct start *s)            // 0: everything is in DDR
{
    // a fresh status page and log ring; the monitor fills the rest
    ddr_fill(PL_STATUS_BASE, 0x1000, 0);
    mwr(PL_LOG_BASE, 0);
    ddr_fill(PL_NAND_DIRTY_BASE, 0x2000, 0);
    ddr_fill(PL_SDRAM_BASE, ROM_AT, 0);
    if (load_file(F_ROM, PL_SDRAM_BASE + ROM_AT, PL_SDRAM_SIZE - ROM_AT))
        return -1;
    ddr_fill(PL_SRAM_BASE, PL_SRAM_SIZE, 0);
    // Without it the phone takes the start for one after a crash, and skips its start-up animation and tune.
    mwr(PL_SRAM_BASE + START_REASON, START_POWER_ON);
    ddr_fill(PL_DSPMEM_BASE, PL_DSPMEM_SIZE, 0);
    ddr_fill(PL_SDRAM_BASE + ROM_AT + ROM_SIZE, PL_SDRAM_SIZE - ROM_AT - ROM_SIZE, 0);
    if (s->nand ? load_file(s->nand, PL_NAND_BASE, PL_NAND_SIZE) : build_nand(F_APE))
        return -1;
    if (load_file(F_PATCH, PL_PATCH_BASE, PL_PATCH_SIZE))
        return -1;
    mwr(PL_NAND_SAVE_MARK, N70_NSAVE_MAGIC);        // this flash is the one nand.raw keeps
    return load_file(F_MON, PL_MON_BASE, PL_MON_SIZE);
}

// 0: loaded, or none yet; 1: damaged. It is set aside, or the phone's new key would be saved over it. -1: it can't be
static int load_wallet(void)
{
    int damaged = 0;

    if (replace_finish(F_WALLET))
        return -1;
    ddr_fill(PL_WALLET_BASE, PL_WALLET_SIZE, 0);
    if (!access(F_WALLET, F_OK)) {
        if (file_size(F_WALLET) == PL_WALLET_SIZE) {
            if (load_file(F_WALLET, PL_WALLET_BASE, PL_WALLET_SIZE))
                return -1;
            if (mrd(PL_WALLET_BASE) == N70WALLET_MAGIC &&
                mrd(PL_WALLET_BASE + offsetof(struct n70wallet, n)) <= N70WALLET_SLOTS)
                return 0;
        }
        if (set_aside(F_WALLET))
            return -1;
        sync();
        damaged = 1;
        ddr_fill(PL_WALLET_BASE, PL_WALLET_SIZE, 0);
    } else if (errno != ENOENT) {
        return -1;
    }
    mwr(PL_WALLET_BASE, N70WALLET_MAGIC);
    return damaged;
}

// The memory card, the keyboard and the Internet link, all in DDR before the monitor starts
static void start_services(struct start *s)
{
    static const struct n70_net empty;

    if (!start_card_worker()) {
        s->opts |= N70BOOT_CARD_HOST;
        say("card: worker started (log " F_CARD_LOG ")");
    } else {
        say("card: no worker, slot left empty");
    }
    if (s->internet && !s->nand && !(s->opts & N70BOOT_NO_SIM))
        s->opts |= N70BOOT_INTERNET_SETUP;
    mwr(ST(boot_opts), s->opts);
    mwr(PL_KEYBOARD_BASE, 0);            // not ready: the monitor arms the keyboard mailbox at guest boot
    mwr(PL_NET_BASE, 0);                // off before its queue indices are reset
    if (s->internet && ddr_write(PL_NET_BASE, &empty, sizeof empty)) {
        say("Internet: no access to the packet queues");
        s->internet = 0;
    }
}

static int run_monitor(void)            // 0: it runs
{
    char version[17];
    int rc;

    mwr(ST(state), N70ST_STATE_BOOT);
    rc = cpu1_take(PL_MON_BASE);
    if (rc) {
        say("take cpu1: %s", cpu1_error(rc));
        return -1;
    }
    for (int i = 0; i < 100 && mrd(ST(state)) == N70ST_STATE_BOOT; i++)
        usleep(10000);
    mon_version(version);
    say("monitor %s: state %u", version, mrd(ST(state)));
    return mrd(ST(state)) == N70ST_STATE_RUN ? 0 : -1;
}

static void start_helpers(const struct start *s)
{
    if (s->internet && !(s->opts & N70BOOT_NO_SIM))
        start_helper("n70net", NULL);
    start_helper("n70aud", NULL);
    start_helper("n70vid", NULL);
    if (core_ready(0))
        start_helper("n70midid", F_APE);
    spawn("/proc/self/exe", "n70ctl", "autosave", "/tmp/n70autosave.log");
}

static int start_failed(void)
{
    if (mrd(ST(boot_opts)) & N70BOOT_CARD_HOST)
        mwr(PL_MMC_IO + (uint32_t)offsetof(struct n70card_io, stop), 1);
    return 1;
}

// Shown for a while before the loading bar takes its place
static void tell_damaged(const char *text)
{
    osd("info 6000", text);
    for (int i = 0; i < 50 && core_ready(0); i++)
        usleep(100000);
}

int cmd_boot(void)
{
    struct start s = { .nand = F_NAND, .internet = 1 };
    int found, wallet;

    if (mon_live()) {
        puts("monitor already running (stop it first)");
        return 1;
    }
    if (!core_ready(0)) {
        say("the N70 core is not loaded");
        return 1;
    }
    mkdir("/media/fat/saves", 0755);
    if (mkdir(SAVES, 0755) && errno != EEXIST)
        perror(SAVES);
    enter_folder();
    // Never make a new flash over an unreadable one or one with changes still in its journal
    found = nand_recover(s.nand);
    if (found < 0) {
        say("%s can't be read: not started", s.nand);
        return START_NO_SAVES;
    }
    wallet = load_wallet();
    if (wallet < 0) {
        say("%s can't be read: not started", F_WALLET);
        return START_NO_SAVES;
    }
    if (found == NAND_OLDER)
        tell_damaged("Last save was damaged.\nStarting from the one\nbefore it.");
    if (found == NAND_LOST)
        tell_damaged("Saves are damaged.\nStarting as a new phone.");
    else if (wallet)
        tell_damaged("Java keys are damaged.\nReinstall Java games\nif they don't start.");
    if (found == NAND_NONE || found == NAND_LOST)
        s.nand = NULL;
    if (!core_ready(0))
        return 0;
    s.opts = menu_options();
    mwr(PL_FPGA_REGS_PA + N70C_BOOT, 0);
    prog_start(bytes_to_load(&s));
    if (load_phone(&s))
        return 1;
    clock_start();
    if (!core_ready(0)) {
        say("the N70 core left during the start");
        return 0;
    }
    start_services(&s);
    if (!core_ready(0))
        return 0;
    int failed = run_monitor();
    if (!core_ready(0))
        return 0;                       // the watcher returns core 1 after a core exit
    if (failed)
        return start_failed();
    start_helpers(&s);
    return 0;
}

// The parked phone's last save, after the autosaver has finished its own. 0: saved
static int save_stopped(void)
{
    int lock = open(F_SAVE_LOCK, O_CREAT | O_RDWR, 0644), failed = 0;

    if (lock < 0 || flock(lock, LOCK_EX)) {
        perror(F_SAVE_LOCK);
        failed = 1;
    } else {
        failed |= nand_sync(0) < 0;
        failed |= wallet_save() < 0;
        failed |= clock_save() != 0;
    }
    if (lock >= 0)
        close(lock);
    return failed;
}

int cmd_stop(void)
{
    int rc, saved = 0, card = CARD_OK;

    if (mon_live() && mrd(ST(boot_opts)) & N70BOOT_CARD_HOST)
        card = cmd_card(N70CARD_EJECT);
    rc = cpu1_recover();
    say("cpu1 %s (%s)", cpu1_state(), cpu1_error(rc));
    if (core_ready(0))
        mwr(PL_FPGA_REGS_PA + N70C_VIBRA, 0);   // nobody ends a vibration now
    // A parked phone is saved even if Linux did not get core 1 back: the next start loads over its DDR
    if (mrd(ST(state)) == N70ST_STATE_PARKED && mrd(ST(park_reason)) != N70ST_PARK_CORE_EXIT) {
        if (save_stopped()) {
            say("the last save failed: the phone stays stopped with its data in DDR");
            return STOP_UNSAVED;
        }
        saved = 1;
    }
    if (rc && mrd(ST(state)) == N70ST_STATE_RUN)
        return STOP_LOST;
    if (rc)
        return saved ? STOP_NO_CPU1 : 1;
    return card != CARD_OK ? STOP_CARD_KEPT : 0;
}

// Holds the power key for ms: short for the profile list, long to switch the phone off
int cmd_power(uint32_t ms)
{
    const uint32_t down[4] = {1}, up[4] = {0};
    uint32_t taken[4];

    if (mon_send(N70CMD_POWER, down, taken) || !taken[0]) {
        puts("the phone takes no keys");
        return 1;
    }
    usleep(ms * 1000u);
    return mon_send(N70CMD_POWER, up, taken) || !taken[0];
}
