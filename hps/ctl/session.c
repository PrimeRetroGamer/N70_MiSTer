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

struct start {
    const char *mon, *rom, *ape, *patch, *nand, *card_dir;
    uint32_t io_log, opts;              // opts: N70BOOT_*
    int fpga, save, card, internet;
    int attached;                       // the N70 core is loaded and gets the phone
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
    int bad = 0;

    if (!f) {
        say("%s: %s", ape, strerror(errno));
        return -1;
    }
    _Static_assert(NAND_USER % 64u == 0, "whole groups of pages");
    for (uint32_t page = 0; page < NAND_PAGES && !bad; page += 64) {
        memset(in, 0xFF, sizeof in);
        if (page < NAND_USER && fread(in, 1, sizeof in, f) == 0)
            memset(in, 0xFF, sizeof in);
        for (uint32_t k = 0; k < 64; k++) {
            memcpy(out + k * PAGE_SPARE, in + k * PAGE, PAGE);
            memset(out + k * PAGE_SPARE + PAGE, 0xFF, PAGE_SPARE - PAGE);
        }
        bad = ddr_write(PL_NAND_BASE + page * PAGE_SPARE, out, sizeof out);
        prog_add(sizeof out);
    }
    fclose(f);
    say("new flash from %s%s", ape, bad ? ": no access to DDR" : "");
    return bad;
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

// Only a named memcard-* folder beside the phone's own may stand in for it
static int card_dir_ok(const char *dir)
{
    static const char prefix[] = F_CARD "-";
    const char *suffix = !strncmp(dir, prefix, sizeof prefix - 1u) ? dir + sizeof prefix - 1u : "";

    return *suffix &&
           strspn(suffix, "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-_") == strlen(suffix);
}

static int start_options(struct start *s, int argc, char **argv)        // 0: understood
{
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i], *value = i + 1 < argc ? argv[i + 1] : NULL;

        if (!strcmp(a, "--rom") && value) {
            s->rom = argv[++i];
        } else if (!strcmp(a, "--ape") && value) {
            s->ape = argv[++i];
        } else if (!strcmp(a, "--patch") && value) {
            s->patch = argv[++i];
        } else if (!strcmp(a, "--nand") && value) {
            s->nand = argv[++i];
        } else if (!strcmp(a, "--io-log") && value) {
            s->io_log = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (!strcmp(a, "--card-dir") && value) {
            s->card_dir = argv[++i];
            s->card = 1;
            if (!card_dir_ok(s->card_dir)) {
                puts("card: alternate folder must be a named memcard-* sibling under games/N70");
                return 1;
            }
        } else if (!strcmp(a, "--card")) {
            s->card = 1;
        } else if (!strcmp(a, "--no-card")) {
            s->card = 0;
        } else if (!strcmp(a, "--internet")) {
            s->internet = 1;
        } else if (!strcmp(a, "--no-internet")) {
            s->internet = 0;
        } else if (!strcmp(a, "--no-fpga")) {
            s->fpga = 0;
        } else if (!strcmp(a, "--no-save")) {
            s->save = 0;
        } else if (!strcmp(a, "--no-ape")) {
            s->ape = NULL;
        } else if (!strcmp(a, "--no-sim")) {
            s->opts |= N70BOOT_NO_SIM;
        } else if (!strncmp(a, "--", 2)) {
            printf("start: unknown option %s\n", a);
            return 1;
        } else {
            s->mon = a;
        }
    }
    if (s->patch && !s->rom) {
        puts("--patch needs --rom");
        return 1;
    }
    return 0;
}

// The core gets the phone: its menu settings, and the loading bar. 0: go on
static int attach_core(struct start *s)
{
    const char *const need[] = { s->rom, s->ape, s->patch };
    uint32_t opts = mrd(PL_FPGA_REGS_PA + N70C_OPTS);

    s->opts |= N70BOOT_FPGA_GPI | N70BOOT_BATTERY_MENU |
               (((opts >> N70C_OPT_BATTERY_SHIFT) & 15u) << N70BOOT_BATTERY_SHIFT);
    if (opts & N70C_OPT_NO_SIM)
        s->opts |= N70BOOT_NO_SIM;
    for (size_t i = 0; i < sizeof need / sizeof need[0]; i++)
        if (need[i] && access(need[i], F_OK) < 0 && errno == ENOENT) {
            perror(need[i]);
            return 1;
        }
    return 0;
}

static uint64_t bytes_to_load(const struct start *s)
{
    uint64_t n = file_size(s->mon) + (s->nand ? file_size(s->nand) : s->ape ? NAND_PAGES * PAGE_SPARE : 0u);

    if (s->rom)
        n += file_size(s->rom);
    if (s->ape)
        n += file_size(s->ape);
    if (s->patch)
        n += file_size(s->patch);
    return n;
}

static int load_phone(const struct start *s)            // 0: everything is in DDR
{
    // a fresh status page and log ring; the monitor fills the rest
    ddr_fill(PL_STATUS_BASE, 0x1000, 0);
    mwr(PL_LOG_BASE, 0);
    mwr(PL_PATCH_BASE, 0);
    mwr(ST(io_log_n), s->io_log);
    mwr(ST(boot_opts), s->opts);
    ddr_fill(PL_NAND_DIRTY_BASE, 0x2000, 0);
    if (s->rom) {
        ddr_fill(PL_SDRAM_BASE, ROM_AT, 0);
        if (load_file(s->rom, PL_SDRAM_BASE + ROM_AT, PL_SDRAM_SIZE - ROM_AT))
            return -1;
    }
    if (s->ape && load_file(s->ape, PL_NOR_BASE, PL_NOR_SIZE))
        return -1;
    if (s->rom) {
        ddr_fill(PL_SRAM_BASE, PL_SRAM_SIZE, 0);
        ddr_fill(PL_DSPMEM_BASE, PL_DSPMEM_SIZE, 0);
        ddr_fill(PL_SDRAM_BASE + ROM_AT + ROM_SIZE, PL_SDRAM_SIZE - ROM_AT - ROM_SIZE, 0);
    }
    if (s->nand ? load_file(s->nand, PL_NAND_BASE, PL_NAND_SIZE) : s->ape && build_nand(s->ape))
        return -1;
    if (s->patch && load_file(s->patch, PL_PATCH_BASE, PL_PATCH_SIZE))
        return -1;
    if (s->save && (s->nand || s->ape))
        mwr(PL_NAND_SAVE_MARK, N70_NSAVE_MAGIC);        // this flash is the one nand.raw keeps
    return load_file(s->mon, PL_MON_BASE, PL_MON_SIZE);
}

static void load_wallet(void)
{
    ddr_fill(PL_WALLET_BASE, PL_WALLET_SIZE, 0);
    if (!access(F_WALLET, R_OK) && !load_file(F_WALLET, PL_WALLET_BASE, PL_WALLET_SIZE) &&
        mrd(PL_WALLET_BASE) == N70WALLET_MAGIC)
        return;
    ddr_fill(PL_WALLET_BASE, PL_WALLET_SIZE, 0);
    mwr(PL_WALLET_BASE, N70WALLET_MAGIC);
}

// The memory card, the keyboard and the Internet link, all in DDR before the monitor starts
static void start_services(struct start *s)
{
    static const struct n70_net empty;

    if (s->card && !start_card_worker(s->card_dir, s->attached)) {
        s->opts |= N70BOOT_CARD_HOST;
        say("card: worker started (log " F_CARD_LOG ")");
    } else if (s->card) {
        say("card: no worker, slot left empty");
    }
    if (s->attached)
        s->opts |= N70BOOT_HOST_SIGNAL;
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
    if (s->ape && s->fpga && core_ready(0))
        start_helper("n70midid", s->ape);
    if (mrd(PL_NAND_SAVE_MARK) == N70_NSAVE_MAGIC || s->save)
        spawn("/proc/self/exe", "n70ctl", "autosave", "/tmp/n70autosave.log");
}

static int start_failed(void)
{
    if (mrd(ST(boot_opts)) & N70BOOT_CARD_HOST)
        mwr(PL_MMC_IO + (uint32_t)offsetof(struct n70card_io, stop), 1);
    return 1;
}

// Shown for a while before the loading bar takes its place
static void tell_damaged(int found)
{
    osd("info 6000", found == NAND_OLDER ? "Last save was damaged.\nStarting from the one\nbefore it." :
                                           "Saved phone was damaged.\nStarting as a new phone.");
    for (int i = 0; i < 50 && core_ready(0); i++)
        usleep(100000);
}

// boot: the phone as the watcher starts it. start: only what the options name
int cmd_start(int argc, char **argv)
{
    struct start s = { .mon = F_MON, .card_dir = F_CARD, .fpga = 1 };

    if (!strcmp(argv[0], "boot")) {
        s = (struct start){ .mon = F_MON, .rom = F_ROM, .ape = F_APE, .patch = F_PATCH, .nand = F_NAND,
                            .card_dir = F_CARD, .fpga = 1, .save = 1, .card = 1, .internet = 1 };
        mkdir("/media/fat/saves", 0755);
        if (mkdir(SAVES, 0755) && errno != EEXIST)
            perror(SAVES);
    }
    if (start_options(&s, argc, argv))
        return 1;
    if (mon_live()) {
        puts("monitor already running (stop it first)");
        return 1;
    }
    s.attached = s.fpga && core_ready(0);
    // Never make a new flash over an unreadable one or one with changes still in its journal
    if (s.nand && !strcmp(s.nand, F_NAND)) {
        int found = nand_recover(s.nand);
        if (found < 0) {
            say("%s can't be read: not started", s.nand);
            return START_NO_SAVES;
        }
        if (found == NAND_OLDER || found == NAND_LOST)
            tell_damaged(found);
        if (s.attached && !core_ready(0))
            return 0;
        if (found == NAND_NONE || found == NAND_LOST)
            s.nand = NULL;
    }
    if (s.attached) {
        if (attach_core(&s))
            return 1;
        if (!core_ready(0))
            return 0;
        mwr(PL_FPGA_REGS_PA + N70C_BOOT, 0);
        prog_start(bytes_to_load(&s));
    }
    if (load_phone(&s))
        return 1;
    load_wallet();
    clock_start();
    if (s.attached && !core_ready(0)) {
        say("the N70 core left during the start");
        return 0;
    }
    start_services(&s);
    if (s.attached && !core_ready(0))
        return 0;
    if (s.attached)
        mwr(ST(fpga), 1);               // guest boot hands the keypad and NAND controller to the core
    int failed = run_monitor();
    if (s.attached && !core_ready(0))
        return 0;                       // the watcher returns core 1 after a core exit
    if (failed)
        return start_failed();
    if (s.attached && !mrd(PL_PATCH_BASE)) {
        // the monitor without a phone needs the mailbox; a patched phone claims the core itself before it makes its
        // first device access
        mon_cmd(N70CMD_FPGA, 1);
    }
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
