// SPDX-License-Identifier: GPL-3.0-or-later
// n70ctl: load and run the N70 monitor on A9 core 1 and debug it, from a shell or over TCP.
//
//   n70ctl start [MON.BIN] [--rom core.rom] [--ape ape.bin] [--patch n70patch.bin] [--io-log N] [--internet]
//                                     load everything, take core 1, run (with a patch list: boot the guest)
//   n70ctl boot [MON.BIN] [--no-internet] start with the files in /media/fat/games/N70/{bin,firmware}
//   n70ctl internet-setup             send the stock browser's settings message on a running Internet-enabled core
//   n70ctl stop                   park the monitor, give core 1 back to Linux
//   n70ctl status | log [-f] [-n BYTES] | cmd [NAME [ARG...]] | cpu1
//   n70ctl peek PA [WORDS] | poke PA VALUE | dump PA LEN FILE
//   n70ctl keys                   keypad from the MiSTer's USB keyboards and gamepads (runs until killed)
//   n70ctl press KEY [KEY...]     tap keys (names: 0-9 * # up down left right ok lsk rsk menu send end c edit)
//   n70ctl nandsave [FILE]        save the NAND chip (default /media/fat/saves/N70/nand.raw, which boot then
//                                 loads instead of building a fresh one from ape.bin: no first-boot format)
//   n70ctl fpga                   N70 core: registers (keys, keypad interrupt, scan-out); boot hands it the
//                                 keypad by itself when the core is loaded
//   n70ctl watch                  started by MiSTer_n70 (hps/main): prepare the firmware files on first use, boot
//                                 the phone whenever the N70 core is loaded, give core 1 back when another core
//                                 replaces it
//   n70ctl autosave [FILE]        write NAND blocks the guest changed to FILE (default the nand.raw boot loads)
//                                 every few seconds once writes settle; boot starts it (--no-save: not),
//                                 stop saves what is left
//   n70ctl serve [PORT] [--lan]   line protocol: one command per line, output, then "ok" or "err CODE".
//                                 Listens on 127.0.0.1 (use an ssh tunnel); --lan opens it to the network,
//                                 with no authentication: anyone who can connect can write physical memory.
#define _GNU_SOURCE
#include <errno.h>
#include <dirent.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/input.h>
#include <poll.h>
#include <netinet/in.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "cpu1.h"
#include "card.h"
#include "../common/n70_net.h"
#include "../common/n70_keyboard.h"

#define DEFAULT_PORT 7070
#define GAME_DIR     "/media/fat/games/N70"     // bin/ (n70ctl, n70mon.bin, helpers, firmware tools), firmware/, memcard/
#define BIN_DIR      GAME_DIR "/bin"
#define FW_DIR       GAME_DIR "/firmware"       // the RM84 package files and what n70fw.py makes from them
#define SAVE_DIR     "/media/fat/saves/N70"     // the phone's own state: NAND (C:), clock, wallet

// ---- /dev/mem, strongly ordered (O_SYNC): only aligned word accesses ----

static int g_fd = -1;
struct mapc { uint32_t base; volatile uint8_t *p; };
static struct mapc g_map[16];
static int g_nmap;

static volatile uint8_t *pa_ptr(uint32_t pa)
{
    uint32_t base = pa & ~0xFFFFFu;
    int i;
    void *p;

    for (i = 0; i < g_nmap; i++)
        if (g_map[i].base == base)
            return g_map[i].p + (pa - base);
    if (g_fd < 0) {
        g_fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
        if (g_fd < 0) {
            perror("/dev/mem");
            exit(2);
        }
    }
    p = mmap(NULL, 0x100000, PROT_READ | PROT_WRITE, MAP_SHARED, g_fd, base);
    if (p == MAP_FAILED) {
        fprintf(stderr, "mmap %08x: %s (pa %08x, %d cached:", base, strerror(errno), pa, g_nmap);
        for (i = 0; i < g_nmap; i++)
            fprintf(stderr, " %08x", g_map[i].base);
        fprintf(stderr, ")\n");
        exit(2);
    }
    if (g_nmap == (int)(sizeof g_map / sizeof g_map[0])) {
        munmap((void *)g_map[0].p, 0x100000);
        memmove(g_map, g_map + 1, sizeof g_map - sizeof g_map[0]);
        g_nmap--;
    }
    g_map[g_nmap].base = base;
    g_map[g_nmap].p = p;
    g_nmap++;
    return (volatile uint8_t *)p + (pa - base);
}

static uint32_t mrd(uint32_t pa) { return *(volatile uint32_t *)pa_ptr(pa); }
static void mwr(uint32_t pa, uint32_t v) { *(volatile uint32_t *)pa_ptr(pa) = v; }

static int io_sys_read(void *c, const char *path, char *buf, int len)
{
    int fd = open(path, O_RDONLY), n;
    (void)c;
    if (fd < 0)
        return -errno;
    n = (int)read(fd, buf, (size_t)len - 1);
    close(fd);
    if (n < 0)
        return -errno;
    buf[n] = 0;
    return n;
}

static int io_sys_write(void *c, const char *path, const char *val)
{
    int fd = open(path, O_WRONLY), n;
    (void)c;
    if (fd < 0)
        return -errno;
    n = (int)write(fd, val, strlen(val));
    close(fd);
    return n < 0 ? -errno : 0;
}

static uint32_t io_rd32(void *c, uint32_t pa) { (void)c; return mrd(pa); }
static int io_wr32(void *c, uint32_t pa, uint32_t v) { (void)c; mwr(pa, v); return 0; }

static int io_mem_write(void *c, uint32_t pa, const void *buf, uint32_t len)
{
    const uint8_t *b = buf;
    uint32_t i, w;
    (void)c;
    if (pa & 3u)
        return -1;
    for (i = 0; i < len; i += 4) {
        w = 0;
        memcpy(&w, b + i, len - i < 4 ? len - i : 4);
        mwr(pa + i, w);
    }
    return 0;
}

static int io_mem_read(void *c, uint32_t pa, void *buf, uint32_t len)
{
    uint8_t *b = buf;
    uint32_t i, w;
    (void)c;
    if (pa & 3u)
        return -1;
    for (i = 0; i < len; i += 4) {
        w = mrd(pa + i);
        memcpy(b + i, &w, len - i < 4 ? len - i : 4);
    }
    return 0;
}

static void io_sleep(void *c, uint32_t ms) { (void)c; usleep(ms * 1000u); }

static int io_affinity(void *c, int all)
{
    cpu_set_t s;
    (void)c;
    CPU_ZERO(&s);
    CPU_SET(0, &s);
    if (all)
        CPU_SET(1, &s);
    return sched_setaffinity(0, sizeof s, &s);
}

static void io_log(void *c, const char *m) { (void)c; printf("cpu1: %s\n", m); }

static const struct n70_io g_io = {
    io_sys_read, io_sys_write, io_rd32, io_wr32, io_sleep, io_affinity, io_log, NULL
};

// ---- helpers ----

static uint32_t num(const char *s) { return (uint32_t)strtoul(s, NULL, 0); }

// names for n70ctl cmd (hps/common/n70_status.h)
static const struct { const char *name; uint32_t id; const char *use; } g_cmd_names[] = {
    { "ping", N70CMD_PING, "V: answers V + 1" },
    { "evlog", N70CMD_EVLOG, "1|0: routine event lines in the log" },
    { "prof", N70CMD_PROF, "1-6|0: where core 1's time goes, every 5 s" },
    { "cpuspeed", N70CMD_CPUSPEED, "N|0|1: instructions per ms, follow OSD, log stats" },
    { "jaudio", N70CMD_JAUDIO, "0|1|2: next Java app follows OSD, accelerated, stock" },
    { "lcdprof", N70CMD_LCDPROF, "1|0: count LCD traffic, stop and log" },
    { "mmcprof", N70CMD_MMCPROF, "1|0: card measurements, stop and log" },
    { "iotop", N70CMD_IOTOP, ": most-read I/O registers since last call" },
    { "audkeep", N70CMD_AUDKEEP, "US|0: sound queued before the next buffer, log stats" },
    { "rdva", N70CMD_RDVA, "VA [N]: guest words at VA" },
    { "pokeva", N70CMD_POKEVA, "VA NEW OLD: write a guest word if it holds OLD" },
    { "watch", N70CMD_WATCH, "VA|0: log stores to 8 bytes at VA" },
    { "fnprobe", N70CMD_FNPROBE, "VA N [MODE] [R1+1]: count a function's callers" },
    { "svclog", N70CMD_SVCLOG, "N: log the next N executive calls" },
    { "imblog", N70CMD_IMBLOG, "N|0: log the next N I-cache invalidates" },
    { "swtrace", N70CMD_SWTRACE, "N: record the next N thread switches" },
    { "javaclock", N70CMD_JAVACLOCK, "0|1|2|3: fine Java clock off, on, status, or follow OSD" },
    { "ptaudit", N70CMD_PTAUDIT, "1|0: check watched page tables at every TLB flush" },
};

// a command's mailbox id from its name; 0xFFFFFFFF if none
static uint32_t cmd_id(const char *s)
{
    for (unsigned i = 0; i < sizeof g_cmd_names / sizeof g_cmd_names[0]; i++)
        if (!strcmp(s, g_cmd_names[i].name))
            return g_cmd_names[i].id;
    return 0xFFFFFFFFu;
}

static int cmd_list(void)
{
    for (unsigned i = 0; i < sizeof g_cmd_names / sizeof g_cmd_names[0]; i++)
        printf("  %-9s %s\n", g_cmd_names[i].name, g_cmd_names[i].use);
    return 0;
}

// ---- OSD messages: MiSTer_n70 (hps/main/support/n70) shows each new /tmp/n70info once for ms milliseconds ----

static void osd_write(const char *head, const char *text)
{
    FILE *f = fopen("/tmp/n70info.tmp", "w");

    if (!f)
        return;
    fprintf(f, "%s\n%s", head, text);
    if (fclose(f) || rename("/tmp/n70info.tmp", "/tmp/n70info"))
        unlink("/tmp/n70info.tmp");
}

static void osd_info(int ms, const char *text)
{
    char head[32];

    snprintf(head, sizeof head, "info %d", ms);
    osd_write(head, text);
}

// a small note in the screen corner, for news that needs no answer
static void osd_note(int ms, const char *text)
{
    char head[32];

    snprintf(head, sizeof head, "note %d", ms);
    osd_write(head, text);
}

// a bar like Main's loading bar; text at most 27 characters
static void osd_progress(uint32_t done, uint32_t total, int ms, const char *text)
{
    char head[64];

    snprintf(head, sizeof head, "progress %u %u %d", done, total, ms);
    osd_write(head, text);
}

// Boot: the bar fills with the bytes loaded into DDR up to BOOT_LOADED percent; the watcher fills the rest
// while the phone starts, until its first frame.
#define BOOT_TEXT     "Starting Symbian..."
#define BOOT_LOADED   90u
#define BOOT_FRAME_MS 8000u     // usual time from loaded to the phone's first frame: sets the bar's pace
static uint64_t g_prog_done, g_prog_total;
static struct timespec g_prog_shown;

static void prog_add(uint32_t bytes)
{
    struct timespec now;

    if (!g_prog_total)
        return;
    g_prog_done += bytes;
    clock_gettime(CLOCK_MONOTONIC, &now);
    if ((now.tv_sec - g_prog_shown.tv_sec) * 1000 + (now.tv_nsec - g_prog_shown.tv_nsec) / 1000000 < 200)
        return;
    g_prog_shown = now;
    osd_progress((uint32_t)(g_prog_done * BOOT_LOADED / g_prog_total), 100u, 2000, BOOT_TEXT);
}

static uint64_t file_size(const char *path)
{
    struct stat sb;

    return path && !stat(path, &sb) ? (uint64_t)sb.st_size : 0;
}

static int load_file(const char *path, uint32_t pa, uint32_t max)
{
    FILE *f = fopen(path, "rb");
    static uint8_t buf[1 << 20];
    uint32_t off = 0;
    size_t n;

    if (!f) {
        printf("%s: %s\n", path, strerror(errno));
        return -1;
    }
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) {
        if (off + n > max) {
            printf("%s: larger than its slot (%u bytes)\n", path, max);
            fclose(f);
            return -1;
        }
        io_mem_write(NULL, pa + off, buf, (uint32_t)n);
        off += (uint32_t)n;
        prog_add((uint32_t)n);
    }
    if (ferror(f) || !off) {
        printf("%s: %s\n", path, ferror(f) ? strerror(errno) : "empty file");
        fclose(f);
        return -1;
    }
    fclose(f);
    printf("loaded %s: %u bytes at %08x\n", path, off, pa);
    return (int)off;
}

// NAND chip from ape.bin: its main area up to SOS-USER (block 0xAC0), spares and
// everything above erased; mednand formats the rest on the first boot
static int build_nand(const char *ape)
{
    static uint8_t in[512 * 64], out[528 * 64];
    FILE *f = fopen(ape, "rb");
    uint32_t page = 0, k, user = 0xAC0u * 32u;

    if (!f) {
        printf("%s: %s\n", ape, strerror(errno));
        return -1;
    }
    while (page < 131072u) {
        memset(in, 0xFF, sizeof in);
        if (page < user)        // user is a multiple of 64 pages
            if (fread(in, 1, sizeof in, f) == 0)
                memset(in, 0xFF, sizeof in);
        for (k = 0; k < 64; k++) {
            memcpy(out + k * 528, in + k * 512, 512);
            memset(out + k * 528 + 512, 0xFF, 16);
        }
        io_mem_write(NULL, PL_NAND_BASE + page * 528u, out, sizeof out);
        prog_add(sizeof out);
        page += 64;
    }
    fclose(f);
    printf("built NAND from %s (main area up to block 0xac0, rest erased)\n", ape);
    return 0;
}

static void fill(uint32_t pa, uint32_t len, uint32_t v)
{
    uint32_t i;
    for (i = 0; i < len; i += 4)
        mwr(pa + i, v);
}

static const char *state_name(uint32_t s)
{
    return s == N70ST_STATE_BOOT ? "boot" : s == N70ST_STATE_RUN ? "run" : s == N70ST_STATE_PARKED ? "parked" : "?";
}

static volatile struct n70st *st(void) { return (volatile struct n70st *)pa_ptr(PL_STATUS_BASE); }

// ---- commands ----

static int cmd_mailbox(uint32_t cmd, uint32_t arg);

static void core_name(char *name, size_t n)
{
    FILE *f = fopen("/tmp/CORENAME", "r");

    name[0] = 0;
    if (f) {
        if (!fgets(name, (int)n, f))
            name[0] = 0;
        fclose(f);
    }
    name[strcspn(name, "\r\n")] = 0;
}

static uint32_t n70_sideband(void)
{
    uint32_t status = mrd(PL_FPGAMGR_GPI);
    return (status & PL_N70_GPI_MASK) == PL_N70_GPI_READY ? status : 0;
}

// /tmp/CORENAME can still say N70 after the actual FPGA has been replaced.
static int n70_core(int verbose)
{
    char name[32];

    core_name(name, sizeof name);
    if (strcmp(name, "N70")) {
        if (verbose)
            printf("N70 core not loaded (now: '%s')\n", name);
        return 0;
    }
    if (mrd(PL_RSTMGR_BRGMODRST) & PL_BRGMODRST_RESET) {
        if (verbose)
            printf("HPS-to-FPGA bridges are in reset\n");
        return 0;
    }
    if (!n70_sideband()) {
        if (verbose)
            puts("N70 core is resetting or lacks its connection signal");
        return 0;
    }
    return 1;
}

static int cmd_fpga(void)
{
    uint32_t fb;

    if (!n70_core(1))
        return 1;
    fb = mrd(PL_FPGA_REGS_PA + N70C_FB);
    printf("N70 core version %u\n", mrd(PL_FPGA_REGS_PA + N70C_VERSION));
    printf("keys: pad/keyboard %07x, n70ctl %07x, keypad sees %07x, interrupt %u\n",
           mrd(PL_FPGA_REGS_PA + N70C_KEYS_HPS), mrd(PL_FPGA_REGS_PA + N70C_KEYS_SW),
           mrd(PL_FPGA_REGS_PA + N70C_KEYS), mrd(PL_FPGA_REGS_PA + N70C_IRQ) & 1u);
    printf("keypad: KBR %02x KBC %02x INT %u MASK %u\n", mrd(PL_FPGA_PA + 0xB5010u),
           mrd(PL_FPGA_PA + 0xB5014u), mrd(PL_FPGA_PA + 0xB5020u), mrd(PL_FPGA_PA + 0xB5028u));
    printf("screen: %u frames scanned, from %08x\n", fb >> 16, mrd(PL_FPGA_REGS_PA + N70C_FB_BASE));
    {
        uint32_t c = mrd(PL_FPGA_REGS_PA + N70C_AUD_CTL), w = mrd(PL_FPGA_REGS_PA + N70C_AUD_WR),
                 r = mrd(PL_FPGA_REGS_PA + N70C_AUD_RD), s = mrd(PL_FPGA_REGS_PA + N70C_AUD_STEP);
        printf("audio: %s%s, %u Hz, prime %u words, wr %05x rd %05x (%u bytes queued), %u underruns\n",
               c & 1u ? "on" : "off", c & 2u ? " stereo" : "", (uint32_t)(((uint64_t)s * 48000u + 0x80000000u) >> 32),
               c >> 16, w, r, (w - (r & ~7u)) & (PL_AUD_SIZE - 1u), mrd(PL_FPGA_REGS_PA + N70C_AUD_UNDER));
    }
    return 0;
}

// ---- NAND autosave ----

#define NAND_FILE SAVE_DIR "/nand.raw"
#define CARD_DIR  GAME_DIR "/memcard"   // the memory card's content (card.c)
#define WALLET_FILE SAVE_DIR "/wallet.bin"  // the modem's secure storage (struct n70wallet, mon/ssi.c)
#define CLOCK_FILE SAVE_DIR "/clock.txt"    // the phone's clock (UTC) minus MiSTer's, seconds (mon/ssi.c)

static int32_t clock_load(void)
{
    FILE *f = fopen(CLOCK_FILE, "r");
    long v = 0;

    if (!f)
        return 0;
    if (fscanf(f, "%ld", &v) != 1)
        v = 0;
    fclose(f);
    return (int32_t)v;
}

// the offset the phone last set, when it changed since boot (temp file, rename)
static int clock_save(void)
{
    int32_t v = (int32_t)mrd(N70_ST(clock_off));
    FILE *f;

    if (!mrd(N70_ST(clock_gen)))
        return 0;
    f = fopen(CLOCK_FILE ".tmp", "w");
    if (!f) {
        perror(CLOCK_FILE);
        return -1;
    }
    int failed = fprintf(f, "%ld\n", (long)v) < 0 || fflush(f) || fsync(fileno(f));
    if (fclose(f))
        failed = 1;
    if (failed || rename(CLOCK_FILE ".tmp", CLOCK_FILE)) {
        perror(CLOCK_FILE);
        unlink(CLOCK_FILE ".tmp");
        return -1;
    }
    printf("clock: offset %ld s saved to %s\n", (long)v, CLOCK_FILE);
    return 0;
}

// Save the wallet via a temporary file. Return 1 if saved, 0 if empty, and -1 on failure.
static int wallet_save(void)
{
    static uint8_t buf[PL_WALLET_SIZE];
    const struct n70wallet *w = (const struct n70wallet *)buf;
    FILE *f;

    io_mem_read(NULL, PL_WALLET_BASE, buf, sizeof buf);
    if (w->magic != N70WALLET_MAGIC || !w->n || w->n > N70WALLET_SLOTS)
        return 0;
    f = fopen(WALLET_FILE ".tmp", "wb");
    if (!f) {
        perror(WALLET_FILE);
        return -1;
    }
    // on disk before the rename: a power cut must leave the old wallet or the new one, never a torn file
    int failed = fwrite(buf, 1, sizeof buf, f) != sizeof buf || fflush(f) || fsync(fileno(f));
    if (fclose(f))
        failed = 1;
    if (failed || rename(WALLET_FILE ".tmp", WALLET_FILE)) {
        perror(WALLET_FILE);
        unlink(WALLET_FILE ".tmp");
        return -1;
    }
    printf("wallet: %u entries saved to %s\n", w->n, WALLET_FILE);
    return 1;
}

static volatile struct n70card_io *card_io(void) { return (void *)pa_ptr(PL_MMC_IO); }

static int card_core_ready(void) { return n70_sideband() != 0; }

static void card_notice(const char *text) { osd_note(3000, text); }

static int start_card_worker(const char *dir, int fpga)
{
    int lock = open("/tmp/n70-card-worker.lock", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock < 0)
        return -1;
    int acquired = 0;
    for (int i = 0; i < 200; i++) {
        if (!flock(lock, LOCK_EX | LOCK_NB)) {
            acquired = 1;
            break;
        }
        usleep(10000);
    }
    if (!acquired) {
        close(lock);
        return -1;
    }
    fill(PL_MMC_IO, sizeof(struct n70card_io), 0);
    fflush(NULL);
    pid_t child = fork();
    if (child == 0) {
        int log = open("/tmp/n70card.log", O_WRONLY | O_APPEND | O_CREAT | O_NOFOLLOW, 0644);
        int null = open("/dev/null", O_RDONLY);
        setsid();
        if (log < 0 || null < 0)
            _exit(1);
        dup2(log, STDOUT_FILENO);
        dup2(log, STDERR_FILENO);
        dup2(null, STDIN_FILENO);
        close(log);
        close(null);
        int rc = card_worker(dir, card_io(), (void *)pa_ptr(PL_MMC_BASE), st(), fpga ? card_core_ready : NULL,
                             fpga ? card_notice : NULL);
        close(lock);
        _exit(rc);
    }
    close(lock);
    if (child < 0)
        return -1;
    volatile struct n70card_io *io = card_io();
    for (int i = 0; i < 1200; i++) {
        if (io->ready == N70CARD_MAGIC)
            return 0;
        if (waitpid(child, NULL, WNOHANG) == child)
            return -1;
        usleep(10000);
    }
    io->stop = 1;
    return -1;
}

static int cmd_card(uint32_t command)
{
    if (!(st()->boot_opts & N70BOOT_CARD_HOST) || !n70_mon_live(&g_io)) {
        puts("card: no running folder-backed card service");
        return 1;
    }
    int lock = open("/tmp/n70-card-control.lock", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock < 0)
        return 1;
    if (flock(lock, LOCK_EX | LOCK_NB)) {
        close(lock);
        puts("card: another command is running");
        return 1;
    }
    volatile struct n70card_io *io = card_io();
    uint32_t control = io->control;
    int error = EBUSY;
    if (io->ready == N70CARD_MAGIC && control == io->control_ack) {
        io->command = command;
        __sync_synchronize();
        io->control = ++control;
        error = ETIMEDOUT;
        for (int i = 0; i < 6000 && st()->state == N70ST_STATE_RUN; i++) {
            if (io->control_ack == control) {
                __sync_synchronize();
                error = (int)io->control_error;
                break;
            }
            usleep(10000);
        }
    }
    close(lock);
    if (error)
        fprintf(stderr, "card: %s (details in /tmp/n70card.log)\n", strerror(error));
    else
        printf("card: %s\n", st()->mmc_sectors ? "inserted" : "ejected");
    return error != 0;
}

static int cmd_dump(uint32_t pa, uint32_t len, const char *path);

static int mailbox_quiet(uint32_t c, uint32_t a)
{
    int saved = dup(1), r;

    fflush(stdout);
    if (saved >= 0) {
        int nul = open("/dev/null", O_WRONLY);
        if (nul >= 0) {
            dup2(nul, 1);
            close(nul);
        }
    }
    r = cmd_mailbox(c, a);
    fflush(stdout);
    if (saved >= 0) {
        dup2(saved, 1);
        close(saved);
    }
    return r;
}

// Write the blocks the monitor marked into file, in place; the whole chip (temp file, rename) if file does not
// exist yet. live: the monitor is running, so it cleans core 1's cache first (a parked one already has).
// Returns blocks written, or -1 on failure. Dirty marks are restored to retry failed blocks.
static int nand_sync(const char *file, int live)
{
    volatile uint8_t *d = (volatile uint8_t *)pa_ptr(PL_NAND_DIRTY_BASE);
    static uint8_t buf[PL_NAND_BLOCK], todo[PL_NAND_BLOCKS];
    uint32_t b, n = 0, bad = 0;
    int fd;

    if (mrd(PL_NAND_SAVE_MARK) != N70_NSAVE_MAGIC)
        return 0;
    if (access(file, F_OK)) {
        char tmp[300];
        snprintf(tmp, sizeof tmp, "%s.tmp", file);
        for (b = 0; b < PL_NAND_BLOCKS; b++)
            d[b] = 0;
        __sync_synchronize();
        if ((live && mailbox_quiet(N70CMD_CLEAN, 0)) || cmd_dump(PL_NAND_BASE, PL_NAND_SIZE, tmp))
            return -1;
        if (rename(tmp, file)) {
            perror(file);
            return -1;
        }
        printf("nand: saved the whole chip to %s\n", file);
        return (int)PL_NAND_BLOCKS;
    }
    for (b = 0; b < PL_NAND_BLOCKS; b++) {
        todo[b] = d[b];
        if (todo[b]) {
            d[b] = 0;
            n++;
        }
    }
    if (!n)
        return 0;
    __sync_synchronize();
    fd = -1;
    if (!(live && mailbox_quiet(N70CMD_CLEAN, 0)))
        fd = open(file, O_WRONLY);
    if (fd < 0) {
        perror(file);
        for (b = 0; b < PL_NAND_BLOCKS; b++)
            if (todo[b])
                d[b] = 1;
        return -1;
    }
    for (b = 0; b < PL_NAND_BLOCKS; b++) {
        if (!todo[b])
            continue;
        io_mem_read(NULL, PL_NAND_BASE + b * PL_NAND_BLOCK, buf, PL_NAND_BLOCK);
        if (pwrite(fd, buf, PL_NAND_BLOCK, (off_t)b * PL_NAND_BLOCK) != (ssize_t)PL_NAND_BLOCK) {
            d[b] = 1;
            bad++;
        }
    }
    int flush_failed = fsync(fd);
    if (close(fd))
        flush_failed = -1;
    if (flush_failed) {
        perror(file);
        for (b = 0; b < PL_NAND_BLOCKS; b++)
            if (todo[b])
                d[b] = 1;
        return -1;
    }
    if (bad)
        printf("nand: %u blocks failed to write, kept for the next round\n", bad);
    printf("nand: saved %u block%s\n", n - bad, n - bad == 1 ? "" : "s");
    return bad ? -1 : (int)n;
}

static uint32_t nand_dirty_count(void)
{
    volatile uint8_t *d = (volatile uint8_t *)pa_ptr(PL_NAND_DIRTY_BASE);
    uint32_t b, n = 0;

    for (b = 0; b < PL_NAND_BLOCKS; b++)
        n += d[b] != 0;
    return n;
}

// runs beside the guest: save once the set of changed blocks stops growing (the file server writes in bursts),
// or after 30 s of steady writing; a final save when the monitor parks
static int cmd_autosave(const char *file)
{
    int lk = open("/tmp/n70autosave.lock", O_CREAT | O_RDWR, 0644);
    uint32_t n, last = 0, age = 0, wgen = mrd(PL_WALLET_BASE + 4u), g;
    uint32_t kgen = mrd(N70_ST(clock_gen));
    time_t t;
    char core0[32], core[32];

    setvbuf(stdout, NULL, _IOLBF, 0);
    if (lk < 0 || flock(lk, LOCK_EX | LOCK_NB)) {
        printf("autosave already running\n");
        return 1;
    }
    core_name(core0, sizeof core0);
    for (;;) {
        sleep(2);
        core_name(core, sizeof core);
        if (strcmp(core, core0)) {
            // another core replaced ours: what is in DDR now may be its, not the phone's
            t = time(0);
            printf("core now '%s': autosave ends without saving %s", core, ctime(&t));
            return 0;
        }
        if (!n70_mon_live(&g_io)) {
            // A hardware detach can park us before Main updates CORENAME.
            // Do not save from a DDR region Main is about to hand to another core.
            if (st()->state == N70ST_STATE_PARKED && st()->park_reason != N70ST_PARK_CORE_EXIT) {
                if (mrd(PL_WALLET_BASE + 4u) != wgen)
                    wallet_save();
                if (mrd(N70_ST(clock_gen)) != kgen)
                    clock_save();
                if (mrd(PL_NAND_SAVE_MARK) == N70_NSAVE_MAGIC)
                    nand_sync(file, 0);
            }
            t = time(0);
            printf("monitor stopped, autosave ends %s", ctime(&t));
            return 0;
        }
        // the wallet store: at once (a few writes, and its key must not be lost)
        if ((g = mrd(PL_WALLET_BASE + 4u)) != wgen) {
            t = time(0);
            printf("%.19s ", ctime(&t));
            if (wallet_save() > 0)
                wgen = g;
        }
        if ((g = mrd(N70_ST(clock_gen))) != kgen && !clock_save())
            kgen = g;
        if (mrd(PL_NAND_SAVE_MARK) != N70_NSAVE_MAGIC)
            continue;
        n = nand_dirty_count() + (access(file, F_OK) ? 1u : 0u);
        if (!n) {
            last = age = 0;
            continue;
        }
        age += 2;
        if (n != last && age < 30) {
            last = n;
            continue;
        }
        t = time(0);
        printf("%.19s ", ctime(&t));
        nand_sync(file, 1);
        last = age = 0;
    }
}

// These Linux helpers live beside n70ctl (in bin/) and exit when the monitor stops.
static void start_helper(const char *name, const char *argument)
{
    char path[PATH_MAX], log[64];
    ssize_t n = readlink("/proc/self/exe", path, sizeof path - 1u);
    if (n <= 0 || (size_t)n == sizeof path - 1u)
        return;
    path[n] = 0;
    char *slash = strrchr(path, '/');
    if (!slash || strlen(name) + 1u > (size_t)(path + sizeof path - (slash + 1)))
        return;
    strcpy(slash + 1, name);
    if (access(path, X_OK)) {
        printf("%s: helper unavailable\n", name);
        return;
    }
    snprintf(log, sizeof log, "/tmp/%s.log", name);
    pid_t child = fork();
    if (child == 0) {
        int fd = open(log, O_WRONLY | O_CREAT | O_APPEND, 0644);
        char *av[] = { (char *)name, (char *)argument, NULL };
        setsid();
        if (fd >= 0) {
            dup2(fd, 1);
            dup2(fd, 2);
            close(fd);
        }
        execv(path, av);
        _exit(1);
    }
    if (child > 0)
        printf("%s started (log %s)\n", name, log);
    else
        perror(name);
}

static int cmd_start(int argc, char **argv)
{
    const char *mon = BIN_DIR "/n70mon.bin", *rom = NULL, *ape = NULL, *patch = NULL, *nand = NULL;
    const char *card_dir = CARD_DIR;
    uint32_t iolog = 0, bopts = 0;
    int i, n, fpga = 1, save = 0, card = 0, internet = 0;

    if (!strcmp(argv[0], "boot")) {
        rom = FW_DIR "/core.rom";
        ape = FW_DIR "/ape.bin";
        patch = FW_DIR "/n70patch.bin";
        if (!access(NAND_FILE, R_OK))
            nand = NAND_FILE;
        save = 1;
        card = 1;
        internet = 1;
        mkdir("/media/fat/saves", 0755);
        if (mkdir(SAVE_DIR, 0755) && errno != EEXIST)
            perror(SAVE_DIR);
    }
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--rom") && i + 1 < argc)
            rom = argv[++i];
        else if (!strcmp(argv[i], "--ape") && i + 1 < argc)
            ape = argv[++i];
        else if (!strcmp(argv[i], "--patch") && i + 1 < argc)
            patch = argv[++i];
        else if (!strcmp(argv[i], "--nand") && i + 1 < argc)
            nand = argv[++i];
        else if (!strcmp(argv[i], "--no-fpga"))
            fpga = 0;
        else if (!strcmp(argv[i], "--no-save"))
            save = 0;
        else if (!strcmp(argv[i], "--no-card"))
            card = 0;
        else if (!strcmp(argv[i], "--card"))
            card = 1;
        else if (!strcmp(argv[i], "--card-dir") && i + 1 < argc) {
            card_dir = argv[++i];
            const char prefix[] = CARD_DIR "-";
            const char *suffix = !strncmp(card_dir, prefix, sizeof prefix - 1u) ? card_dir + sizeof prefix - 1u : "";
            if (!*suffix ||
                strspn(suffix, "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-_") != strlen(suffix)) {
                puts("card: alternate folder must be a named memcard-* sibling under games/N70");
                return 1;
            }
            card = 1;
        }
        else if (!strcmp(argv[i], "--no-ape"))
            ape = NULL;
        else if (!strcmp(argv[i], "--io-log") && i + 1 < argc)
            iolog = num(argv[++i]);
        else if (!strcmp(argv[i], "--no-sim"))
            bopts |= N70BOOT_NO_SIM;
        else if (!strcmp(argv[i], "--internet"))
            internet = 1;
        else if (!strcmp(argv[i], "--no-internet"))
            internet = 0;
        else if (!strncmp(argv[i], "--", 2)) {
            printf("start: unknown option %s\n", argv[i]);
            return 1;
        } else
            mon = argv[i];
    }
    if (patch && !rom) {
        printf("--patch needs --rom\n");
        return 1;
    }
    if (n70_mon_live(&g_io)) {
        printf("monitor already running (stop it first)\n");
        return 1;
    }
    int attached = fpga && n70_core(0);
    if (attached) {
        bopts |= N70BOOT_FPGA_GPI;
        uint32_t opts = mrd(PL_FPGA_REGS_PA + N70C_OPTS);
        if (opts & N70C_OPT_NO_SIM)
            bopts |= N70BOOT_NO_SIM;
        bopts |= N70BOOT_BATTERY_MENU | (((opts >> N70C_OPT_BATTERY_SHIFT) & 15u) << N70BOOT_BATTERY_SHIFT);
    }
    if (attached) {
        const char *const firmware[] = { rom, ape, patch };
        for (i = 0; i < (int)(sizeof firmware / sizeof firmware[0]); i++) {
            if (firmware[i] && access(firmware[i], F_OK) < 0 && errno == ENOENT) {
                perror(firmware[i]);
                return 1;
            }
        }
        if (!n70_core(0))
            return 0;
        mwr(PL_FPGA_REGS_PA + N70C_BOOT, 0);
        g_prog_done = 0;
        g_prog_total = file_size(rom) + file_size(patch) + file_size(mon) + file_size(ape) +
                       (nand ? file_size(nand) : ape ? 131072u * 528u : 0u);
        osd_progress(0, 100u, 2000, BOOT_TEXT);
    }
    {
        // fresh status page and log ring header; the monitor fills the rest
        fill(PL_STATUS_BASE, 0xFF0, 0);
        mwr(PL_LOG_BASE, 0);
        mwr(PL_PATCH_BASE, 0);
        mwr(N70_ST(io_log_n), iolog);
        mwr(N70_ST(boot_opts), bopts);
        fill(PL_NAND_DIRTY_BASE, 0x2000, 0);
    }
    if (rom) {
        fill(PL_SDRAM_BASE, 0x00100000u, 0);
        if (load_file(rom, PL_SDRAM_BASE + 0x00100000u, PL_SDRAM_SIZE - 0x00100000u) < 0)
            goto fail;
    }
    if (ape && load_file(ape, PL_NOR_BASE, PL_NOR_SIZE) < 0)
        goto fail;
    if (rom) {
        fill(PL_SRAM_BASE, PL_SRAM_SIZE, 0);
        fill(PL_DSPMEM_BASE, PL_DSPMEM_SIZE, 0);
        fill(PL_SDRAM_BASE + 0x00100000u + 0x01000000u, PL_SDRAM_SIZE - 0x01100000u, 0);  // RAM above the ROM image
    }
    if (nand ? load_file(nand, PL_NAND_BASE, PL_NAND_SIZE) < 0 : ape && build_nand(ape) < 0)
        goto fail;
    if (patch && load_file(patch, PL_PATCH_BASE, PL_PATCH_SIZE) < 0)
        goto fail;
    if (save && (nand || ape))
        mwr(PL_NAND_SAVE_MARK, N70_NSAVE_MAGIC);    // this NAND is the one nand.raw keeps
    n = load_file(mon, PL_MON_BASE, PL_MON_SIZE);
    if (n < 0)
        goto fail;
    fill(PL_WALLET_BASE, PL_WALLET_SIZE, 0);
    if (!access(WALLET_FILE, R_OK) && load_file(WALLET_FILE, PL_WALLET_BASE, PL_WALLET_SIZE) < 0)
        fill(PL_WALLET_BASE, PL_WALLET_SIZE, 0);
    if (mrd(PL_WALLET_BASE) != N70WALLET_MAGIC) {
        fill(PL_WALLET_BASE, PL_WALLET_SIZE, 0);
        mwr(PL_WALLET_BASE, N70WALLET_MAGIC);
    }
    {
        // the phone's clock (UTC: the phone adds its own time zone): MiSTer's now, and the offset the phone last set.
        // While MiSTer has no time yet (no RTC board, no network time) it sends 0 and the phone asks the user.
        time_t t = time(0);
        mwr(N70_ST(clock_unix), t >= 1735689600 ? (uint32_t)t : 0u);    // from 2025
        mwr(N70_ST(clock_off), (uint32_t)clock_load());
    }
    if (attached && !n70_core(0)) {
        puts("N70 core left during boot setup");
        return 0;
    }
    if (card && start_card_worker(card_dir, attached) == 0) {
        bopts |= N70BOOT_CARD_HOST;
        puts("card: Linux folder service started (log /tmp/n70card.log)");
    } else if (card) {
        puts("card: Linux folder service unavailable, slot left empty");
    }
    if (attached)
        bopts |= N70BOOT_HOST_SIGNAL;
    if (internet && !nand && !(bopts & N70BOOT_NO_SIM))
        bopts |= N70BOOT_INTERNET_SETUP;
    mwr(N70_ST(boot_opts), bopts);
    if (attached && !n70_core(0))
        return 0;
    if (attached)
        mwr(N70_ST(fpga), 1);       // guest boot hands the keypad and NAND controller to the core
    mwr(N70_KEYBOARD_PA, 0);  // not ready: the monitor arms the keyboard mailbox at guest boot
    mwr(PL_NET_BASE, 0);  // Disarm the bridge before resetting the queue indices.
    if (internet) {
        static const struct n70_net empty;
        if (io_mem_write(NULL, PL_NET_BASE, &empty, sizeof empty)) {
            puts("Internet: could not initialize shared packet queues");
            internet = 0;
        }
    }
    mwr(N70_ST(state), N70ST_STATE_BOOT);
    n = n70_cpu1_take(&g_io, PL_MON_BASE, 0);
    if (n) {
        printf("take cpu1: %s\n", n70_strerror(n));
        goto fail;
    }
    for (i = 0; i < 100 && st()->state == N70ST_STATE_BOOT; i++)
        usleep(10000);
    printf("monitor %s, version %.16s\n", state_name(st()->state), (const char *)st()->version);
    if (attached && !n70_core(0))
        return 0;  // the watcher returns CPU1 after a core exit
    if (st()->state != N70ST_STATE_RUN)
        goto fail;
    if (attached && !mrd(PL_PATCH_BASE)) {
        // The unpatched test monitor needs the mailbox. Patched firmware
        // claims the FPGA itself before it makes its first device access.
        printf("N70 core loaded: ");
        fflush(stdout);
        cmd_mailbox(N70CMD_FPGA, 1);     // the keypad moves to the FPGA; the core scans the screen out itself
    }
    if (internet && !(bopts & N70BOOT_NO_SIM))
        start_helper("n70net", NULL);
    start_helper("n70aud", NULL);
    start_helper("n70vid", NULL);
    if (ape && fpga && n70_core(0))
        start_helper("n70midid", ape);
    if (mrd(PL_NAND_SAVE_MARK) == N70_NSAVE_MAGIC || save) {
        pid_t p = fork();
        if (p == 0) {
            int fd = open("/tmp/n70autosave.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
            char *av[] = { (char *)"n70ctl", (char *)"autosave", NULL };
            setsid();
            if (fd >= 0) {
                dup2(fd, 1);
                dup2(fd, 2);
                close(fd);
            }
            execv("/proc/self/exe", av);
            _exit(1);
        }
        printf("autosave: NAND to %s (log /tmp/n70autosave.log)\n",
               mrd(PL_NAND_SAVE_MARK) == N70_NSAVE_MAGIC ? NAND_FILE : "(off)");
    }
    return 0;

fail:
    if (mrd(N70_ST(boot_opts)) & N70BOOT_CARD_HOST)
        card_io()->stop = 1;
    return 1;
}

static int cmd_stop(void)
{
    int rc, card_error = 0;

    if (n70_mon_live(&g_io)) {
        if (st()->boot_opts & N70BOOT_CARD_HOST)
            card_error = cmd_card(N70CARD_EJECT);
        rc = n70_mon_park(&g_io);
    } else {
        rc = n70_cpu1_recover(&g_io);
    }
    printf("cpu1 %s (%s)\n", n70_cpu1_state(&g_io), n70_strerror(rc));
    if (!rc && st()->state == N70ST_STATE_PARKED && st()->park_reason != N70ST_PARK_CORE_EXIT) {
        int lock = open("/tmp/n70autosave.lock", O_CREAT | O_RDWR, 0644);
        if (lock < 0 || flock(lock, LOCK_EX)) {
            perror("final save lock");
            if (lock >= 0)
                close(lock);
            return 1;
        }
        // The guest is parked and the autosaver has finished its final writes.
        if (nand_sync(NAND_FILE, 0) < 0)
            rc = 1;
        if (wallet_save() < 0)
            rc = 1;
        if (clock_save())
            rc = 1;
        close(lock);
    }
    return rc || card_error ? 1 : 0;
}

// ---- watch: the phone follows the MiSTer menu ----

static void watch_say(const char *msg)
{
    time_t t = time(0);
    char b[32];

    strftime(b, sizeof b, "%H:%M:%S", localtime(&t));
    printf("%s %s\n", b, msg);
}

// MiSTer_n70 shows each new /tmp/n70info for its own time only. While a step writes nothing (clearing RAM,
// starting the card service, handing over core 1), write the last message again so the bar stays up.
static void osd_keep(void)
{
    struct stat sb;
    struct timespec now;
    char buf[512];
    FILE *f;
    size_t n;

    if (stat("/tmp/n70info", &sb))
        return;
    clock_gettime(CLOCK_REALTIME, &now);
    if ((now.tv_sec - sb.st_mtim.tv_sec) * 1000 + (now.tv_nsec - sb.st_mtim.tv_nsec) / 1000000 < 1000)
        return;
    f = fopen("/tmp/n70info", "r");
    if (!f)
        return;
    n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = 0;
    char *text = strchr(buf, '\n');
    if (!text || strncmp(buf, "progress ", 9))
        return;
    *text++ = 0;
    osd_write(buf, text);
}

// run 'n70ctl <arg>' and wait for it; keep_osd: hold its bar up meanwhile
static int self_run_osd(const char *arg, int keep_osd)
{
    pid_t p = fork();
    int ws = 0;

    if (p == 0) {
        char *av[] = { (char *)"n70ctl", (char *)arg, NULL };
        execv("/proc/self/exe", av);
        _exit(127);
    }
    if (p < 0)
        return -1;
    for (;;) {
        pid_t r = waitpid(p, &ws, keep_osd ? WNOHANG : 0);
        if (r == p)
            break;
        if (r < 0 && errno != EINTR)
            return -1;
        if (r == 0) {
            osd_keep();
            usleep(200000);
        }
    }
    return WIFEXITED(ws) ? WEXITSTATUS(ws) : -1;
}

static int self_run(const char *arg) { return self_run_osd(arg, 0); }

// The firmware files boot loads are made once from the two RM-84 package files (bin/n70fw.py, about a
// minute on the MiSTer), with a bar in the OSD. Returns NULL when they are there, else the message to show.
static const char *firmware_ready(void)
{
    static const char *const need[] = { FW_DIR "/core.rom", FW_DIR "/ape.bin", FW_DIR "/n70patch.bin" };
    // n70fw.py's steps as it logs them, with where each starts on the bar and its usual length on the MiSTer
    // (37 s, 10 s and 14 s): the bar's share of each step follows its time
    static const struct { const char *mark; uint32_t from, to, seconds; } steps[] = {
        { "> fpsx.py", 0, 60, 37 }, { "> xzip.py", 60, 77, 10 }, { "> mkpatch.py", 77, 100, 14 },
    };
    const char *text = "Preparing firmware (~1 min)";
    uint32_t shown = 0;
    unsigned i, k = 0;
    int ws = 0;
    pid_t p;
    struct timespec t0, now;

    for (i = 0; i < sizeof need / sizeof need[0] && !access(need[i], R_OK); i++)
        ;
    if (i == sizeof need / sizeof need[0])
        return NULL;
    if (access(FW_DIR "/RM84_51003301.C0", R_OK) ||
        (access(FW_DIR "/RM84_51003301.V04", R_OK) && access(FW_DIR "/RM84_51003301.V05", R_OK)))
        return "Firmware files missing.\n\nPut RM84_51003301.C0 and\n.V05 (or .V04) into\ngames/N70/firmware, then\nreload the core.";
    watch_say("preparing the firmware files (bin/n70fw.py, log /tmp/n70fw.log)");
    unlink("/tmp/n70fw.log");     // the bar reads it at once: an earlier run's would show every step done
    p = fork();
    if (p == 0) {
        int fd = open("/tmp/n70fw.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd >= 0) {
            dup2(fd, 1);
            dup2(fd, 2);
        }
        execl("/usr/bin/python3", "python3", "-u", BIN_DIR "/n70fw.py", FW_DIR, (char *)NULL);
        _exit(127);
    }
    if (p < 0)
        return "Preparing the firmware\nfailed: no process.";
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (;;) {
        pid_t r = waitpid(p, &ws, WNOHANG);
        if (r == p || (r < 0 && errno != EINTR))
            break;
        // the step running is the last one named in the log; the bar moves through it by its usual length
        char log[4096];
        FILE *f = fopen("/tmp/n70fw.log", "r");
        size_t n = f ? fread(log, 1, sizeof log - 1, f) : 0;
        if (f)
            fclose(f);
        log[n] = 0;
        for (i = 0; i < sizeof steps / sizeof steps[0]; i++)
            if (i > k && strstr(log, steps[i].mark)) {
                k = i;
                clock_gettime(CLOCK_MONOTONIC, &t0);
            }
        clock_gettime(CLOCK_MONOTONIC, &now);
        uint64_t ms = (uint64_t)((int64_t)(now.tv_sec - t0.tv_sec) * 1000 + (now.tv_nsec - t0.tv_nsec) / 1000000);
        // 90% of the step's share by its usual length, then ever slower towards its end, so a slow step does
        // not stop the bar and a fast one only jumps a little; the bar never moves back
        uint64_t span = (steps[k].to - steps[k].from) * 1000u, len = steps[k].seconds * 1000u;
        uint64_t part = ms < len ? span * 9u * ms / (10u * len) : span - span * len / (10u * ms);
        uint32_t at = steps[k].from * 1000u + (uint32_t)part;
        if (at > shown)
            shown = at;
        osd_progress(shown, 100000u, 2000, text);
        usleep(200000);
    }
    if (!WIFEXITED(ws))
        return "Preparing the firmware\nfailed: see /tmp/n70fw.log";
    switch (WEXITSTATUS(ws)) {
    case 0:
        watch_say("firmware files ready");
        osd_progress(100u, 100u, 2000, text);   // full, long enough for Main to show it, before the boot bar
        usleep(600000);
        return NULL;
    case 3:
        return "The RM84_51003301 files\nare not V 5.1003.3.0.1.";
    default:
        return "Preparing the firmware\nfailed: see /tmp/n70fw.log";
    }
}

// Prepare the firmware files if needed, then boot. Returns NULL, or the message the OSD keeps showing.
static const char *watch_boot(struct timespec *started)
{
    const char *fault = firmware_ready();
    char b[64];
    int rc;

    if (fault) {
        watch_say("firmware files missing or not prepared: not booting");
        return fault;
    }
    watch_say("booting the phone");
    rc = self_run_osd("boot", 1);
    snprintf(b, sizeof b, "boot %s (%d)", rc ? "failed" : "done", rc);
    watch_say(b);
    clock_gettime(CLOCK_MONOTONIC, started);
    return rc ? "Starting the phone failed:\nsee /tmp/n70watch.log" : NULL;
}

// core 1 back to Linux without saving: another core owns the FPGA (and maybe the DDR) now
static void watch_release(void)
{
    char b[96];

    if (st()->state == N70ST_STATE_PARKED && st()->park_reason == N70ST_PARK_CORE_EXIT)
        watch_say("monitor parked on FPGA reset");
    int rc = n70_mon_live(&g_io) ? n70_mon_park(&g_io) : n70_cpu1_recover(&g_io);
    snprintf(b, sizeof b, "core 1 back to Linux: %s (%s)", n70_cpu1_state(&g_io), n70_strerror(rc));
    watch_say(b);
}

static int netdev_value(const char *name, const char *entry)
{
    char path[PATH_MAX];
    snprintf(path, sizeof path, "/sys/class/net/%s/%s", name, entry);
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    int number = -1;
    if (fscanf(f, "%d", &number) != 1)
        number = -1;
    fclose(f);
    return number;
}

static bool netdev_has_entry(DIR *ports, const char *name, const char *entry)
{
    char path[PATH_MAX];
    snprintf(path, sizeof path, "%s/%s", name, entry);
    return faccessat(dirfd(ports), path, F_OK, 0) == 0;
}

struct link_signal {
    int wifi_bars;
};

// The phone's bars show the MiSTer's link type, not its strength: Ethernet 7 bars, Wi-Fi 6, no link 0 (the
// carrier name stays). Wi-Fi drivers do not report a usable signal level.
static int host_signal(struct link_signal *link)
{
    int wifi = 0;
    DIR *ports = opendir("/sys/class/net");
    if (!ports)
        return 0;
    struct dirent *port;
    while ((port = readdir(ports))) {
        const char *name = port->d_name;
        if (name[0] == '.' || netdev_value(name, "carrier") != 1)
            continue;
        if (netdev_has_entry(ports, name, "phy80211") || netdev_has_entry(ports, name, "wireless")) {
            wifi = 1;
        } else if (netdev_has_entry(ports, name, "device") && netdev_value(name, "type") == 1) {
            closedir(ports);
            link->wifi_bars = -1;
            return (65 << 8) | 100;
        }
    }
    closedir(ports);
    link->wifi_bars = wifi ? 6 : -1;
    // a modem value that shows 6 bars: -58 dBm, 86%
    return wifi ? (58 << 8) | 86 : 0;
}

enum { BATTERY_DRAIN_SECONDS = 600, BATTERY_CHARGE_SECONDS = 30 };

struct battery_state {
    time_t sampled_at;
    unsigned mode, bars, elapsed;
};

static uint32_t battery_update(struct battery_state *battery, unsigned mode, time_t now)
{
    if (mode > N70BAT_CHARGING)
        mode = 0;
    bool charging = mode == N70BAT_CHARGING;
    if (battery->mode != mode) {
        battery->mode = mode;
        battery->elapsed = 0;
        if (mode == N70BAT_SIMULATE)
            battery->bars = 7u;
        else if (mode < N70BAT_SIMULATE)
            battery->bars = 7u - mode;
    } else if (mode >= N70BAT_SIMULATE && battery->sampled_at && now > battery->sampled_at) {
        unsigned interval = charging ? BATTERY_CHARGE_SECONDS : BATTERY_DRAIN_SECONDS;
        battery->elapsed += (unsigned)(now - battery->sampled_at);
        unsigned steps = battery->elapsed / interval;
        unsigned room = charging ? 7u - battery->bars : battery->bars;
        if (steps > room)
            steps = room;
        battery->bars = charging ? battery->bars + steps : battery->bars - steps;
        battery->elapsed %= interval;
    }
    battery->sampled_at = now;

    uint32_t charger = N70CHARGER_UNPLUGGED;
    if (charging)
        charger = battery->bars == 7u ? N70CHARGER_FULL : N70CHARGER_CHARGING;
    return (charger << 8) | battery->bars;
}

// Started by MiSTer_n70 when the N70 core loads (one watcher: the lock). A newly loaded N70 core boots the phone.
// The physical reset parks the old monitor even during an N70-to-N70 reload. A repeated CORENAME
// update from Main while the same monitor remains attached does not restart the phone.
// the core scans the last frame left in DDR until the phone draws: black instead
static void blank_frames(void)
{
    fill(PL_FB_BASE, PL_FB_SIZE, 0);
    fill(PL_PRESENT_BASE, PL_FB_SIZE, 0);
    fill(PL_PRESENT_BASE + PL_PRESENT_STRIDE, PL_FB_SIZE, 0);
}

static int cmd_watch(void)
{
    int lk = open("/tmp/n70watch.lock", O_CREAT | O_RDWR | O_CLOEXEC, 0644);
    char name[32], b[96];
    struct stat sb;
    struct timespec booted = {0, 0};  // CORENAME stamp for the last boot
    int first = 1;
    time_t next_signal = 0, next_battery = 0;
    struct battery_state battery = { .bars = 7 };
    struct link_signal link = { .wifi_bars = -1 };
    // the OSD: a startup or firmware problem is shown again every few seconds until the next boot; while the
    // phone starts, the boot bar moves on from where loading left it until the first frame
    const char *fault = NULL;
    time_t next_fault = 0;
    struct timespec started = {0, 0};

    setvbuf(stdout, NULL, _IOLBF, 0);
    if (lk < 0 || flock(lk, LOCK_EX | LOCK_NB)) {
        printf("watch already running\n");
        return 0;
    }
    watch_say("watching /tmp/CORENAME");
    for (;; usleep(300000)) {
        while (waitpid(-1, NULL, WNOHANG) > 0) { }
        // The monitor can park while Main still advertises N70. Return CPU1
        // as soon as it has acknowledged the physical core reset.
        if (booted.tv_sec && st()->state == N70ST_STATE_PARKED &&
            st()->park_reason == N70ST_PARK_CORE_EXIT && strcmp(n70_cpu1_state(&g_io), "linux")) {
            watch_release();
            booted = (struct timespec){0, 0};
        }
        if (stat("/tmp/CORENAME", &sb))
            continue;
        core_name(name, sizeof name);
        if (strcmp(name, "N70")) {
            // Return core 1 once, when the N70 phone loses its core. Whatever takes core 1
            // afterwards is left alone.
            if (booted.tv_sec && strcmp(n70_cpu1_state(&g_io), "linux")) {
                snprintf(b, sizeof b, "core now '%s'", name);
                watch_say(b);
                watch_release();
            }
            first = 0;
            booted = (struct timespec){0, 0};
            battery.sampled_at = 0;
            continue;
        }
        if (booted.tv_sec == sb.st_mtim.tv_sec && booted.tv_nsec == sb.st_mtim.tv_nsec) {
            uint32_t status = n70_sideband();
            struct timespec t;
            clock_gettime(CLOCK_MONOTONIC, &t);
            if ((status & PL_N70_GPI_BOOT_HOLD) && !fault && n70_core(0)) {
                if (st()->fatal) {
                    fault = "The phone could not start.\nReload the core to retry.";
                } else {
                    uint64_t ms = (uint64_t)((int64_t)(t.tv_sec - started.tv_sec) * 1000 +
                                  (t.tv_nsec - started.tv_nsec) / 1000000);
                    uint64_t part = ms * (100u - BOOT_LOADED) / BOOT_FRAME_MS;
                    osd_progress(BOOT_LOADED + (uint32_t)(part < 100u - BOOT_LOADED ? part : 99u - BOOT_LOADED),
                                 100u, 1000, BOOT_TEXT);
                }
            }
            if (fault && t.tv_sec >= next_fault) {
                osd_info(4000, fault);
                next_fault = t.tv_sec + 3;
            }
            // The core holds the menu request until we clear it. No AXI access
            // is needed to poll for it while stock Main changes bitstreams.
            int menu = (status & PL_N70_GPI_RESTART) != 0;
            // the phone's own shutdown, which the monitor flags: give its last writes a moment first
            int phone = !menu && st()->state == N70ST_STATE_RUN && st()->restart_req;
            if ((menu || phone) && n70_core(0)) {
                if (menu) {
                    mwr(PL_FPGA_REGS_PA + N70C_OPTS, N70C_OPT_RESTART);
                    watch_say("Restart phone chosen in the menu: restarting");
                } else {
                    watch_say("the phone shut down: restarting it");
                    sleep(2);
                    if (!n70_core(0))
                        continue;
                }
                if (strcmp(n70_cpu1_state(&g_io), "linux"))
                    self_run("stop");
                blank_frames();
                fault = watch_boot(&started);
                next_fault = 0;
                next_signal = 0;
                link.wifi_bars = -1;
                next_battery = battery.sampled_at = 0;
            } else if ((status & PL_N70_GPI_REINSERT) && n70_core(0)) {
                mwr(PL_FPGA_REGS_PA + N70C_OPTS, N70C_OPT_REINSERT);
                watch_say("Reinsert memory card chosen in the menu");
                // The worker can export a large file while the watcher continues monitoring core changes.
                pid_t p = fork();
                if (p == 0) {
                    int rc = cmd_card(N70CARD_REINSERT);
                    watch_say(rc ? "card reinsert failed; see /tmp/n70card.log" : "card reinserted");
                    _exit(rc);
                }
                if (p < 0)
                    perror("card reinsert");
            } else if (st()->state == N70ST_STATE_RUN && !st()->fatal) {
                struct timespec now;
                clock_gettime(CLOCK_MONOTONIC, &now);
                if ((st()->boot_opts & N70BOOT_BATTERY_MENU) && now.tv_sec >= next_battery) {
                    next_battery = now.tv_sec + 1;
                    int state = (int)battery_update(&battery, st()->battery_menu, now.tv_sec);
                    // Sent every time: the monitor ignores repeats, and a phone booted without this watcher
                    // (n70ctl stop/boot) starts from its own defaults.
                    mailbox_quiet(N70CMD_BATTERY, (uint32_t)state);
                }
                if (now.tv_sec >= next_signal &&
                    (st()->boot_opts & (N70BOOT_HOST_SIGNAL | N70BOOT_NO_SIM)) == N70BOOT_HOST_SIGNAL) {
                    next_signal = now.tv_sec + 4;
                    int signal = host_signal(&link);
                    mailbox_quiet(N70CMD_SIGNAL, (uint32_t)signal);
                }
            } else {
                battery.sampled_at = 0;
            }
            continue;
        }
        // Main can rewrite CORENAME at several points in a load. Wait for the
        // ready signal in the outer loop so an intervening switch is observed.
        if (!n70_core(0))
            continue;
        booted = sb.st_mtim;
        next_signal = 0;
        link.wifi_bars = -1;
        next_battery = battery.sampled_at = 0;
        if (st()->fpga && (st()->state == N70ST_STATE_RUN || st()->state == N70ST_STATE_BOOT) &&
            strcmp(n70_cpu1_state(&g_io), "linux")) {
            if (first)
                watch_say("N70 core with a running phone: kept");
            first = 0;
            continue;
        }
        first = 0;
        mwr(PL_FPGA_REGS_PA + N70C_OPTS, N70C_OPT_RESTART | N70C_OPT_REINSERT);
        blank_frames();
        if (strcmp(n70_cpu1_state(&g_io), "linux")) {
            watch_say("N70 core loaded again: stopping the running phone");
            self_run("stop");
        }
        watch_say("N70 core loaded");
        fault = watch_boot(&started);
        next_fault = 0;
    }
}

static int cmd_status(void)
{
    volatile struct n70st *s = st();
    volatile struct n70st_fatal *f = &s->fatal_rec;
    uint64_t gt = (uint64_t)s->gt_hi << 32 | s->gt_lo;
    int i;

    printf("cpu1      %s\n", n70_cpu1_state(&g_io));
    if (s->magic != N70ST_MAGIC) {
        printf("status    no monitor data (magic %08x)\n", s->magic);
        return 0;
    }
    printf("version   %.16s\n", (const char *)s->version);
    printf("state     %s%s (park reason %u)\n", state_name(s->state), n70_mon_live(&g_io) ? ", live" : "",
           s->park_reason);
    printf("heartbeat %u  gtime %llu (%.3f s)\n", s->heartbeat, (unsigned long long)gt, gt / 200e6);
    printf("guest     pc %08x cpsr %08x  ctrl %08x ttbr %08x dacr %08x  patches %u\n", s->guest_pc,
           s->guest_cpsr, s->g_ctrl, s->g_ttbr, s->g_dacr, s->patches);
    {
        static const char *const tn[N70T_N] = N70T_NAMES;
        printf("traps    ");
        for (i = 0; i < N70T_N; i++)
            printf(" %s %u", tn[i], s->traps[i]);
    }
    printf(" timer-wakes %u\nfatal     %u\n", s->timer_wakes, s->fatal);
    if (s->fatal) {
        printf("  kind %u pc %08x cpsr %08x spsr %08x lr %08x\n", f->kind, f->pc, f->cpsr, f->spsr, f->lr);
        printf("  dfsr %08x dfar %08x ifsr %08x ifar %08x\n", f->dfsr, f->dfar, f->ifsr, f->ifar);
        printf("  info %08x %08x %08x %08x\n", f->info[0], f->info[1], f->info[2], f->info[3]);
        for (i = 0; i < 13; i++)
            printf("  r%-2d %08x%s", i, f->r[i], i % 4 == 3 ? "\n" : "");
        printf("\n");
    }
    return 0;
}

static int cmd_log(int argc, char **argv)
{
    volatile struct n70log *l = (volatile struct n70log *)pa_ptr(PL_LOG_BASE);
    int follow = 0, i;
    uint32_t want = 0xFFFFFFFFu, cur, head, size;

    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-f"))
            follow = 1;
        else if (!strcmp(argv[i], "-n") && i + 1 < argc)
            want = num(argv[++i]);
    }
    if (l->magic != N70LOG_MAGIC) {
        printf("no log yet\n");
        return 0;
    }
    size = l->size;
    head = l->head;
    cur = head > size ? head - size : 0;
    if (head - cur > want)
        cur = head - want;
    for (;;) {
        head = l->head;
        if (head - cur > size) {
            printf("[log: %u bytes lost]\n", head - cur - size);
            cur = head - size;
        }
        for (; cur != head; cur++)
            putchar(*pa_ptr(PL_LOG_BASE + (uint32_t)sizeof(struct n70log) + cur % size));  // the ring is
                                                                                    // larger than one 1 MB map
        fflush(stdout);
        if (!follow)
            return 0;
        if (ferror(stdout))
            return 1;
        usleep(50000);
    }
}

static int cmd_mailbox4(uint32_t c, const uint32_t *a);

static int cmd_mailbox(uint32_t c, uint32_t a)
{
    uint32_t v[4] = { a, 0, 0, 0 };

    return cmd_mailbox4(c, v);
}

// UART1 input; \r and \n escapes, 12 bytes per mailbox round
static int cmd_uart(int argc, char **argv)
{
    char b[256];
    uint32_t n = 0, k, v[4];
    int i;
    const char *p;

    for (i = 1; i < argc; i++) {
        for (p = argv[i]; *p && n < sizeof b - 2; p++) {
            if (p[0] == '\\' && (p[1] == 'r' || p[1] == 'n')) {
                b[n++] = p[1] == 'r' ? '\r' : '\n';
                p++;
            } else {
                b[n++] = *p;
            }
        }
        if (i + 1 < argc && n < sizeof b - 1)
            b[n++] = ' ';
    }
    for (k = 0; k < n; k += 12) {
        uint32_t m = n - k < 12 ? n - k : 12, j;
        v[0] = m;
        v[1] = v[2] = v[3] = 0;
        for (j = 0; j < m; j++)
            v[1 + j / 4] |= (uint32_t)(uint8_t)b[k + j] << (8 * (j % 4));
        if (cmd_mailbox4(N70CMD_UART, v))
            return 1;
    }
    return 0;
}

static int mailbox_wait(volatile struct n70st *s, uint32_t ack)
{
    for (unsigned i = 0; i < 1000 && s->cmd_ack != ack; i++)
        usleep(1000);
    return s->cmd_ack == ack ? 0 : -1;
}

static int mailbox_exchange(uint32_t c, const uint32_t *a, uint32_t *result)
{
    volatile struct n70st *s = st();
    int rc = 1;
    int lock = open("/tmp/n70mailbox.lock", O_CREAT | O_RDWR, 0644);

    // Autosave, scripted input and interactive commands share one set of registers.
    if (lock < 0 || flock(lock, LOCK_EX)) {
        perror("monitor mailbox lock");
        if (lock >= 0)
            close(lock);
        return 1;
    }
    if (!n70_mon_live(&g_io)) {
        printf("monitor not running\n");
        goto done;
    }
    s->cmd = 0;
    if (mailbox_wait(s, 0)) {
        printf("monitor did not clear the previous command\n");
        goto done;
    }
    for (unsigned i = 0; i < 4; i++)
        s->arg[i] = a[i];
    __sync_synchronize();
    s->cmd = c;
    if (mailbox_wait(s, c)) {
        printf("no answer\n");
    } else {
        __sync_synchronize();
        if (result)
            *result = s->res[0];
        else
            printf("res %08x %08x %08x %08x\n", s->res[0], s->res[1], s->res[2], s->res[3]);
        rc = 0;
    }
    s->cmd = 0;
    if (mailbox_wait(s, 0))
        rc = 1;
done:
    close(lock);
    return rc;
}

static int cmd_mailbox4(uint32_t c, const uint32_t *a)
{
    return mailbox_exchange(c, a, NULL);
}

static int cmd_internet_setup(void)
{
    const uint32_t arg[4] = {0};
    uint32_t result = 0;

    if (mailbox_exchange(N70CMD_INTERNET_SETUP, arg, &result))
        return 1;
    switch (result) {
    case N70PROV_SENT:
        puts("MiSTer Internet settings sent. Open the configuration message and choose Options > Save.");
        return 0;
    case N70PROV_ALREADY_SENT:
        puts("MiSTer Internet settings already sent on this boot. Check Messaging > Inbox.");
        return 0;
    case N70PROV_WAIT:
        puts("Wait for the MiSTer carrier to appear on the phone, then try again.");
        break;
    case N70PROV_DISABLED:
        puts("Internet setup needs the n70net helper and an active virtual SIM on an Internet-enabled boot.");
        break;
    default:
        printf("Internet setup: unexpected answer %u\n", result);
        break;
    }
    return 1;
}

// ---- keypad ----

// the N70's key matrix (ekeyp's scan table): bit row * 4 + col
static const struct { const char *name; int row, col; } g_keyrc[] = {
    { "lsk", 0, 0 }, { "rsk", 0, 1 }, { "left", 0, 2 }, { "right", 0, 3 },
    { "ok", 1, 0 }, { "send", 1, 1 }, { "up", 1, 2 }, { "down", 1, 3 },
    { "7", 2, 0 }, { "2", 2, 1 }, { "3", 2, 2 }, { "8", 2, 3 },
    { "5", 3, 0 }, { "1", 3, 2 }, { "6", 3, 3 },
    { "9", 4, 0 }, { "*", 4, 1 }, { "#", 4, 3 },
    { "end", 5, 0 }, { "4", 5, 3 },
    { "0", 6, 0 }, { "edit", 6, 1 }, { "c", 6, 2 }, { "menu", 6, 3 },
};

static uint32_t key_bit(const char *name)
{
    size_t i;

    for (i = 0; i < sizeof g_keyrc / sizeof g_keyrc[0]; i++)
        if (!strcmp(g_keyrc[i].name, name))
            return 1u << (g_keyrc[i].row * 4 + g_keyrc[i].col);
    return 0;
}

static int send_keys(uint32_t down)
{
    return mailbox_quiet(N70CMD_KEYS, down);
}

static int cmd_press(int argc, char **argv)
{
    int i;

    for (i = 1; i < argc; i++) {
        uint32_t b = key_bit(argv[i]);
        if (!b) {
            printf("unknown key %s\n", argv[i]);
            return 1;
        }
        // ekeyp scans on a timer while a key is down: hold it long enough to be seen, then a gap
        if (send_keys(b))
            return 1;
        usleep(150000);
        if (send_keys(0))
            return 1;
        usleep(150000);
    }
    printf("pressed %d key%s\n", argc - 1, argc == 2 ? "" : "s");
    return 0;
}

// Key recording for repeatable test runs (N70 core): 'record FILE [SECONDS]' samples the keys the phone sees
// (N70C_KEYS: pads, keyboards and n70ctl together) every 5 ms and writes "ms mask" whenever they change, until
// SECONDS or Ctrl-C / kill. 'replay FILE' puts the same masks into N70C_KEYS_SW (ORed with the pads) at the same
// times from its start, then releases them. Timing is Linux's (~1 ms); the phone is not deterministic, so replay
// from the same screen with unhurried inputs.
static volatile sig_atomic_t g_rec_stop;
static void rec_stop(int sig) { (void)sig; g_rec_stop = 1; }

static uint64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u;
}

static int cmd_record(const char *file, int seconds)
{
    FILE *f;
    uint64_t t0, t;
    uint32_t last = 0xFFFFFFFFu, k, n = 0;

    if (mrd(PL_FPGA_REGS_PA) != N70C_MAGIC) {
        printf("record: needs the N70 core\n");
        return 1;
    }
    f = fopen(file, "w");
    if (!f) {
        printf("record: cannot write %s\n", file);
        return 1;
    }
    signal(SIGINT, rec_stop);
    signal(SIGTERM, rec_stop);
    t0 = now_ms();
    printf("recording keys to %s%s\n", file, seconds > 0 ? "" : " (Ctrl-C to stop)");
    fflush(stdout);
    for (t = t0; !g_rec_stop && (seconds <= 0 || t - t0 < (uint64_t)seconds * 1000u); t = now_ms()) {
        k = mrd(PL_FPGA_REGS_PA + N70C_KEYS) & 0x0FFFFFFFu;
        if (k != last) {
            fprintf(f, "%llu %07x\n", (unsigned long long)(t - t0), k);
            fflush(f);
            last = k;
            n++;
        }
        usleep(5000);
    }
    fprintf(f, "%llu end\n", (unsigned long long)(now_ms() - t0));
    fclose(f);
    printf("recorded %u changes in %.1f s\n", n, (double)(now_ms() - t0) / 1000.0);
    return 0;
}

static int cmd_replay(const char *file)
{
    FILE *f;
    char line[64], word[16];
    unsigned long long at;
    uint64_t t0;
    uint32_t n = 0;

    if (mrd(PL_FPGA_REGS_PA) != N70C_MAGIC) {
        printf("replay: needs the N70 core\n");
        return 1;
    }
    f = fopen(file, "r");
    if (!f) {
        printf("replay: cannot read %s\n", file);
        return 1;
    }
    signal(SIGINT, rec_stop);
    signal(SIGTERM, rec_stop);
    t0 = now_ms();
    while (!g_rec_stop && fgets(line, sizeof line, f)) {
        if (sscanf(line, "%llu %15s", &at, word) != 2)
            continue;
        while (!g_rec_stop && now_ms() - t0 < at) {
            uint64_t left = at - (now_ms() - t0);
            usleep(left > 20u ? 10000u : 500u);
        }
        if (!strcmp(word, "end"))
            break;
        mwr(PL_FPGA_REGS_PA + N70C_KEYS_SW, (uint32_t)strtoul(word, 0, 16));
        n++;
    }
    mwr(PL_FPGA_REGS_PA + N70C_KEYS_SW, 0);
    fclose(f);
    printf("replayed %u changes in %.1f s%s\n", n, (double)(now_ms() - t0) / 1000.0, g_rec_stop ? " (stopped)" : "");
    return 0;
}

// Linux keys -> N70 keys. Keyboard (F1/F2 soft keys, F3 menu, F4 edit, F5 send,
// Esc end, Backspace c), keypad * and / for * and #; gamepads: d-pad or stick, A ok, B rsk, X lsk, Y c,
// Start menu, Select end, L send, R edit
static const struct { int code; const char *name; } g_lkeys[] = {
    { KEY_UP, "up" }, { KEY_DOWN, "down" }, { KEY_LEFT, "left" }, { KEY_RIGHT, "right" },
    { KEY_ENTER, "ok" }, { KEY_KPENTER, "ok" }, { KEY_F1, "lsk" }, { KEY_F2, "rsk" }, { KEY_F3, "menu" },
    { KEY_F4, "edit" }, { KEY_F5, "send" }, { KEY_ESC, "end" }, { KEY_BACKSPACE, "c" },
    { KEY_KPASTERISK, "*" }, { KEY_KPSLASH, "#" }, { KEY_MINUS, "*" }, { KEY_EQUAL, "#" },
    { KEY_1, "1" }, { KEY_2, "2" }, { KEY_3, "3" }, { KEY_4, "4" }, { KEY_5, "5" },
    { KEY_6, "6" }, { KEY_7, "7" }, { KEY_8, "8" }, { KEY_9, "9" }, { KEY_0, "0" },
    { KEY_KP1, "1" }, { KEY_KP2, "2" }, { KEY_KP3, "3" }, { KEY_KP4, "4" }, { KEY_KP5, "5" },
    { KEY_KP6, "6" }, { KEY_KP7, "7" }, { KEY_KP8, "8" }, { KEY_KP9, "9" }, { KEY_KP0, "0" },
    { BTN_DPAD_UP, "up" }, { BTN_DPAD_DOWN, "down" }, { BTN_DPAD_LEFT, "left" }, { BTN_DPAD_RIGHT, "right" },
    { BTN_SOUTH, "ok" }, { BTN_EAST, "rsk" }, { BTN_WEST, "lsk" }, { BTN_NORTH, "c" },
    { BTN_START, "menu" }, { BTN_SELECT, "end" }, { BTN_TL, "send" }, { BTN_TR, "edit" },
    // generic USB pads report BTN_TRIGGER.. (JOYSTICK range): 1 2 3 4 as A B X Y on most
    { BTN_TRIGGER, "ok" }, { BTN_THUMB, "rsk" }, { BTN_THUMB2, "lsk" }, { BTN_TOP, "c" },
    { BTN_BASE3, "end" }, { BTN_BASE4, "menu" },
};

#define MAX_IN 32
struct indev {
    int fd;
    uint32_t keys;          // from key events
    uint32_t axes;          // from hat / stick
    int lo[2], hi[2];       // stick thresholds for ABS_X / ABS_Y
};

static void in_scan(struct indev *d, int *n)
{
    char path[64];
    int k, i, fd;

    for (k = 0; k < 64 && *n < MAX_IN; k++) {
        snprintf(path, sizeof path, "/dev/input/event%d", k);
        if (access(path, R_OK))
            continue;
        fd = open(path, O_RDONLY | O_NONBLOCK);
        if (fd < 0)
            continue;
        struct stat st, s2;
        int dup_dev = 0;
        fstat(fd, &st);
        for (i = 0; i < *n; i++)
            if (!fstat(d[i].fd, &s2) && s2.st_rdev == st.st_rdev)
                dup_dev = 1;
        if (dup_dev) {
            close(fd);
            continue;
        }
        memset(&d[*n], 0, sizeof d[*n]);
        d[*n].fd = fd;
        for (i = 0; i < 2; i++) {
            struct input_absinfo ai;
            d[*n].lo[i] = -1;
            d[*n].hi[i] = -1;
            if (!ioctl(fd, EVIOCGABS(i ? ABS_Y : ABS_X), &ai) && ai.maximum > ai.minimum) {
                int r = ai.maximum - ai.minimum;
                d[*n].lo[i] = ai.minimum + r / 4;
                d[*n].hi[i] = ai.maximum - r / 4;
            }
        }
        char name[80] = "?";
        ioctl(fd, EVIOCGNAME(sizeof name), name);
        printf("input: %s (%s)\n", path, name);
        (*n)++;
    }
    fflush(stdout);
}

static uint32_t axis_bits(int neg, int pos, const char *nname, const char *pname)
{
    return (neg ? key_bit(nname) : 0) | (pos ? key_bit(pname) : 0);
}

static int cmd_keys(void)
{
    struct indev d[MAX_IN];
    struct pollfd p[MAX_IN];
    struct input_event ev[32];
    int n = 0, i, j, r;
    uint32_t sent = 0xFFFFFFFFu, now;
    time_t last_scan = 0;

    signal(SIGPIPE, SIG_IGN);
    for (;;) {
        if (time(0) - last_scan >= 2) {
            in_scan(d, &n);
            last_scan = time(0);
        }
        for (i = 0; i < n; i++) {
            p[i].fd = d[i].fd;
            p[i].events = POLLIN;
            p[i].revents = 0;
        }
        r = poll(p, (nfds_t)n, 500);
        if (r < 0 && errno != EINTR)
            return 1;
        for (i = 0; i < n; i++) {
            if (p[i].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                close(d[i].fd);
                d[i] = d[n - 1];
                n--;
                i--;
                continue;
            }
            if (!(p[i].revents & POLLIN))
                continue;
            ssize_t got = read(d[i].fd, ev, sizeof ev);
            for (j = 0; got > 0 && j < (int)(got / (ssize_t)sizeof ev[0]); j++) {
                struct input_event *e = &ev[j];
                if (e->type == EV_KEY && e->value != 2) {
                    size_t k;
                    for (k = 0; k < sizeof g_lkeys / sizeof g_lkeys[0]; k++)
                        if (g_lkeys[k].code == e->code) {
                            uint32_t b = key_bit(g_lkeys[k].name);
                            d[i].keys = e->value ? d[i].keys | b : d[i].keys & ~b;
                        }
                } else if (e->type == EV_ABS) {
                    uint32_t hb = key_bit("up") | key_bit("down"), vb = key_bit("left") | key_bit("right");
                    if (e->code == ABS_HAT0X)
                        d[i].axes = (d[i].axes & ~vb) | axis_bits(e->value < 0, e->value > 0, "left", "right");
                    else if (e->code == ABS_HAT0Y)
                        d[i].axes = (d[i].axes & ~hb) | axis_bits(e->value < 0, e->value > 0, "up", "down");
                    else if (e->code == ABS_X && d[i].lo[0] >= 0)
                        d[i].axes = (d[i].axes & ~vb) |
                                    axis_bits(e->value < d[i].lo[0], e->value > d[i].hi[0], "left", "right");
                    else if (e->code == ABS_Y && d[i].lo[1] >= 0)
                        d[i].axes = (d[i].axes & ~hb) |
                                    axis_bits(e->value < d[i].lo[1], e->value > d[i].hi[1], "up", "down");
                }
            }
        }
        for (now = 0, i = 0; i < n; i++)
            now |= d[i].keys | d[i].axes;
        if (now != sent) {
            if (send_keys(now))
                sleep(1);       // monitor not running: retry
            else
                sent = now;
        }
    }
}

static int cmd_peek(uint32_t pa, uint32_t n)
{
    uint32_t i;
    pa &= ~3u;
    for (i = 0; i < n; i++) {
        if (i % 4 == 0)
            printf("%s%08x:", i ? "\n" : "", pa + i * 4);
        printf(" %08x", mrd(pa + i * 4));
    }
    printf("\n");
    return 0;
}

static int cmd_dump(uint32_t pa, uint32_t len, const char *path)
{
    FILE *f = fopen(path, "wb");
    static uint8_t buf[1 << 16];
    uint32_t off, n;

    if (!f) {
        printf("%s: %s\n", path, strerror(errno));
        return 1;
    }
    for (off = 0; off < len; off += n) {
        n = len - off < sizeof buf ? len - off : sizeof buf;
        io_mem_read(NULL, pa + off, buf, (n + 3u) & ~3u);
        if (fwrite(buf, 1, n, f) != n) {
            perror(path);
            fclose(f);
            return 1;
        }
    }
    int failed = fflush(f);
    if (!failed)
        failed = fsync(fileno(f));
    if (fclose(f))
        failed = -1;
    if (failed) {
        perror(path);
        return 1;
    }
    printf("wrote %u bytes to %s\n", len, path);
    return 0;
}

static uint32_t crc32b(uint32_t c, const uint8_t *p, uint32_t n)
{
    uint32_t k;

    c = ~c;
    while (n--) {
        c ^= *p++;
        for (k = 0; k < 8; k++)
            c = c >> 1 ^ (0xEDB88320u & -(c & 1u));
    }
    return ~c;
}

static void png_chunk(FILE *f, const char *type, const uint8_t *d, uint32_t n)
{
    uint8_t h[8] = { (uint8_t)(n >> 24), (uint8_t)(n >> 16), (uint8_t)(n >> 8), (uint8_t)n };
    uint32_t c;

    memcpy(h + 4, type, 4);
    c = crc32b(crc32b(0, h + 4, 4), d, n);
    fwrite(h, 1, 8, f);
    if (n)
        fwrite(d, 1, n, f);
    h[0] = (uint8_t)(c >> 24);
    h[1] = (uint8_t)(c >> 16);
    h[2] = (uint8_t)(c >> 8);
    h[3] = (uint8_t)c;
    fwrite(h, 1, 4, f);
}

// The phone screen as an RGB PNG (stored deflate blocks), scaled by 1..4: the frame the core shows, a copy of
// the LCD panel's memory (0x00RRGGBB).
static int cmd_shot(const char *path, int scale)
{
    static uint32_t px[PL_FB_W * PL_FB_H];
    static uint8_t raw[(1 + PL_FB_W * 3 * 4) * PL_FB_H * 4];
    static uint8_t z[sizeof raw + (sizeof raw / 65535 + 1) * 5 + 16];
    uint32_t w = PL_FB_W * (uint32_t)scale, h = PL_FB_H * (uint32_t)scale, x, y, i, n = 0, zn = 0;
    uint32_t a = 1, b = 0;
    uint8_t ihdr[13] = { 0, 0, (uint8_t)(w >> 8), (uint8_t)w, 0, 0, (uint8_t)(h >> 8), (uint8_t)h, 8, 2, 0, 0, 0 };
    int shown = 0;
    FILE *f;

    if (scale < 1 || scale > 4) {
        printf("scale 1..4\n");
        return 1;
    }
    if (n70_core(0)) {
        // the frame the core shows: a published slot is complete and always 0x00RRGGBB
        for (unsigned attempt = 0; attempt < 3; attempt++) {
            uint32_t published = mrd(PL_FPGA_REGS_PA + N70C_FB_BASE);
            uint32_t addr = published & ~7u;
            uint32_t offset = addr - (PL_PRESENT_BASE + 0x20u);
            if (offset >= PL_PRESENT_SLOTS * PL_PRESENT_STRIDE || offset % PL_PRESENT_STRIDE)
                break;
            io_mem_read(NULL, addr, px, sizeof px);
            if (published == mrd(PL_FPGA_REGS_PA + N70C_FB_BASE)) {
                shown = 1;
                break;
            }
        }
    }
    if (!shown) {
        printf("no frame shown yet\n");
        return 1;
    }
    for (y = 0; y < h; y++) {
        raw[n++] = 0;
        for (x = 0; x < w; x++) {
            uint32_t v = px[y / (uint32_t)scale * PL_FB_W + x / (uint32_t)scale];
            raw[n++] = (uint8_t)(v >> 16);
            raw[n++] = (uint8_t)(v >> 8);
            raw[n++] = (uint8_t)v;
        }
    }
    z[zn++] = 0x78;
    z[zn++] = 0x01;
    for (i = 0; i < n; i += 65535) {
        uint32_t m = n - i < 65535 ? n - i : 65535;
        z[zn++] = i + m >= n;
        z[zn++] = (uint8_t)m;
        z[zn++] = (uint8_t)(m >> 8);
        z[zn++] = (uint8_t)~m;
        z[zn++] = (uint8_t)(~m >> 8);
        memcpy(z + zn, raw + i, m);
        zn += m;
    }
    for (i = 0; i < n; i++) {
        a = (a + raw[i]) % 65521u;
        b = (b + a) % 65521u;
    }
    z[zn++] = (uint8_t)(b >> 8);
    z[zn++] = (uint8_t)b;
    z[zn++] = (uint8_t)(a >> 8);
    z[zn++] = (uint8_t)a;
    f = fopen(path, "wb");
    if (!f) {
        printf("%s: %s\n", path, strerror(errno));
        return 1;
    }
    fwrite("\x89PNG\r\n\x1a\n", 1, 8, f);
    png_chunk(f, "IHDR", ihdr, 13);
    png_chunk(f, "IDAT", z, zn);
    png_chunk(f, "IEND", NULL, 0);
    if (ferror(f) | (fclose(f) != 0)) {
        printf("%s: write failed\n", path);
        return 1;
    }
    printf("wrote %s (%ux%u)\n", path, w, h);
    return 0;
}

static int run(int argc, char **argv);

static int cmd_serve(int port, int lan)
{
    int s = socket(AF_INET, SOCK_STREAM, 0), one = 1, c;
    struct sockaddr_in a = { 0 };

    if (s < 0) {
        perror("serve");
        return 1;
    }
    signal(SIGCHLD, SIG_IGN);
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(lan ? INADDR_ANY : INADDR_LOOPBACK);
    if (bind(s, (struct sockaddr *)&a, sizeof a) || listen(s, 4)) {
        perror("serve");
        return 1;
    }
    printf("n70ctl serving on %s port %d\n", lan ? "all interfaces" : "127.0.0.1", port);
    fflush(stdout);
    for (;;) {
        c = accept(s, NULL, NULL);
        if (c < 0) {
            usleep(100000);         // out of descriptors or a dying connection: do not spin
            continue;
        }
        if (fork() == 0) {
            char line[512], *av[16];
            int ac;

            close(s);
            dup2(c, 0);
            dup2(c, 1);
            dup2(c, 2);
            close(c);
            setvbuf(stdout, NULL, _IOLBF, 0);
            signal(SIGPIPE, SIG_DFL);
            printf("n70ctl ready\n");
            while (fgets(line, sizeof line, stdin)) {
                ac = 0;
                for (char *t = strtok(line, " \t\r\n"); t && ac < 15; t = strtok(NULL, " \t\r\n"))
                    av[ac++] = t;
                av[ac] = NULL;
                if (!ac)
                    continue;
                if (!strcmp(av[0], "quit"))
                    break;
                int rc = run(ac, av);
                printf(rc ? "err %d\n" : "ok\n", rc);
                fflush(stdout);
            }
            _exit(0);
        }
        close(c);
    }
}

static int run(int argc, char **argv)
{
    const char *c = argv[0];

    if (!strcmp(c, "start") || !strcmp(c, "boot"))
        return cmd_start(argc, argv);
    if (!strcmp(c, "internet-setup"))
        return cmd_internet_setup();
    if (!strcmp(c, "stop"))
        return cmd_stop();
    if (!strcmp(c, "status"))
        return cmd_status();
    if (!strcmp(c, "log"))
        return cmd_log(argc, argv);
    if (!strcmp(c, "cpu1")) {
        printf("%s\n", n70_cpu1_state(&g_io));
        return 0;
    }
    if (!strcmp(c, "ping"))
        return cmd_mailbox(N70CMD_PING, argc > 1 ? num(argv[1]) : 0x1234);
    if (!strcmp(c, "shot"))
        return cmd_shot(argc > 1 ? argv[1] : "/tmp/n70.png", argc > 2 ? (int)num(argv[2]) : 2);
    if (!strcmp(c, "uart") && argc > 1)
        return cmd_uart(argc, argv);
    if (!strcmp(c, "press") && argc > 1)
        return cmd_press(argc, argv);
    if (!strcmp(c, "keys"))
        return cmd_keys();
    if (!strcmp(c, "record") && argc > 1)
        return cmd_record(argv[1], argc > 2 ? (int)num(argv[2]) : 0);
    if (!strcmp(c, "replay") && argc > 1)
        return cmd_replay(argv[1]);
    if (!strcmp(c, "fpga"))
        return cmd_fpga();
    if (!strcmp(c, "cardsync"))
        return cmd_card(N70CARD_SYNC);
    if (!strcmp(c, "card")) {
        if (argc == 2 && !strcmp(argv[1], "eject"))
            return cmd_card(N70CARD_EJECT);
        if (argc == 2 && !strcmp(argv[1], "insert"))
            return cmd_card(N70CARD_INSERT);
        if (argc == 2 && !strcmp(argv[1], "reinsert"))
            return cmd_card(N70CARD_REINSERT);
        puts("usage: n70ctl card eject|insert|reinsert");
        return 1;
    }
    if (!strcmp(c, "autosave"))
        return cmd_autosave(argc > 1 ? argv[1] : NAND_FILE);
    if (!strcmp(c, "watch"))
        return cmd_watch();
    if (!strcmp(c, "nandsave")) {
        const char *f = argc > 1 ? argv[1] : NAND_FILE;
        char tmp[300];
        snprintf(tmp, sizeof tmp, "%s.tmp", f);
        // the chip lives in core 1's write-back cache: have the monitor clean it first
        if (cmd_mailbox(N70CMD_CLEAN, 0) || cmd_dump(PL_NAND_BASE, PL_NAND_SIZE, tmp))
            return 1;
        if (rename(tmp, f)) {
            perror(f);
            return 1;
        }
        printf("saved %s\n", f);
        return 0;
    }
    if (!strcmp(c, "cmd") && argc == 1)
        return cmd_list();
    if (!strcmp(c, "cmd")) {
        uint32_t v[4] = { 0, 0, 0, 0 }, id = cmd_id(argv[1]);
        int k;

        if (id == 0xFFFFFFFFu) {
            printf("unknown command '%s'; n70ctl cmd lists them\n", argv[1]);
            return 1;
        }
        for (k = 0; k < 4 && k + 2 < argc; k++)
            v[k] = num(argv[k + 2]);
        return cmd_mailbox4(id, v);
    }
    if (!strcmp(c, "peek") && argc > 1)
        return cmd_peek(num(argv[1]), argc > 2 ? num(argv[2]) : 1);
    if (!strcmp(c, "fill") && argc > 3) {
        fill(num(argv[1]) & ~3u, num(argv[2]), num(argv[3]));
        return 0;
    }
    if (!strcmp(c, "poke") && argc > 2) {
        mwr(num(argv[1]) & ~3u, num(argv[2]));
        return 0;
    }
    if (!strcmp(c, "dump") && argc > 3)
        return cmd_dump(num(argv[1]) & ~3u, num(argv[2]), argv[3]);
    if (!strcmp(c, "serve")) {
        int port = DEFAULT_PORT, lan = 0, i;
        for (i = 1; i < argc; i++)
            if (!strcmp(argv[i], "--lan"))
                lan = 1;
            else
                port = (int)num(argv[i]);
        return cmd_serve(port, lan);
    }
    printf("commands: boot [MON] (= start with " FW_DIR "/core.rom, ape.bin, n70patch.bin) |\n"
           "          start [MON] [--rom F] [--ape F] [--patch F] [--nand RAW] [--no-ape] [--no-fpga] [--no-save] [--card|--no-card] [--card-dir DIR] [--io-log N] [--no-sim] [--internet|--no-internet] | internet-setup | stop | status | log [-f] [-n N] | cpu1 | ping [V] |\n"
           "          card eject|insert|reinsert | cardsync |\n"
           "          cmd [NAME [ARG...]] | shot [FILE.png] [SCALE] | keys | press KEY... | fpga | watch | nandsave [F] | autosave [F] | uart TEXT (\\r \\n) | record FILE [S] | replay FILE | peek PA [N] | poke PA V | fill PA LEN V | dump PA LEN FILE | serve [PORT] [--lan]\n");
    return 1;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (argc < 2) {
        char *h[] = { "help", NULL };
        return run(1, h);
    }
    return run(argc - 1, argv + 1);
}
