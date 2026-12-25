// SPDX-License-Identifier: GPL-3.0-or-later
// Talks to the running monitor: mailbox commands, status and log.
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>
#include "ctl.h"

#define F_MAILBOX_LOCK  "/tmp/n70mailbox.lock"

static int wait_ack(uint32_t ack)               // 0: the monitor shows it
{
    for (unsigned i = 0; i < 1000 && mrd(ST(cmd_ack)) != ack; i++)
        usleep(1000);
    return mrd(ST(cmd_ack)) == ack ? 0 : -1;
}

// One command under the lock. NULL: done, else why not
static const char *exchange(uint32_t cmd, const uint32_t arg[4], uint32_t res[4])
{
    const char *why = NULL;

    if (!mon_live())
        return "monitor not running";
    mwr(ST(cmd), 0);
    if (wait_ack(0))
        return "monitor did not clear the previous command";
    for (unsigned i = 0; i < 4; i++)
        mwr(ST(arg) + i * 4u, arg[i]);
    __sync_synchronize();
    mwr(ST(cmd), cmd);
    if (wait_ack(cmd)) {
        why = "no answer";
    } else {
        __sync_synchronize();
        for (unsigned i = 0; i < 4; i++)
            res[i] = mrd(ST(res) + i * 4u);
    }
    mwr(ST(cmd), 0);
    if (wait_ack(0) && !why)
        why = "monitor did not clear the command";
    return why;
}

// The autosaver, the watcher and commands typed by hand share one set of registers
static const char *send_locked(uint32_t cmd, const uint32_t arg[4], uint32_t res[4])
{
    int lock = open(F_MAILBOX_LOCK, O_CREAT | O_RDWR, 0644);
    const char *why = "no lock on " F_MAILBOX_LOCK;

    if (lock >= 0 && !flock(lock, LOCK_EX))
        why = exchange(cmd, arg, res);
    if (lock >= 0)
        close(lock);
    return why;
}

int mon_send(uint32_t cmd, const uint32_t arg[4], uint32_t res[4])     // 0: done
{
    const char *why = send_locked(cmd, arg, res);

    if (why)
        puts(why);
    return why != NULL;
}

int mon_cmd(uint32_t cmd, uint32_t arg)
{
    const uint32_t v[4] = { arg };
    uint32_t res[4];

    return send_locked(cmd, v, res) != NULL;
}

int mon_ask(uint32_t cmd, const uint32_t arg[4])
{
    uint32_t res[4];

    if (mon_send(cmd, arg, res))
        return 1;
    printf("res %08x %08x %08x %08x\n", res[0], res[1], res[2], res[3]);
    return 0;
}

void mon_version(char v[17])
{
    v[16] = 0;
    if (ddr_read(ST(version), v, 16))
        v[0] = 0;
}

static void print_fatal(const struct n70st_fatal *f)
{
    printf("  kind %u pc %08x cpsr %08x spsr %08x lr %08x\n", f->kind, f->pc, f->cpsr, f->spsr, f->lr);
    printf("  dfsr %08x dfar %08x ifsr %08x ifar %08x\n", f->dfsr, f->dfar, f->ifsr, f->ifar);
    printf("  info %08x %08x %08x %08x\n", f->info[0], f->info[1], f->info[2], f->info[3]);
    for (int i = 0; i < 13; i++)
        printf("  r%-2d %08x%s", i, f->r[i], i % 4 == 3 ? "\n" : "");
    printf("\n");
}

int cmd_status(void)
{
    static const char *const traps[N70T_N] = N70T_NAMES;
    static const char *const states[] = { "boot", "run", "parked" };
    struct n70st s;

    printf("cpu1      %s\n", cpu1_state());
    if (ddr_read(PL_STATUS_BASE, &s, sizeof s) || s.magic != N70ST_MAGIC) {
        printf("status    no monitor data (magic %08x)\n", mrd(ST(magic)));
        return 0;
    }
    uint64_t gt = (uint64_t)s.gt_hi << 32 | s.gt_lo;
    printf("version   %.16s\n", s.version);
    printf("state     %s%s (park reason %u)\n", s.state <= N70ST_STATE_PARKED ? states[s.state] : "?",
           mon_live() ? ", live" : "", s.park_reason);
    printf("heartbeat %u  gtime %llu (%.3f s)\n", s.heartbeat, (unsigned long long)gt, (double)gt / 200e6);
    printf("guest     pc %08x cpsr %08x  ctrl %08x ttbr %08x dacr %08x  patches %u\n", s.guest_pc, s.guest_cpsr,
           s.g_ctrl, s.g_ttbr, s.g_dacr, s.patches);
    printf("traps    ");
    for (int i = 0; i < N70T_N; i++)
        printf(" %s %u", traps[i], s.traps[i]);
    printf(" timer-wakes %u\nfatal     %u\n", s.timer_wakes, s.fatal);
    if (s.fatal)
        print_fatal(&s.fatal_rec);
    return 0;
}

// log [-f] [-n BYTES]
int cmd_log(int argc, char **argv)
{
    int follow = 0;
    uint32_t want = 0xFFFFFFFFu;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-f"))
            follow = 1;
        else if (!strcmp(argv[i], "-n") && i + 1 < argc)
            want = (uint32_t)strtoul(argv[++i], NULL, 0);
    }
    volatile struct n70log *l = pa_ptr(PL_LOG_BASE);
    if (l->magic != N70LOG_MAGIC) {
        puts("no log yet");
        return 0;
    }
    uint32_t size = l->size, head = l->head, cur = head > size ? head - size : 0;
    if (head - cur > want)
        cur = head - want;
    for (;;) {
        head = l->head;
        if (head - cur > size) {
            printf("[log: %u bytes lost]\n", head - cur - size);
            cur = head - size;
        }
        for (; cur != head; cur++)      // a byte at a time: the ring is larger than one map
            putchar(*(volatile uint8_t *)pa_ptr(PL_LOG_BASE + (uint32_t)sizeof *l + cur % size));
        fflush(stdout);
        if (!follow)
            return 0;
        if (ferror(stdout))
            return 1;
        usleep(50000);
    }
}

// uart TEXT...: to the phone's UART1, with \r and \n written out; 12 bytes a command
int cmd_uart(int argc, char **argv)
{
    char b[256];
    uint32_t n = 0;

    for (int i = 1; i < argc; i++) {
        for (const char *p = argv[i]; *p && n < sizeof b - 2; p++) {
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
    for (uint32_t k = 0; k < n; k += 12) {
        uint32_t v[4] = { n - k < 12 ? n - k : 12 };
        memcpy(&v[1], b + k, v[0]);
        if (mon_ask(N70CMD_UART, v))
            return 1;
    }
    return 0;
}

int cmd_internet_setup(void)
{
    const uint32_t arg[4] = {0};
    uint32_t res[4];

    if (mon_send(N70CMD_INTERNET_SETUP, arg, res))
        return 1;
    switch (res[0]) {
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
        printf("Internet setup: unexpected answer %u\n", res[0]);
        break;
    }
    return 1;
}
