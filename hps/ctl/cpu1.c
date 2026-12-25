// SPDX-License-Identifier: GPL-3.0-or-later
// Hands core 1 between Linux and the monitor: take it, park it, give it back.
//
// Only a parked core (idle in WFE) goes back to Linux. Resetting one that is still running and bringing it online can
// hang Linux in bringup_cpu, and with it the MiSTer: such a core stays in reset, and the next start takes it from
// there.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <string.h>
#include <unistd.h>
#include "ctl.h"

#define ONLINE      "/sys/devices/system/cpu/cpu1/online"

enum {
    LIVE_MS = 100,
    ONLINE_MS = 2000,
    ONLINE_POLL_MS = 10,
    RETRY_MS = 100,
    SETTLE_MS = 50,
    PARK_TRIES = 5000               // ms: the monitor writes its caches out before it acks
};

// Linux RAM ends below the U-Boot env (mem=511M)
#define LINUX_RAM_END 0x1FF00000u

static const char *const ERRORS[] = {
    "ok",
    "session live",
    "cannot set cpu affinity",
    "cpu1 hotplug access failed",
    "register write failed",
    "cpu1 entry readback mismatch; cpu1 left in reset",
    "cpu1 did not come back online",
    "no park ack",
};

const char *cpu1_error(int e)
{
    if (e > 0 || -e >= (int)(sizeof ERRORS / sizeof ERRORS[0]))
        return "unknown error";
    return ERRORS[-e];
}

static void sleep_ms(uint32_t ms) { usleep(ms * 1000u); }

static int online(void)                 // Linux's word on core 1: '0' or '1'; -1 if it cannot be read
{
    char c;
    int fd = open(ONLINE, O_RDONLY), n;

    if (fd < 0)
        return -1;
    n = (int)read(fd, &c, 1);
    close(fd);
    return n < 1 ? -1 : (unsigned char)c;
}

static int online_set(char to)          // 0: done
{
    int fd = open(ONLINE, O_WRONLY), n;

    if (fd < 0)
        return -1;
    n = (int)write(fd, &to, 1);
    close(fd);
    return n < 0;
}

static int affinity(int with_cpu1)      // this process; Linux moves the others off the core itself
{
    cpu_set_t set;

    CPU_ZERO(&set);
    CPU_SET(0, &set);
    if (with_cpu1)
        CPU_SET(1, &set);
    return sched_setaffinity(0, sizeof set, &set);
}

int mon_live(void)
{
    uint32_t st = mrd(ST(state)), hb;

    // only a status page with the N70 magic is this monitor's
    if (mrd(ST(magic)) != N70ST_MAGIC || (st != N70ST_STATE_BOOT && st != N70ST_STATE_RUN))
        return 0;
    hb = mrd(ST(heartbeat));
    sleep_ms(LIVE_MS);
    return mrd(ST(heartbeat)) != hb;
}

static int online_is(char want)
{
    int c = online();

    return c < 0 ? -1 : c == want;
}

static int hold(void)
{
    uint32_t v = mrd(PL_RSTMGR_MPUMODRST);

    return mwr(PL_RSTMGR_MPUMODRST, v | PL_MPUMODRST_CPU1) ? CPU1_E_REG : CPU1_OK;
}

static int held_in_reset(void)
{
    return (mrd(PL_RSTMGR_MPUMODRST) & PL_MPUMODRST_CPU1) != 0;
}

// a failed /dev/mem map reads all ones: the field is unknown then, never taken as 00
static int scu_clear(void)
{
    uint32_t v = mrd(PL_SCU_PWRST);

    if (v == 0xFFFFFFFFu) {
        say("cpu1: scu field unknown");
        return CPU1_E_REG;
    }
    if (!(v & PL_SCU_PWRST_CPU1))
        return CPU1_OK;
    if (mwr(PL_SCU_PWRST, v & ~PL_SCU_PWRST_CPU1) || (mrd(PL_SCU_PWRST) & PL_SCU_PWRST_CPU1)) {
        say("cpu1: scu field not cleared");
        return CPU1_E_REG;
    }
    return CPU1_OK;
}

// Holds core 1 in reset while the SCU marks it powered off, so it gets no snoops as the reset lands.
// The monitor boot and Linux online need the field back at 00.
static int scu_hold(void)
{
    uint32_t s = mrd(PL_SCU_PWRST), base, r;
    int rc = CPU1_OK;

    if (s == 0xFFFFFFFFu) {
        say("cpu1: scu field unknown");
        return CPU1_E_REG;
    }
    base = s & ~PL_SCU_PWRST_CPU1;
    if (mwr(PL_SCU_PWRST, base | PL_SCU_PWRST_CPU1)) {
        say("cpu1: scu guard failed, plain hold");
        return hold();
    }
    r = mrd(PL_SCU_PWRST);
    if (r == 0xFFFFFFFFu) {
        say("cpu1: scu field unknown");
        rc = CPU1_E_REG;
    } else if ((r & PL_SCU_PWRST_CPU1) != PL_SCU_PWRST_CPU1) {
        say("cpu1: scu guard failed, plain hold");
    } else {
        sleep_ms(1);
    }
    if (hold())
        rc = CPU1_E_REG;
    if (mwr(PL_SCU_PWRST, base) || (mrd(PL_SCU_PWRST) & PL_SCU_PWRST_CPU1)) {
        say("cpu1: scu field not restored");
        rc = CPU1_E_REG;
    }
    return rc;
}

// A released core 1 fetches from PA 0, so Linux's headsmp.S secondary_trampoline (LE) must still be there.
// Word 2 holds PAGE_OFFSET and is not checked.
static int trampoline_ok(void)
{
    static const uint32_t w[][2] = {
        { 0x0u, 0xE28F0010u }, { 0x4u, 0xE8900006u }, { 0xCu, 0xE5923000u }, { 0x10u, 0xE5934000u },
        { 0x14u, 0xE12FFF14u }
    };

    for (size_t i = 0; i < sizeof w / sizeof w[0]; i++)
        if (mrd(w[i][0]) != w[i][1])
            return 0;
    return 1;
}

// Word 0x8 subtracts PAGE_OFFSET, word 0x1C is the VA of socfpga_cpu1start_addr. Never reads outside Linux RAM.
static int trampoline_target_ok(void)
{
    uint32_t sub = mrd(0x8u), rot, imm, po, pa;

    if ((sub & 0xFFFFF000u) != 0xE2422000u)
        return 0;
    rot = (sub >> 8 & 0xFu) * 2u;
    imm = sub & 0xFFu;
    po = rot ? imm >> rot | imm << (32u - rot) : imm;
    pa = mrd(0x1Cu) - po;
    if ((pa & 3u) || pa >= LINUX_RAM_END)
        return 0;
    return mrd(pa) == PL_SYSMGR_CPU1STARTADDR;
}

int cpu1_take(uint32_t entry)
{
    uint32_t v;
    int on, held, fast, kept = 0;

    if (mon_live())
        return CPU1_E_LIVE;
    if (affinity(0))
        return CPU1_E_AFFINITY;
    on = online();
    if (on < 0)
        return CPU1_E_SYSFS;
    if (scu_clear())
        return CPU1_E_REG;
    // a core held since a kept park never rejoined Linux, so it needs no reset edge, only a trampoline
    held = on == '0' && held_in_reset();
    fast = held && trampoline_ok() && trampoline_target_ok();
    if (!fast) {
        // cpu1 may still be entering WFI after the offline write returns
        if (on == '1') {
            if (online_set('0'))
                return CPU1_E_SYSFS;
            sleep_ms(SETTLE_MS);
        }
        // if Linux's trampoline is still at PA 0, the online 1/0 cycle isn't needed
        kept = !held && (on == '0' || on == '1') && trampoline_ok() && trampoline_target_ok();
        if (!kept) {
            say("cpu1: %s", held ? "held, no trampoline, hotplug cycle" : "no trampoline, hotplug cycle");
            if (online_set('1') || online_set('0'))
                return CPU1_E_SYSFS;
            sleep_ms(SETTLE_MS);
        }
        if (scu_hold())
            return CPU1_E_REG;
    }
    if (mwr(PL_SYSMGR_CPU1STARTADDR, entry))
        return CPU1_E_REG;
    if (mrd(PL_SYSMGR_CPU1STARTADDR) != entry)
        return CPU1_E_READBACK;
    v = mrd(PL_RSTMGR_MPUMODRST);
    if (mwr(PL_RSTMGR_MPUMODRST, v & ~PL_MPUMODRST_CPU1))
        return CPU1_E_REG;
    if (fast)
        say("cpu1: held, no hotplug cycle");
    else if (kept)
        say("cpu1: trampoline ok, no hotplug cycle");
    return CPU1_OK;
}

static int online_wait(void)
{
    uint32_t t = 0;

    for (;;) {
        if (online_is('1') == 1)
            return 1;
        if (t >= ONLINE_MS)
            return 0;
        sleep_ms(ONLINE_POLL_MS);
        t += ONLINE_POLL_MS;
    }
}

static int bring_online(void)
{
    int attempt;

    for (attempt = 0; attempt < 2; attempt++) {
        if (hold() || scu_clear())
            return CPU1_E_REG;
        if (attempt)
            sleep_ms(RETRY_MS);
        if (!online_set('1') && online_wait()) {
            if (affinity(1))
                say("cpu1: cannot restore cpu1 affinity");
            return CPU1_OK;
        }
    }
    say("cpu1: %s", cpu1_error(CPU1_E_ONLINE));
    return CPU1_E_ONLINE;
}

static int parked_to_linux(void)
{
    // park() acks PARKED just before its WFE: let core 1 reach that before the hold
    sleep_ms(SETTLE_MS);
    return bring_online();
}

static int parked(void)
{
    return mrd(ST(state)) == N70ST_STATE_PARKED;
}

static int park_and_return(void)
{
    int i, acked = 0;

    (void)mwr(ST(park_req), N70ST_PARK_REQUEST);
    for (i = 0; i < PARK_TRIES; i++) {
        if (parked()) {
            acked = 1;
            break;
        }
        sleep_ms(1);
    }
    if (!acked) {
        say("cpu1: %s", cpu1_error(CPU1_E_NO_PARK_ACK));
        say("cpu1: kept in reset (offline); a reboot returns it to Linux");
        (void)hold();
        return CPU1_E_NO_PARK_ACK;
    }
    return parked_to_linux();
}

const char *cpu1_state(void)
{
    int on;

    if (held_in_reset())
        return "held";
    on = online();
    return on == '1' ? "linux" : on == '0' ? "offline" : "unknown";
}

int cpu1_with_linux(void) { return !strcmp(cpu1_state(), "linux"); }

int cpu1_recover(void)
{
    int off = online_is('0');

    if (off < 0)
        return CPU1_E_SYSFS;
    if (!off)
        return CPU1_OK;
    // A monitor with a stale heartbeat may still park (its guest can mask IRQs for long), so ask it.
    // With no ack park_and_return keeps core 1 in reset.
    if (parked())
        return parked_to_linux();
    return park_and_return();
}
