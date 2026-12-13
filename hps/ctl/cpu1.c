// SPDX-License-Identifier: GPL-3.0-or-later
#include "cpu1.h"

enum {
    N70_LIVE_MS = 100,
    N70_ONLINE_MS = 2000,
    N70_ONLINE_POLL_MS = 10,
    N70_RETRY_MS = 100,
    N70_SETTLE_MS = 50,
    N70_PARK_TRIES = 1000,
    N70_C1RST_MS = 100
};

// Linux RAM ends below the U-Boot env (mem=511M)
#define N70_LINUX_RAM_END 0x1FF00000u

_Static_assert(sizeof(struct n70st) <= PL_C1RST_FLAG - PL_STATUS_BASE, "the n70st status block must end before the core 1 reset flag");

static const char *const g_n70_err_str[N70_NERR] = {
    "ok",
    "session live",
    "cannot set cpu affinity",
    "cpu1 hotplug access failed",
    "register write failed",
    "cpu1 entry readback mismatch; cpu1 left in reset",
    "cpu1 did not come back online",
    "no park ack",
    "DDR write failed",
    "cpu1 is owned by Linux",
};

const char *n70_strerror(int e)
{
    if (e > 0 || e <= -N70_NERR)
        return "unknown error";
    return g_n70_err_str[-e];
}

static void n70_say(const struct n70_io *io, const char *msg)
{
    if (io->log)
        io->log(io->ctx, msg);
}

int n70_mon_live(const struct n70_io *io)
{
    uint32_t st = io->rd32(io->ctx, N70_ST(state)), hb;

    // only a status page with the N70 magic is this monitor's
    if (io->rd32(io->ctx, N70_ST(magic)) != N70ST_MAGIC || (st != N70ST_STATE_BOOT && st != N70ST_STATE_RUN))
        return 0;
    hb = io->rd32(io->ctx, N70_ST(heartbeat));
    io->sleep_ms(io->ctx, N70_LIVE_MS);
    return io->rd32(io->ctx, N70_ST(heartbeat)) != hb;
}

static int n70_online_ch(const struct n70_io *io)
{
    char b[8];
    int n = io->sys_read(io->ctx, N70_CPU1_ONLINE, b, sizeof b);

    return n < 1 ? -1 : (unsigned char)b[0];
}

static int n70_online_is(const struct n70_io *io, char want)
{
    int c = n70_online_ch(io);

    return c < 0 ? -1 : c == want;
}

static int n70_cpu1_hold(const struct n70_io *io)
{
    uint32_t v = io->rd32(io->ctx, PL_RSTMGR_MPUMODRST);

    return io->wr32(io->ctx, PL_RSTMGR_MPUMODRST, v | PL_MPUMODRST_CPU1) ? N70_E_REG : N70_OK;
}

static int n70_held(const struct n70_io *io)
{
    return (io->rd32(io->ctx, PL_RSTMGR_MPUMODRST) & PL_MPUMODRST_CPU1) != 0;
}

// a failed /dev/mem map reads all ones: the field is unknown then, never taken as 00
static int n70_scu_clear(const struct n70_io *io)
{
    uint32_t v = io->rd32(io->ctx, PL_SCU_PWRST);

    if (v == 0xFFFFFFFFu) {
        n70_say(io, "cpu1 scu field unknown");
        return N70_E_REG;
    }
    if (!(v & PL_SCU_PWRST_CPU1))
        return N70_OK;
    if (io->wr32(io->ctx, PL_SCU_PWRST, v & ~PL_SCU_PWRST_CPU1) ||
        (io->rd32(io->ctx, PL_SCU_PWRST) & PL_SCU_PWRST_CPU1)) {
        n70_say(io, "cpu1 scu field not cleared");
        return N70_E_REG;
    }
    return N70_OK;
}

// a core marked powered off gets no snoops while the reset edge lands; the monitor boot and Linux online
// need the field back at 00 (lim_pick)
static int n70_scu_hold(const struct n70_io *io)
{
    uint32_t s = io->rd32(io->ctx, PL_SCU_PWRST), base, r;
    int rc = N70_OK;

    if (s == 0xFFFFFFFFu) {
        n70_say(io, "cpu1 scu field unknown");
        return N70_E_REG;
    }
    base = s & ~PL_SCU_PWRST_CPU1;
    if (io->wr32(io->ctx, PL_SCU_PWRST, base | PL_SCU_PWRST_CPU1)) {
        n70_say(io, "cpu1 scu guard failed, plain hold");
        return n70_cpu1_hold(io);
    }
    r = io->rd32(io->ctx, PL_SCU_PWRST);
    if (r == 0xFFFFFFFFu) {
        n70_say(io, "cpu1 scu field unknown");
        rc = N70_E_REG;
    } else if ((r & PL_SCU_PWRST_CPU1) != PL_SCU_PWRST_CPU1) {
        n70_say(io, "cpu1 scu guard failed, plain hold");
    } else {
        io->sleep_ms(io->ctx, 1);
    }
    if (n70_cpu1_hold(io))
        rc = N70_E_REG;
    if (io->wr32(io->ctx, PL_SCU_PWRST, base) || (io->rd32(io->ctx, PL_SCU_PWRST) & PL_SCU_PWRST_CPU1)) {
        n70_say(io, "cpu1 scu field not restored");
        rc = N70_E_REG;
    }
    return rc;
}

static int n70_tramp_ok(const struct n70_io *io);
static int n70_tramp_chain_ok(const struct n70_io *io);

int n70_cpu1_take(const struct n70_io *io, uint32_t entry, int force)
{
    uint32_t v;
    int on, held, fast, kept = 0;

    if (!force && n70_mon_live(io))
        return N70_E_LIVE;
    if (io->set_affinity(io->ctx, 0))
        return N70_E_AFFINITY;
    on = n70_online_ch(io);
    if (on < 0)
        return N70_E_SYSFS;
    if (n70_scu_clear(io))
        return N70_E_REG;
    // a core held since a kept park never rejoined Linux, so it needs no reset edge, only a trampoline
    held = on == '0' && n70_held(io);
    fast = held && n70_tramp_ok(io) && n70_tramp_chain_ok(io);
    if (!fast) {
        // cpu1 may still be on its way into WFI after the offline write returns; Linux's online 1 resets it at once too
        if (on == '1') {
            if (io->sys_write(io->ctx, N70_CPU1_ONLINE, "0"))
                return N70_E_SYSFS;
            io->sleep_ms(io->ctx, N70_SETTLE_MS);
        }
        // Linux's boot or last-return trampoline still at PA 0 makes the online 1/0 cycle redundant
        kept = !held && (on == '0' || on == '1') && n70_tramp_ok(io) && n70_tramp_chain_ok(io);
        if (!kept) {
            n70_say(io, held ? "cpu1 held, no trampoline, hotplug cycle" : "cpu1 no trampoline, hotplug cycle");
            if (io->sys_write(io->ctx, N70_CPU1_ONLINE, "1") || io->sys_write(io->ctx, N70_CPU1_ONLINE, "0"))
                return N70_E_SYSFS;
            io->sleep_ms(io->ctx, N70_SETTLE_MS);
        }
        if (n70_scu_hold(io))
            return N70_E_REG;
    }
    // a return that died inside its c1rst window leaves the flag set: start.S would never init the monitor
    if (io->wr32(io->ctx, PL_C1RST_FLAG, 0))
        return N70_E_MEM;
    if (io->wr32(io->ctx, PL_SYSMGR_CPU1STARTADDR, entry))
        return N70_E_REG;
    if (io->rd32(io->ctx, PL_SYSMGR_CPU1STARTADDR) != entry)
        return N70_E_READBACK;
    v = io->rd32(io->ctx, PL_RSTMGR_MPUMODRST);
    if (io->wr32(io->ctx, PL_RSTMGR_MPUMODRST, v & ~PL_MPUMODRST_CPU1))
        return N70_E_REG;
    if (fast)
        n70_say(io, "cpu1 held, no hotplug cycle");
    else if (kept)
        n70_say(io, "cpu1 trampoline ok, no hotplug cycle");
    return N70_OK;
}

static int n70_online_wait(const struct n70_io *io)
{
    uint32_t t = 0;

    for (;;) {
        if (n70_online_is(io, '1') == 1)
            return 1;
        if (t >= N70_ONLINE_MS)
            return 0;
        io->sleep_ms(io->ctx, N70_ONLINE_POLL_MS);
        t += N70_ONLINE_POLL_MS;
    }
}

static int n70_return_body(const struct n70_io *io)
{
    int attempt;

    for (attempt = 0; attempt < 2; attempt++) {
        if (n70_cpu1_hold(io) || n70_scu_clear(io))
            return N70_E_REG;
        if (attempt)
            io->sleep_ms(io->ctx, N70_RETRY_MS);
        if (!io->sys_write(io->ctx, N70_CPU1_ONLINE, "1") && n70_online_wait(io)) {
            if (io->set_affinity(io->ctx, 1))
                n70_say(io, "cannot restore cpu1 affinity");
            return N70_OK;
        }
    }
    n70_say(io, n70_strerror(N70_E_ONLINE));
    return N70_E_ONLINE;
}

static int n70_c1rst_start(const struct n70_io *io)
{
    uint32_t v;

    if (io->wr32(io->ctx, PL_C1RST_DONE, 0) || io->wr32(io->ctx, PL_C1RST_FLAG, PL_C1RST_ARM) ||
        io->wr32(io->ctx, PL_SYSMGR_CPU1STARTADDR, PL_MON_BASE) ||
        io->rd32(io->ctx, PL_SYSMGR_CPU1STARTADDR) != PL_MON_BASE)
        return -1;
    v = io->rd32(io->ctx, PL_RSTMGR_MPUMODRST);
    return io->wr32(io->ctx, PL_RSTMGR_MPUMODRST, v & ~PL_MPUMODRST_CPU1) ? -1 : 0;
}

// only core 1 reaches its banked IGROUPR0 and GICC_CTLR, so it runs the monitor entry start.S c1rst once
static void n70_c1rst(const struct n70_io *io)
{
    uint32_t t = 0;

    if (n70_cpu1_hold(io))
        return;
    if (n70_c1rst_start(io)) {
        n70_say(io, "cpu1 GIC reset skipped");
    } else {
        while (io->rd32(io->ctx, PL_C1RST_DONE) != PL_C1RST_DONE_V) {
            if (t >= N70_C1RST_MS) {
                n70_say(io, "cpu1 GIC reset: no done word");
                break;
            }
            io->sleep_ms(io->ctx, 1);
            t++;
        }
    }
    // clear only with cpu1 held: a late core 1 must never see the flag gone and boot the monitor
    if (!n70_cpu1_hold(io))
        (void)io->wr32(io->ctx, PL_C1RST_FLAG, 0);
}

// a released core 1 fetches from PA 0: Linux's headsmp.S secondary_trampoline (LE) from its last cpu1 online
// (boot, a return or the take's fallback cycle) must still be there; word 2 holds PAGE_OFFSET and is not checked
static int n70_tramp_ok(const struct n70_io *io)
{
    static const uint32_t w[][2] = {
        { 0x0u, 0xE28F0010u }, { 0x4u, 0xE8900006u }, { 0xCu, 0xE5923000u }, { 0x10u, 0xE5934000u },
        { 0x14u, 0xE12FFF14u }
    };
    size_t i;

    for (i = 0; i < sizeof w / sizeof w[0]; i++)
        if (io->rd32(io->ctx, w[i][0]) != w[i][1])
            return 0;
    return 1;
}

// word 0x8 subtracts PAGE_OFFSET, word 0x1C is the VA of socfpga_cpu1start_addr; a bad VA is never read outside
// Linux RAM
static int n70_tramp_chain_ok(const struct n70_io *io)
{
    uint32_t sub = io->rd32(io->ctx, 0x8u), rot, imm, po, pa;

    if ((sub & 0xFFFFF000u) != 0xE2422000u)
        return 0;
    rot = (sub >> 8 & 0xFu) * 2u;
    imm = sub & 0xFFu;
    po = rot ? imm >> rot | imm << (32u - rot) : imm;
    pa = io->rd32(io->ctx, 0x1Cu) - po;
    if ((pa & 3u) || pa >= N70_LINUX_RAM_END)
        return 0;
    return io->rd32(io->ctx, pa) == PL_SYSMGR_CPU1STARTADDR;
}

// a park ack means irq_hw_park restored the GIC; a monitor image without the marker has no entry
static int n70_back_body(const struct n70_io *io, int parked)
{
    // park() acks PARKED before its publish() L2 sync store: let core 1 reach its WFE before the hold
    if (parked)
        io->sleep_ms(io->ctx, N70_SETTLE_MS);
    if (!parked && io->rd32(io->ctx, PL_C1RST_MARK_PA) == PL_C1RST_MARK) {
        if (n70_tramp_ok(io))
            n70_c1rst(io);
        else
            n70_say(io, "cpu1 GIC reset skipped: no trampoline at PA 0");
    }
    return n70_return_body(io);
}

static int n70_parked(const struct n70_io *io)
{
    return io->rd32(io->ctx, N70_ST(state)) == N70ST_STATE_PARKED;
}

static int n70_park_body(const struct n70_io *io)
{
    int i, acked = 0;

    (void)io->wr32(io->ctx, N70_ST(park_req), N70ST_PARK_REQUEST);
    for (i = 0; i < N70_PARK_TRIES; i++) {
        if (io->rd32(io->ctx, N70_ST(state)) == N70ST_STATE_PARKED) {
            acked = 1;
            break;
        }
        io->sleep_ms(io->ctx, 1);
    }
    if (!acked) {
        // bringing Linux's cpu1 back after resetting a monitor that did not park can hang Linux in
        // bringup_cpu: keep core 1 held in reset instead. Linux runs on core 0, and the next start takes
        // core 1 from here
        n70_say(io, n70_strerror(N70_E_NO_PARK_ACK));
        n70_say(io, "cpu1 kept in reset (offline); a reboot returns it to Linux");
        (void)n70_cpu1_hold(io);
        return N70_E_NO_PARK_ACK;
    }
    return n70_back_body(io, 1);
}

const char *n70_cpu1_state(const struct n70_io *io)
{
    int on;

    if (n70_held(io))
        return "held";
    on = n70_online_ch(io);
    return on == '1' ? "linux" : on == '0' ? "offline" : "unknown";
}

int n70_mon_park(const struct n70_io *io)
{
    // an unreadable or non-0 online means Linux owns cpu1: a reset there would kill a running cpu
    return n70_online_is(io, '0') == 1 ? n70_park_body(io) : N70_E_CPU1_LINUX;
}

int n70_cpu1_recover(const struct n70_io *io)
{
    int off = n70_online_is(io, '0');

    if (off < 0)
        return N70_E_SYSFS;
    if (!off)
        return N70_OK;
    // a monitor whose heartbeat looks stale may still answer a park (its guest can mask IRQs for long), and
    // resetting an unparked core 1 before giving it to Linux can hang Linux in bringup_cpu: ask it to park, and
    // with no ack n70_park_body keeps core 1 held in reset
    if (n70_parked(io))
        return n70_back_body(io, 1);
    return n70_park_body(io);
}
