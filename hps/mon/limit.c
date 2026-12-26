// SPDX-License-Identifier: GPL-3.0-or-later
// The CPU speed limit (OSD "CPU speed", N70CMD_CPUSPEED): an instruction budget. The guest earns g_lim_ipm
// instructions per ms and pays for what it runs (limit.h); each mispredicted branch is refunded.
// The balance holds at most LIM_CREDIT_MS of credit (no fast bursts after idling) and LIM_DEBT_MS of debt. A guest
// that is behind sleeps until the budget is back, but any interrupt it can take wakes it at once. Sleeps start only
// while it has IRQs on (else retry after LIM_RCK) and last at most LIM_HOLD: a driver that starts a timer and only then
// clears and unmasks its interrupt, as the keypad scan does, would lose the expiry in a longer one.
// The limit starts LIM_ARM_S after the monitor: the phone boots at full speed.
#include "mon.h"
#include "dev.h"

#define LIM_ARM_S       60u
#define LIM_CREDIT_MS   1
#define LIM_DEBT_MS     16
#define LIM_RCK         10000u              // 50 us
#define LIM_POLL        20000u              // 100 us: the longest sleep step (keypad and mailbox polls)
#define LIM_HOLD        GT_PER_MS           // 1 ms: the longest sleep (half the keypad scan timer)
#define LIM_TICK        20000u              // 100 us: monitor ticks while the limit is on
#define LIM_WINDOW      (100u * GT_PER_MS)  // the statistics' "worst 100 ms"
#define LIM_WP16        104u                // instructions of the wrong path per mispredict, x 16
#define LIM_N70         99500u              // instructions per ms: a real N70's native 3D benchmark score
#define LIM_FULL        825000u             // instructions per ms without a limit, about
#define LIM_UNLIMITED   0xFFFFu

uint32_t g_guest_idle;                      // 1 while the guest waits in WFI: its budget then is not lost
uint32_t g_thr_k16 = 16u;                   // the slowdown in 1/16 (sound queue margin, audio.c)
// OSD CPU speed: percent above LIM_N70 per selector value (4 unlimited, 5-7 unused: Limited)
static const uint16_t g_lim_pct[8] = { 0u, 50u, 100u, 200u, LIM_UNLIMITED, 0u, 0u, 0u };
static uint32_t g_lim_ipm, g_lim_cmd, g_lim_t, g_lim_g, g_lim_m, g_lim_armed;
static uint64_t g_lim_rck;                  // when to look again at a guest that had IRQs masked, 0: not waiting
static uint64_t g_lim_arm_t;
static int64_t g_lim_bal;
// for n70ctl cmd stats: guest instructions charged, refunded mispredicts, sleep time (5 ns), sleeps,
// sleeps ended by a guest interrupt
static uint32_t g_lim_sn, g_lim_si;
static uint64_t g_lim_sg, g_lim_sm, g_lim_ss, g_lim_st;       // 32 bits wrap after ~40 s at the N70 budget
// budget lost while the guest had work (credit over the cap outside WFI): in all, in the current 100 ms, worst 100 ms
static uint64_t g_lim_lost;
static uint32_t g_lim_lw, g_lim_lwt, g_lim_lmax;

uint32_t g_trap_at[PMU_N], g_mon_own[PMU_N];

void limit_init(void)
{
    static const uint32_t event[PMU_N] = { [PMU_INS] = 0x68, [PMU_MISPREDICTS] = 0x10 };
    uint32_t k;

    for (k = 0; k < PMU_N; k++) {
        MCR15(0, 9, 12, 5, k);
        isb();
        MCR15(0, 9, 13, 1, event[k]);
    }
    MCR15(0, 9, 12, 0, 1u);                 // on
    MCR15(0, 9, 12, 1, (1u << PMU_N) - 1u);
    isb();
}

static void lim_account(void)
{
    uint32_t t = gt_lo(), g = guest_count(PMU_INS), m = guest_count(PMU_MISPREDICTS), us = (t - g_lim_t) / GT_PER_US;
    uint32_t dg = g - g_lim_g, dm = m - g_lim_m, wp = (uint32_t)((uint64_t)dm * LIM_WP16 / 16u);
    int64_t credit = (int64_t)LIM_CREDIT_MS * g_lim_ipm, debt = (int64_t)LIM_DEBT_MS * g_lim_ipm;

    g_lim_t += us * GT_PER_US;
    if (us > 1000u * LIM_DEBT_MS)
        us = 1000u * LIM_DEBT_MS;
    g_lim_bal += (int64_t)((uint64_t)us * g_lim_ipm / 1000u);
    if (g_lim_bal > credit) {
        if (!g_guest_idle) {
            g_lim_lost += (uint64_t)(g_lim_bal - credit);
            g_lim_lw += (uint32_t)(g_lim_bal - credit);
        }
        g_lim_bal = credit;
    }
    if (t - g_lim_lwt >= LIM_WINDOW) {
        if (g_lim_lw > g_lim_lmax)
            g_lim_lmax = g_lim_lw;
        g_lim_lw = 0;
        g_lim_lwt = t;
    }
    dg = dg > wp ? dg - wp : 0u;
    g_lim_bal -= dg;
    if (g_lim_bal < -debt)
        g_lim_bal = -debt;
    g_lim_sg += dg;
    g_lim_sm += dm;
    g_lim_g = g;
    g_lim_m = m;
}

// sleep until the budget is back, an interrupt the guest can take is pending, or LIM_HOLD
static void lim_stall(void)
{
    uint64_t next, g;
    uint32_t t0 = gt_lo(), now, d;

    g_lim_sn++;
    for (;;) {
        dev_advance();
        if (ic_irq()) {
            g_lim_si++;
            g_lim_rck = gtime() + LIM_RCK;
            break;
        }
        lim_account();
        now = gt_lo();
        if (g_lim_bal >= 0 || now - t0 >= LIM_HOLD || ST->park_req || ST->cmd != ST->cmd_ack ||
            core_leaving())
            break;
        if (other_irq_pending())            // it goes its own way
            break;
        d = (uint32_t)((uint64_t)-g_lim_bal * GT_PER_MS / g_lim_ipm) + GT_PER_US;
        if (d > LIM_POLL)
            d = LIM_POLL;
        next = dev_next_gt();
        g = gtime();
        if (next > g && next - g < d)
            d = (uint32_t)(next - g) + 1u;
        nap(d);
    }
    g_lim_ss += gt_lo() - t0;
}

static void lim_restart(uint32_t ipm)
{
    g_lim_ipm = ipm;
    g_lim_rck = 0;          // one left in the past would fire the timer every microsecond
    g_lim_bal = 0;
    g_lim_t = gt_lo();
    g_lim_g = guest_count(PMU_INS);
    g_lim_m = guest_count(PMU_MISPREDICTS);
    g_lim_sg = g_lim_sm = g_lim_ss = g_lim_lost = 0;
    g_lim_sn = g_lim_si = g_lim_lw = g_lim_lmax = 0;
    g_lim_lwt = g_lim_t;
    g_lim_st = gtime();
}

void limit_tick(uint32_t cpsr)
{
    uint32_t pct = g_lim_pct[core_osd() >> N70C_OPT_CPU_SHIFT & 7u];
    uint32_t ipm = g_lim_cmd ? g_lim_cmd : pct == LIM_UNLIMITED ? 0u : LIM_N70 + LIM_N70 * pct / 100u;

    if (!g_lim_arm_t)
        g_lim_arm_t = gtime() + (uint64_t)LIM_ARM_S * PL_GTIMER_HZ;
    if (!g_lim_armed && gtime() >= g_lim_arm_t) {
        g_lim_armed = 1;
        mlog("cpu speed: limit armed");
    }
    if (!g_lim_armed)
        ipm = 0;
    if (ipm != g_lim_ipm) {
        mlog("cpu speed: %u instructions per ms%s", ipm, ipm ? "" : " (no limit)");
        lim_restart(ipm);
        g_thr_k16 = ipm ? 16u * LIM_FULL / ipm : 16u;
        if (g_thr_k16 < 16u)
            g_thr_k16 = 16u;
    }
    if (!ipm)
        return;
    if (g_lim_rck && gtime() >= g_lim_rck)
        g_lim_rck = 0;
    lim_account();
    if (g_lim_bal < 0) {
        if (cpsr & PSR_I)
            g_lim_rck = gtime() + LIM_RCK;
        else
            lim_stall();
    }
}

void limit_stats(void)
{
    uint64_t span = gtime() - g_lim_st;
    uint32_t ms = (uint32_t)(span / GT_PER_MS);

    mlog("cpu speed: %u per ms budget; guest ran %u per ms (%u mispredicts per ms refunded x%u/16), slept %u per "
         "mille in %u sleeps (%u ended by its IRQ)", g_lim_ipm, ms ? (uint32_t)(g_lim_sg / ms) : 0u,
         ms ? (uint32_t)(g_lim_sm / ms) : 0u, LIM_WP16, ms ? (uint32_t)(g_lim_ss / GT_PER_US / ms) : 0u,
         g_lim_sn, g_lim_si);
    mlog("cpu speed: lost while busy %u per ms; worst 100 ms lost %u", ms ? (uint32_t)(g_lim_lost / ms) : 0u,
         g_lim_lw > g_lim_lmax ? g_lim_lw : g_lim_lmax);
    lim_restart(g_lim_ipm);
}

// n70ctl cmd cpuspeed: instructions per ms, 0 to follow the OSD
void limit_cmd(uint32_t v) { g_lim_cmd = v; }

// when to look again, for the tick
uint64_t limit_next(uint64_t now)
{
    uint64_t next = g_lim_ipm ? now + LIM_TICK : UINT64_MAX;

    return g_lim_rck && next > g_lim_rck ? g_lim_rck : next;
}
