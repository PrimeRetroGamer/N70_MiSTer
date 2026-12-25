// SPDX-License-Identifier: GPL-3.0-or-later
// Profiles (n70ctl cmd prof): where core 1's time goes, guest pc samples and the work behind each frame.
#include "mon.h"
#include "dev.h"

// guest pc samples (PROF_SAMPLES) at their own jittered 1-3 ms times, not at device events, which would favour the
// code just after I/O traps
static uint64_t g_samp_next;
static uint32_t g_samp_rnd = 0x2545F491u;

uint32_t g_pf_last, g_pf_skip, g_pf_slept, g_pf_sleep_from;
uint32_t g_prof, g_psub[PS_N];

// The A9's event counters, 0-5 as set up here, and its cycles / 64. Counters 0 and 5 also serve the speed limit
// (prof.h pmu_ins, pmu_misp).
enum { PMU_INS, PMU_ITLB, PMU_DTLB, PMU_IMISS, PMU_DREFILL, PMU_MISPREDICTS, PMU_CYCLES, PMU_N };
static const uint8_t g_pmu_ev[PMU_CYCLES] = {
    [PMU_INS] = 0x68, [PMU_ITLB] = 0x02, [PMU_DTLB] = 0x05, [PMU_IMISS] = 0x01, [PMU_DREFILL] = 0x03,
    [PMU_MISPREDICTS] = 0x10,
};
static uint32_t g_pmu_last[PMU_N], g_pres_last;

static void pmu_read(uint32_t *v)
{
    uint32_t k;

    for (k = 0; k < PMU_CYCLES; k++) {
        MCR15(0, 9, 12, 5, k);
        isb();
        v[k] = MRC15(0, 9, 13, 2);
    }
    v[PMU_CYCLES] = MRC15(0, 9, 13, 0);
}

void pmu_start(void)
{
    uint32_t k;

    for (k = 0; k < PMU_CYCLES; k++) {
        MCR15(0, 9, 12, 5, k);
        isb();
        MCR15(0, 9, 13, 1, g_pmu_ev[k]);
    }
    MCR15(0, 9, 12, 0, 0x8u | 0x1u);        // D (cycles / 64), E
    MCR15(0, 9, 12, 1, 0x8000003Fu);
    isb();
    pmu_read(g_pmu_last);
}

// The work behind one frame, from the same counters. Wall time is the global timer's, which goes on while the A9 waits
// for a guest interrupt.
struct frame_profile {
    uint32_t wall, monitor, idle, cyc, ins, imiss, dtlb, syncs, sync_bytes;
};

uint32_t g_frame_idle, g_frame_syncs, g_frame_sync_bytes;
static struct frame_profile g_frame_last;
static uint32_t g_frame_publish;
static int g_frame_have_last, g_frame_pending;

uint32_t g_mon_ins, g_mon_traps, g_trap_i0, g_mon_misp, g_trap_m0, g_tick_ins, g_tick_time;
uint32_t g_trn;

// the time in all handlers so far
uint32_t prof_handlers(void)
{
    return g_pf_c[PF_DFILL] + g_pf_c[PF_DIO] + g_pf_c[PF_DOTHER] + g_pf_c[PF_PCP15] + g_pf_c[PF_PFILL] +
           g_pf_c[PF_IRQ] + g_pf_c[PF_UND];
}

// Frame profile event: time (5 ns), guest instructions, monitor traps so far, and the guest
// instruction count and time at the last OS tick dispatch.
void frame_mark(const char *what)
{
    if (g_prof == PROF_FRAME)
        mlog("fm %s %u %u %u %u %u", what, gt_lo(), guest_ins(), g_mon_traps, g_tick_ins, g_tick_time);
}

// The time between frames shown, in ms: how many below each limit, and more; the longest
static const uint32_t g_fh_lim[7] = { 30, 60, 90, 120, 160, 250, 500 };
static uint32_t g_fh[8], g_fh_max, g_fi[16], g_fi_n;
static uint64_t g_fh_last, g_fh_log;

static void frame_hist(uint64_t now)
{
    uint32_t tenth = (uint32_t)((now - g_fh_last) / (GT_PER_MS / 10u)), ms = tenth / 10u, b;

    g_fh_last = now;
    if (!g_prof)
        return;
    if (g_prof == PROF_INTERVALS) {         // each interval in 0.1 ms, 16 to a line
        g_fi[g_fi_n++] = tenth;
        if (g_fi_n == 16u) {
            g_fi_n = 0;
            mlog("fi %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u", g_fi[0], g_fi[1], g_fi[2], g_fi[3], g_fi[4],
                 g_fi[5], g_fi[6], g_fi[7], g_fi[8], g_fi[9], g_fi[10], g_fi[11], g_fi[12], g_fi[13], g_fi[14],
                 g_fi[15]);
        }
    }
    for (b = 0; b < 7u && ms >= g_fh_lim[b]; b++)
        ;
    g_fh[b]++;
    if (ms > g_fh_max)
        g_fh_max = ms;
    if (now - g_fh_log < 5u * (uint64_t)PL_GTIMER_HZ)
        return;
    g_fh_log = now;
    mlog("frames ms: <30 %u <60 %u <90 %u <120 %u <160 %u <250 %u <500 %u more %u; longest %u; os tick doubled %u",
         g_fh[0], g_fh[1], g_fh[2], g_fh[3], g_fh[4], g_fh[5], g_fh[6], g_fh[7], g_fh_max, ic_ticks_doubled());
    memset(g_fh, 0, sizeof g_fh);
    g_fh_max = 0;
}

// the traps since the last frame shown
static void frame_traps(void)
{
    static uint32_t l_cp, l_io, l_ft, l_fr, l_irq;

    mlog("tr %u present cp %u io %u fl %u/%u girq %u", dev_tr_t(), ST->traps[N70T_CP15] - l_cp,
         ST->traps[N70T_IO] - l_io, g_fl_real - l_fr, g_fl_total - l_ft, ST->traps[N70T_GIRQ] - l_irq);
    l_cp = ST->traps[N70T_CP15];
    l_io = ST->traps[N70T_IO];
    l_ft = g_fl_total;
    l_fr = g_fl_real;
    l_irq = ST->traps[N70T_GIRQ];
}

void prof_frame_shown(void)
{
    if (g_prof)
        g_psub[PS_PRESENTS]++;
    frame_hist(gtime());
    if (g_prof >= PROF_TRACE && g_prof <= PROF_FRAME && g_trn < TRACE_LINES) {
        g_trn++;
        frame_traps();
    }
    if (g_prof == PROF_FRAME) {
        frame_mark("P");
        g_frame_publish = gt_lo();
        g_frame_pending = 1;
    }
}

// Called after the containing C trap handler has been charged to the
// existing counters, so LCD work and the rest of the IRQ are included once.
void frame_profile_finish(void)
{
    struct frame_profile now, *prev = &g_frame_last;
    uint32_t pmu[PMU_N];

    if (!g_frame_pending)
        return;
    g_frame_pending = 0;
    pmu_read(pmu);
    now.wall = gt_lo();
    now.monitor = prof_handlers();
    now.idle = g_frame_idle;
    now.cyc = pmu[PMU_CYCLES];
    now.ins = pmu[PMU_INS];
    now.imiss = pmu[PMU_IMISS];
    now.dtlb = pmu[PMU_DTLB];
    now.syncs = g_frame_syncs;
    now.sync_bytes = g_frame_sync_bytes;
    if (g_frame_have_last) {
        uint32_t wall = now.wall - prev->wall, handled = now.monitor - prev->monitor;
        uint32_t idle = now.idle - prev->idle;
        uint32_t guest = wall > handled ? wall - handled : 0;
        mlog("frame work pub %u wall %u guest %u mon %u idle %u",
             g_frame_publish, wall / GT_PER_US, guest / GT_PER_US, handled / GT_PER_US,
             idle / GT_PER_US);
        mlog("frame pmu cycles64 %u ins %u imiss %u dtlb %u isync %u bytes %u",
             now.cyc - prev->cyc, now.ins - prev->ins, now.imiss - prev->imiss, now.dtlb - prev->dtlb,
             now.syncs - prev->syncs, now.sync_bytes - prev->sync_bytes);
    }
    *prev = now;
    g_frame_have_last = 1;
}

void prof_set(uint32_t on)
{
    uint32_t k;

    for (k = 0; k < PF_N; k++)
        g_pf_t[k] = g_pf_n[k] = 0;
    g_pf_last = gt_lo();
    g_pf_skip = g_pf_slept = 0;
    g_prof = on;
    g_frame_have_last = g_frame_pending = 0;
    g_mon_traps = 0;
    g_samp_next = on == PROF_SAMPLES ? gtime() : 0;
    g_trn = 0;
    if (g_prof)
        pmu_start();
    mlog("profile %s", g_prof ? "on (every 5 s)" : "off");
}

// a part's time, in ns for each of n
static uint32_t ns_per(int part, uint32_t n)
{
    return g_psub[part] * 5u / n;
}

// every 5 s: where core 1's time went (prof.h PF_*), as per mille of the interval, with counts
void prof_tick(void)
{
    uint32_t now, span, slept, k, mon = 0, pm[PF_N], n[PF_N], v[PMU_N], d[PMU_N];

    if (!g_prof)
        return;
    now = gt_lo();
    span = now - g_pf_last;
    if (span < 5u * PL_GTIMER_HZ)
        return;
    if (g_pf_sleep_from)    // reported from inside the guest's WFI: its sleep so far is this window's
        g_pf_slept += now - ((int32_t)(g_pf_sleep_from - g_pf_last) < 0 ? g_pf_last : g_pf_sleep_from);
    g_pf_last = now;
    g_pf_skip = 0;      // slept before this report: the trap now running counts from here
    slept = g_pf_slept;
    g_pf_slept = 0;
    for (k = 0; k < PF_N; k++) {
        if (k != PF_DROP && k != PF_LCD)
            mon += g_pf_t[k];
        pm[k] = (uint32_t)((uint64_t)g_pf_t[k] * 1000u / span);
        n[k] = g_pf_n[k];
        g_pf_t[k] = g_pf_n[k] = 0;
    }
    mlog("prof %u/1000 in handlers: dfill %u/%u dio %u/%u dother %u/%u cp15 %u/%u pfill %u/%u irq %u/%u",
         (uint32_t)((uint64_t)mon * 1000u / span), pm[PF_DFILL], n[PF_DFILL], pm[PF_DIO], n[PF_DIO],
         pm[PF_DOTHER], n[PF_DOTHER], pm[PF_PCP15], n[PF_PCP15], pm[PF_PFILL], n[PF_PFILL], pm[PF_IRQ], n[PF_IRQ]);
    mlog("prof   of which lcd %u/%u drop %u/%u; und %u", pm[PF_LCD], n[PF_LCD], pm[PF_DROP], n[PF_DROP], n[PF_UND]);
    mlog("prof   slept in traps (guest idle, speed limit), not counted above: %u/1000",
         (uint32_t)((uint64_t)slept * 1000u / span));
    // ns per emulated I/O access: the guest walk of the fill that found I/O, the instruction fetch, its
    // emulation (the device model included), the device model alone, irq_sync after it; then, summed over every
    // trap and still per I/O access, the interrupt state checks and the timer re-arms
    if (n[PF_DIO])
        mlog("prof   per io (ns): walk %u fetch %u emulate %u (device %u) sync %u total %u; all traps: irq %u arm %u",
             ns_per(PS_IO_WALK, n[PF_DIO]), ns_per(PS_IO_FETCH, n[PF_DIO]), ns_per(PS_IO_EMULATE, n[PF_DIO]),
             ns_per(PS_IO_DEVICE, n[PF_DIO]), ns_per(PS_IO_SYNC, n[PF_DIO]),
             (uint32_t)((uint64_t)pm[PF_DIO] * span / 1000u) * 5u / n[PF_DIO], ns_per(PS_IRQ, n[PF_DIO]),
             ns_per(PS_ARM, n[PF_DIO]));
    // ns per guest TLB flush check: L1 entries, coarse tables, page-table pages made read-only again, TLB
    if (n[PF_DROP])
        mlog("prof   per flush (ns): l1 %u tables %u (compares %u, %u tables) protect %u tlb %u",
             ns_per(PS_FL_L1, n[PF_DROP]), ns_per(PS_FL_TABLES, n[PF_DROP]), ns_per(PS_FL_COMPARE, n[PF_DROP]),
             g_psub[PS_FL_TABLE_N] / n[PF_DROP], ns_per(PS_FL_PROTECT, n[PF_DROP]), ns_per(PS_FL_TLB, n[PF_DROP]));
    // us per 5 s cleaning frames the CPU wrote to DDR for the FPGA; frames presented
    mlog("prof   lcd (us/5 s): clean %u; presents %u", g_psub[PS_LCD_CLEAN] / GT_PER_US, g_psub[PS_PRESENTS]);
    if (n[PF_DIO])
        mlog("prof   per io (ns): advance %u, data walk %u", ns_per(PS_IO_ADVANCE, n[PF_DIO]),
             ns_per(PS_IO_DATA_WALK, n[PF_DIO]));
    mlog("prof   fpga register accesses done in the SMC trap: %u", g_smc_fast);
    g_smc_fast = 0;
    guest_jaudio_log();
    // ns per CP15 BKPT trap: the instruction fetch, the MMU-off check's walk, the action, the loop checks, irq_sync
    if (n[PF_PCP15])
        mlog("prof   per cp15 trap (ns): fetch %u walk %u apply %u loops %u", ns_per(PS_CP15_FETCH, n[PF_PCP15]),
             ns_per(PS_CP15_WALK, n[PF_PCP15]), ns_per(PS_CP15_APPLY, n[PF_PCP15]),
             ns_per(PS_CP15_LOOPS, n[PF_PCP15]));
    for (k = 0; k < PS_N; k++)
        g_psub[k] = 0;
    pmu_read(v);
    for (k = 0; k < PMU_N; k++) {
        d[k] = v[k] - g_pmu_last[k];
        g_pmu_last[k] = v[k];
    }
    // per second: Mcycles, Minstr, then thousands of each event
    mlog("pmu/s: cyc %uM ins %uM itlb %uk dtlb %uk imiss %uk drefill %uk mispred %uk; lcd frames %u in 5 s",
         (uint32_t)((uint64_t)d[PMU_CYCLES] * 64u / 5000000u), d[PMU_INS] / 5000000u, d[PMU_ITLB] / 5000u,
         d[PMU_DTLB] / 5000u, d[PMU_IMISS] / 5000u, d[PMU_DREFILL] / 5000u, d[PMU_MISPREDICTS] / 5000u,
         present_count() - g_pres_last);
    g_pres_last = present_count();
    guest_shadow_stats();
    guest_cp15_stats();
}

// when the next timed sample is due, for the tick
uint64_t prof_next(void)
{
    return g_samp_next ? g_samp_next : UINT64_MAX;
}

// at every monitor tick
static void tick_sample(volatile uint32_t *s)
{
    uint32_t u[4], k;

    guest_user_sample(u, 2u);               // lr_usr, sp_usr, 2 words of the user stack
    for (k = 0; k < 4u; k++)
        s[2u + k] = u[k];
    s[6] = g_pf_c[PF_IRQ];
    s[7] = g_pf_c[PF_UND];
    s[8] = g_pf_c[PF_DOTHER];
    s[9] = g_pf_c[PF_PCP15];
    s[10] = prof_handlers();
    s[11] = g_pf_c[PF_DROP];
    s[12] = g_pf_c[PF_DIO];
    s[13] = g_pf_c[PF_DFILL] + g_pf_c[PF_PFILL];
}

static void timed_sample(volatile uint32_t *s)
{
    uint32_t u[2], v[PMU_N];

    guest_user_sample(u, 0);                // lr_usr, sp_usr
    pmu_read(v);
    s[2] = u[0];
    s[3] = u[1];
    s[4] = v[PMU_CYCLES];
    s[5] = v[PMU_INS];
    s[6] = v[PMU_MISPREDICTS];
    s[7] = v[PMU_DTLB];
    s[8] = v[PMU_IMISS];
    s[9] = v[PMU_DREFILL];
    s[10] = prof_handlers();
    s[11] = g_pf_c[PF_IRQ];
    s[12] = g_pf_c[PF_DROP];
    s[13] = g_pf_c[PF_DIO];
}

// PL_TRACE_BASE holds a count, then 4096 samples of 16 words. Times are running totals in 5 ns, the last word is the
// trace's clock in 0.1 ms.
void prof_sample(uint32_t pc, uint32_t cpsr, uint64_t now)
{
    volatile uint32_t *r = (volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE), *s;

    if (!g_prof || g_prof == PROF_FRAME || (g_prof == PROF_SAMPLES && now < g_samp_next))
        return;
    s = r + 16u + 16u * (r[0] & 4095u);
    s[0] = pc;
    s[1] = cpsr;
    if (g_prof == PROF_SAMPLES) {
        timed_sample(s);
        g_samp_rnd ^= g_samp_rnd << 13;
        g_samp_rnd ^= g_samp_rnd >> 17;
        g_samp_rnd ^= g_samp_rnd << 5;
        g_samp_next = now + GT_PER_MS + g_samp_rnd % (2u * GT_PER_MS);
    } else {
        tick_sample(s);
    }
    s[14] = ST->traps[N70T_IO];
    s[15] = dev_tr_t();
    r[0] = r[0] + 1u;                       // last: n70ctl reads up to it
}
