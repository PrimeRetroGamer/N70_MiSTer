// SPDX-License-Identifier: GPL-3.0-or-later
// Measuring the monitor and the phone: time per kind of trap, instruction counts, frames and the interrupt trace.
#ifndef N70_PROF_H
#define N70_PROF_H

#include "mon.h"

// time profile (global timer ticks, 200 MHz, low word) of the monitor's trap handling, logged every 5 s
// (prof.c): data aborts that fill a shadow entry / emulate I/O / other, prefetch aborts for CP15
// patches / fills, IRQs (monitor tick and guest IRQ routing), the LCD present, full shadow drops (a part of
// the CP15 time), undefined instructions
enum { PF_DFILL, PF_DIO, PF_DOTHER, PF_PCP15, PF_PFILL, PF_IRQ, PF_LCD, PF_DROP, PF_UND, PF_N };
extern uint32_t g_pf_t[PF_N], g_pf_n[PF_N], g_pf_c[PF_N];   // g_pf_c: running totals (timed pc samples)
static inline uint32_t gt_lo(void) { return rd32(PERIPH(PL_GTIMER_PA)); }
// n70ctl cmd prof: each up to PROF_PRESENTS adds to the one before
enum { PROF_OFF, PROF_TIME, PROF_INTERVALS, PROF_TRACE, PROF_PRESENTS, PROF_SAMPLES, PROF_FRAME };
extern uint32_t g_prof;
extern uint32_t g_frame_idle, g_frame_syncs, g_frame_sync_bytes;
void prof_frame_shown(void);
void frame_profile_finish(void);
void pmu_start(void);
void prof_set(uint32_t on);
void prof_tick(void);
void prof_sample(uint32_t pc, uint32_t cpsr, uint64_t now);
uint64_t prof_next(void);
uint32_t prof_handlers(void);

static inline uint32_t pf_t0(void) { return g_prof ? gt_lo() : 0; }
// Instructions (PMU counter 0, event 0x68) spent in the monitor's C trap handlers, so that the guest's own
// count is the total minus g_mon_ins (CPU speed limit, frame profile). g_trap_i0 holds the count at the
// current trap's entry. Event 0x68 also counts the wrong-path instructions the A9 renames after a mispredicted
// branch, so the branch mispredicts (counter 5, event 0x10) are kept the same way: g_mon_misp, g_trap_m0.
extern uint32_t g_mon_ins, g_mon_traps, g_trap_i0, g_mon_misp, g_trap_m0;
static inline uint32_t pmu_ins(void)
{
    uint32_t v;
    __asm__ volatile("mcr p15, 0, %1, c9, c12, 5\n\tisb\n\tmrc p15, 0, %0, c9, c13, 2" : "=r"(v) : "r"(0u));
    return v;
}
static inline uint32_t pmu_misp(void)
{
    uint32_t v;
    __asm__ volatile("mcr p15, 0, %1, c9, c12, 5\n\tisb\n\tmrc p15, 0, %0, c9, c13, 2" : "=r"(v) : "r"(5u));
    return v;
}
static inline uint32_t pf_i0(void)
{
    g_trap_m0 = pmu_misp();
    return g_trap_i0 = pmu_ins();
}
static inline void pf_iadd(uint32_t i0)
{
    g_mon_ins += pmu_ins() - i0;
    g_mon_misp += pmu_misp() - g_trap_m0;
    g_mon_traps++;
}
// guest instructions up to the current trap's entry
static inline uint32_t guest_ins(void) { return g_trap_i0 - g_mon_ins; }
// guest branch mispredicts up to the current trap's entry
static inline uint32_t guest_misp(void) { return g_trap_m0 - g_mon_misp; }
void frame_mark(const char *what);
// The current window's start (prof.c, the last report) and the time slept inside the trap now running (the
// guest's WFI, the speed limit's wait), which is no handler's work. prof_tick runs inside traps, so a trap that
// began before the report counts from the report, and a sleep likewise.
extern uint32_t g_pf_last, g_pf_skip, g_pf_slept;
extern uint32_t g_pf_sleep_from;       // the guest WFI's start while it sleeps (prof_tick reports inside it), else 0
static inline void pf_sleep(uint32_t s0)
{
    if (g_prof) {
        if ((int32_t)(s0 - g_pf_last) < 0)
            s0 = g_pf_last;
        uint32_t d = gt_lo() - s0;
        g_pf_skip += d;
        g_pf_slept += d;
    }
}
static inline void pf_add(int k, uint32_t t0)
{
    if (g_prof) {
        if (!t0 || (int32_t)(t0 - g_pf_last) < 0)
            t0 = g_pf_last;
        uint32_t d = gt_lo() - t0;
        if (k != PF_LCD && k != PF_DROP) {      // the trap that slept (lcd and drop are parts of other traps)
            d = d > g_pf_skip ? d - g_pf_skip : 0u;
            g_pf_skip = 0;
        }
        g_pf_t[k] += d;
        g_pf_c[k] += d;
        g_pf_n[k]++;
    }
}
// sub-phase timers in 5 ns (profile on), logged with prof: I/O trap (walk to the fill, instruction fetch, emulation,
// device model alone, irq_sync after it, advance, data walk), all traps (interrupt checks, timer re-arms), TLB flush
// checks (L1, coarse tables, their compares and count, re-protect, TLB), CP15 BKPT traps (fetch, MMU-off walk,
// action, loop checks), the LCD clean, and frames presented (a count)
enum { PS_IO_WALK, PS_IO_FETCH, PS_IO_EMULATE, PS_IO_DEVICE, PS_IO_SYNC, PS_IO_ADVANCE, PS_IO_DATA_WALK, PS_IRQ,
       PS_ARM, PS_FL_L1, PS_FL_TABLES, PS_FL_COMPARE, PS_FL_TABLE_N, PS_FL_PROTECT, PS_FL_TLB, PS_CP15_FETCH,
       PS_CP15_WALK, PS_CP15_APPLY, PS_CP15_LOOPS, PS_LCD_CLEAN, PS_PRESENTS, PS_N };
extern uint32_t g_psub[PS_N];
extern uint32_t g_fl_total, g_fl_real;  // cp15_run.c: TLB flush actions, flushes checked (profile 4 per-frame counts)
extern uint32_t g_tick_ins, g_tick_time;        // guest instructions and time at the last OS tick dispatched
// a line of the interrupt, timer and idle trace (times in 0.1 ms), as long as there aren't too many
#define TRACE_LINES 4000u
extern uint32_t g_trn;                  // logged so far
#define TRACE(...) do { if (g_prof == PROF_TRACE && g_trn < TRACE_LINES) { g_trn++; mlog(__VA_ARGS__); } } while (0)
extern uint32_t g_smc_fast;             // sites.c: FPGA register accesses done in the SMC trap (profile)
static inline void sub_add(int k, uint32_t t0)
{
    if (g_prof)
        g_psub[k] += gt_lo() - t0;
}

#endif
