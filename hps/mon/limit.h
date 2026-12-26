// SPDX-License-Identifier: GPL-3.0-or-later
// The CPU speed limit (limit.c), and counting what the guest runs for it.
#ifndef N70_LIMIT_H
#define N70_LIMIT_H

#include <stdint.h>

extern uint32_t g_guest_idle;           // 1 while the guest waits in WFI (cp15_run.c)
extern uint32_t g_thr_k16;              // guest slowdown in 1/16 (16: full speed)
void limit_init(void);
void limit_tick(uint32_t cpsr);
uint64_t limit_next(uint64_t now);
void limit_cmd(uint32_t v);
void limit_stats(void);

// The A9 counts every instruction as it renames it: the monitor's too, and those of a wrong path after a mispredicted
// branch. So each trap handler counts its own instructions and mispredicts, between trap_begin and trap_end; the rest
// are the guest's.
enum { PMU_INS, PMU_MISPREDICTS, PMU_N };
extern uint32_t g_trap_at[PMU_N];       // the counters at the current trap's entry
extern uint32_t g_mon_own[PMU_N];       // what the monitor's handlers used so far

static inline uint32_t pmu_read(uint32_t counter)
{
    uint32_t v;

    __asm__ volatile("mcr p15, 0, %1, c9, c12, 5\n\tisb\n\tmrc p15, 0, %0, c9, c13, 2" : "=r"(v) : "r"(counter));
    return v;
}

static inline void trap_begin(void)
{
    g_trap_at[PMU_MISPREDICTS] = pmu_read(PMU_MISPREDICTS);
    g_trap_at[PMU_INS] = pmu_read(PMU_INS);
}

static inline void trap_end(void)
{
    g_mon_own[PMU_INS] += pmu_read(PMU_INS) - g_trap_at[PMU_INS];
    g_mon_own[PMU_MISPREDICTS] += pmu_read(PMU_MISPREDICTS) - g_trap_at[PMU_MISPREDICTS];
}

// the guest's own, up to the current trap's entry
static inline uint32_t guest_count(uint32_t counter) { return g_trap_at[counter] - g_mon_own[counter]; }

#endif
