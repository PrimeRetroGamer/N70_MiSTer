// SPDX-License-Identifier: GPL-3.0-or-later
// The trace of thread and process switches (N70CMD_SWTRACE), for diagnostics. An entry of 8 words at the DACR write of
// every context restore and at every address-space switch: {global timer, pc, current thread, current process, monitor
// time total (5 ns, profile on), CP15 traps, I/O traps, time in 0.1 ms}
#include "guest.h"
#include "dev.h"

#define SWT_N       32768u                  // entries; then it stops
#define SWT_COUNT   ((volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE + 0x7FFF0u))      // written so far
#define SWT_ENTRIES ((volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE + 0x80000u))
#define CURRENT_THREAD  0x8000295Cu         // the kernel's pointers
#define CURRENT_PROCESS 0x80002964u
uint32_t g_swt_left;
static uint32_t g_swt_i;

void guest_swtrace(uint32_t n)
{
    g_swt_i = 0;
    g_swt_left = n > SWT_N ? SWT_N : n;
    *SWT_COUNT = 0;
    mlog("swtrace: next %u switches", g_swt_left);
}

// an idle wait (WFI) while the trace runs: {global timer at the wake, ~0, slept (5 ns), pending lines IH1,
// IH2 bank 0, bank 1, banks 2|3, time in 0.1 ms}
void swt_wfi(uint32_t slept)
{
    volatile uint32_t *r;
    uint32_t p[6];

    if (!g_swt_left)
        return;
    r = SWT_ENTRIES + 8u * g_swt_i;
    ic_pending(p);
    r[0] = gt_lo();
    r[1] = ~0u;
    r[2] = slept;
    r[3] = p[0];
    r[4] = p[1];
    r[5] = p[2];
    r[6] = p[3] | p[4];
    r[7] = dev_tr_t();
    g_swt_i++;
    *SWT_COUNT = g_swt_i;
    if (!--g_swt_left)
        mlog("swtrace: %u entries recorded", g_swt_i);
}

void swt_rec(uint32_t pc)
{
    volatile uint32_t *r = SWT_ENTRIES + 8u * g_swt_i;
    uint32_t pa, th = 0, pr = 0;
    int ok = 1;

    if ((pa = gtrans(CURRENT_THREAD)) != ~0u)
        th = gpa_rd32(pa, &ok);
    if ((pa = gtrans(CURRENT_PROCESS)) != ~0u)
        pr = gpa_rd32(pa, &ok);
    r[0] = gt_lo();
    r[1] = pc;
    r[2] = th;
    r[3] = pr;
    r[4] = prof_handlers();
    r[5] = ST->traps[N70T_CP15];
    r[6] = ST->traps[N70T_IO];
    r[7] = dev_tr_t();
    g_swt_i++;
    *SWT_COUNT = g_swt_i;
    if (!--g_swt_left)
        mlog("swtrace: %u switches recorded", g_swt_i);
}
