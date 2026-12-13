// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_MON_H
#define N70_MON_H

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

#include "../common/n70_platform.h"
#include "../common/n70_status.h"
#include "../common/n70_keyboard.h"

#define ST ((volatile struct n70st *)MON_VA_OF(PL_STATUS_BASE))

// The monitor window's domain: guest shadow entries carry the guest's own domains,
// the real DACR is the guest's with this one forced to Client (window pages are AP no-access); the monitor runs
// with it Manager (vectors.S DACR_MON). Guest entries in this domain fall back to effective permissions.
#define MON_DOMAIN  15u
#define DACR_IDENT  0x55555555u     // guest MMU off: identity entries in domain 0, all Client
extern uint32_t g_hdacr;                // the real DACR while the guest runs (vectors.S loads it)
// guest.c
void l2_range(uint32_t op, uint32_t lo, uint32_t hi);
void guest_svc_log(uint32_t n);         // n70ctl cmd svclog
void guest_svc_wallet(void);            // an armed executive-call log starts (ssi.c wallet list reply)
void guest_imb_log(uint32_t n);         // n70ctl cmd imblog
void guest_swtrace(uint32_t n);         // n70ctl cmd swtrace
void guest_pt_audit(uint32_t on);       // n70ctl cmd ptaudit
void guest_watch(uint32_t va, uint32_t nlog);   // n70ctl cmd watch
void guest_watch_tick(void);
// guest_probe.inc
void guest_fn_probe(uint32_t va, uint32_t n, uint32_t dump, uint32_t r1);   // n70ctl cmd fnprobe
void guest_rdva(uint32_t va, uint32_t n, uint32_t *res);                    // n70ctl cmd rdva
uint32_t guest_poke(uint32_t va, uint32_t val, uint32_t old);               // n70ctl cmd pokeva
// guest_java.inc
void guest_jaudio(uint32_t m);          // n70ctl cmd jaudio
void guest_javaclock(uint32_t mode, uint32_t res[4]);
void guest_jaudio_log(void);            // accelerated Java audio counters (profile log)
void jfix_range(uint32_t va, uint32_t len);     // Java VM fixes over an I-cache sync
void jfix_all(void);
void guest_fix_tick(void);              // firmware fixes checked every monitor tick
int guest_keyboard_pending(void);

// vectors.S frame: {spsr, pad, r0-r12, lr}
struct frame {
    uint32_t spsr;
    uint32_t pad;
    uint32_t r[13];
    uint32_t lr;
};

static inline uint32_t rd32(uint32_t a) { return *(volatile uint32_t *)a; }

// time profile (global timer ticks, 200 MHz, low word) of the monitor's trap handling, logged every 5 s
// (main.c prof_tick): data aborts that fill a shadow entry / emulate I/O / other, prefetch aborts for CP15
// patches / fills, IRQs (monitor tick and guest IRQ routing), the LCD present, full shadow drops (a part of
// the CP15 time), undefined instructions
enum { PF_DFILL, PF_DIO, PF_DOTHER, PF_PCP15, PF_PFILL, PF_IRQ, PF_LCD, PF_DROP, PF_UND, PF_N };
extern uint32_t g_pf_t[PF_N], g_pf_n[PF_N], g_pf_c[PF_N];   // g_pf_c: running totals (timed pc samples)
#define GT_LO_VA (MON_PERIPH_VA + (PL_GTIMER_PA & 0xFFFFFu))
static inline uint32_t gt_lo(void) { return *(volatile uint32_t *)GT_LO_VA; }
extern uint32_t g_prof;             // main.c: profile on (N70CMD_PROF); off by default
#define N70_PROF_FRAME 6u
extern uint32_t g_frame_idle, g_frame_syncs, g_frame_sync_bytes;
extern uint32_t g_guest_idle;           // main.c: 1 while the guest waits in WFI (guest.c)
extern uint32_t g_thr_k16;             // main.c: guest slowdown in 1/16 (16: full speed)
void frame_profile_publish(uint64_t first_write);
void frame_profile_finish(void);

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
static inline void pf_add(int k, uint32_t t0)
{
    if (g_prof) {
        uint32_t d = gt_lo() - t0;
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
extern uint32_t g_fl_total, g_fl_real;  // guest.c: TLB flush actions, flushes checked (profile 4 per-frame counts)
extern uint32_t g_trn;                  // dev.c: profile 3 trace lines logged so far
extern uint32_t g_smc_fast;             // guest.c: FPGA register accesses done in the SMC trap (profile)
static inline void sub_add(int k, uint32_t t0)
{
    if (g_prof)
        g_psub[k] += gt_lo() - t0;
}
static inline void wr32(uint32_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline void dsb(void) { __asm__ volatile("dsb" : : : "memory"); }
static inline void isb(void) { __asm__ volatile("isb" : : : "memory"); }

#define MRC15(op1, crn, crm, op2) ({ uint32_t _v; \
    __asm__ volatile("mrc p15, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : "=r"(_v)); _v; })
#define MCR15(op1, crn, crm, op2, v) \
    __asm__ volatile("mcr p15, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : : "r"((uint32_t)(v)) : "memory")

// start.S
void dcache_inval_all(void);
void dcache_clean_all(void);
void dcache_clean_inv_all(void);

// log.c
void log_init(void);
int log_check(void);
void logf(const char *fmt, ...);  // %x %u %d %c %s, width and 0 pad; every number is a uint32_t
extern uint32_t g_logt;            // main.c: event log on (N70CMD_EVLOG); off by default
// routine per-event lines (modem replies, card commands, sound streams, MMU switches): only with N70CMD_EVLOG
#define logt(...) do { if (g_logt) logf(__VA_ARGS__); } while (0)
int vfmt(char *b, int cap, const char *fmt, va_list ap);
uint64_t gtime(void);

// main.c
void __attribute__((noreturn)) park(uint32_t reason);
void crumb(uint32_t n, uint32_t v);
void mon_main(void);                    // start.S
void gic_tick_start(void);
void timer_arm(void);
int mon_wfi_wake(uint32_t pc, uint32_t cpsr);    // main.c: serve core 1's interrupt in a guest WFI
void irq_sync(uint32_t pc, uint32_t cpsr);
uint32_t trap_irq_c(struct frame *f);   // vectors.S

// io.c
uint32_t io_value(uint32_t pa);
void io_top(void);
void io_reset(void);
uint32_t io_access(uint32_t pa, unsigned size, int write, uint32_t v, uint32_t pc);

// dev.c
uint32_t dev_presents(void);

// guest.c
void __attribute__((noreturn)) guest_boot(void);
uint32_t guest_patch_count(void);
void guest_user_sample(uint32_t *out, uint32_t n);
void guest_shadow_stats(void);
void guest_cp15_stats(void);
// vectors.S trap entries
uint32_t trap_smc_c(struct frame *f);
uint32_t trap_dabt_c(struct frame *f);
uint32_t trap_pabt_c(struct frame *f);
uint32_t trap_svc_c(struct frame *f);
uint32_t trap_und_c(struct frame *f);
void trap_fiq_c(uint32_t lr, uint32_t spsr) __attribute__((noreturn));

#endif
