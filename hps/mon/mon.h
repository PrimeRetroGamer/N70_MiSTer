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
#define DACR_MON    0xC0000001u     // the monitor's own: its domain Manager, domain 0 Client (vectors.S)
#define DACR_IDENT  0x55555555u     // guest MMU off: identity entries in domain 0, all Client
// The page tables' entries (ARM short descriptors): S_ a megabyte, P_ a 4 KB page
#define S_SECT      0x2u
#define S_DOMM      (MON_DOMAIN << 5)       // the window's domain: no access for the guest
#define S_XN        0x10u
#define S_WB_ONC    (0x4000u | 0x4u)        // normal, inner write-back WA, outer non-cacheable
#define S_WB_OWB    (0x5000u | 0x4u)        // normal, inner and outer write-back WA (the L2)
#define S_NC        0x1000u                 // normal, non-cacheable
#define S_DEV       0x4u                    // shareable device
#define P_TABLE     0x1u                    // a megabyte in pages
#define P_WB_OWB    (0x140u | 0x4u | 0x2u)  // as S_WB_OWB
#define P_XN        0x1u
#define P_DEV       0x6u                    // shareable device
#define P_RO        0x200u                  // AP[2]: read-only
#define P_PL1_RO    (P_RO | 0x10u)          // for the monitor alone

extern uint32_t g_hdacr;                // the real DACR while the guest runs (vectors.S loads it)

#define PSR_MODE    0x1Fu
#define PSR_T       0x20u
#define PSR_F       0x40u
#define PSR_I       0x80u
#define PSR_C       0x20000000u
#define PSR_Z       0x40000000u
#define PSR_FLAGS   0xF0000000u

#define PERIPH(pa)  (MON_PERIPH_VA + ((pa) & 0xFFFFFu))
#define GT_PER_MS   (PL_GTIMER_HZ / 1000u)      // global timer ticks per ms (200 MHz)
#define GT_PER_US   (PL_GTIMER_HZ / 1000000u)   // and per microsecond

// vectors.S frame: {spsr, pad, r0-r12, lr}
struct frame {
    uint32_t spsr;
    uint32_t pad;
    uint32_t r[13];
    uint32_t lr;
};

static inline uint32_t rd32(uint32_t a) { return *(volatile uint32_t *)a; }
static inline void wr32(uint32_t a, uint32_t v) { *(volatile uint32_t *)a = v; }

static inline void dsb(void) { __asm__ volatile("dsb" : : : "memory"); }
static inline void isb(void) { __asm__ volatile("isb" : : : "memory"); }

#define MRC15(op1, crn, crm, op2) ({ uint32_t _v; \
    __asm__ volatile("mrc p15, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : "=r"(_v)); _v; })
#define MCR15(op1, crn, crm, op2, v) \
    __asm__ volatile("mcr p15, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : : "r"((uint32_t)(v)) : "memory")

// one line of core 1's own cache by address: write it out, throw it away, make it visible to instruction fetches
static inline void line_clean(uint32_t va) { MCR15(0, 7, 10, 1, va); }
static inline void line_drop(uint32_t va) { MCR15(0, 7, 6, 1, va); }
static inline void line_clean_drop(uint32_t va) { MCR15(0, 7, 14, 1, va); }
static inline void line_clean_code(uint32_t va) { MCR15(0, 7, 11, 1, va); }
// the same for n bytes; dropping cleans too, for data someone else wrote behind lines that may be shared
static inline void range_clean(uint32_t va, uint32_t n)
{
    uint32_t a;

    for (a = va & ~31u; a < va + n; a += 32u)
        line_clean(a);
    dsb();
}
static inline void range_clean_drop(uint32_t va, uint32_t n)
{
    uint32_t a;

    for (a = va & ~31u; a < va + n; a += 32u)
        line_clean_drop(a);
    dsb();
}
// a page's translation
static inline void tlb_drop(uint32_t va) { MCR15(0, 8, 7, 1, va); }
// the instruction cache and the branch predictor
static inline void icache_drop(void)
{
    MCR15(0, 7, 5, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
}

// every translation
static inline void tlb_flush(void)
{
    dsb();
    MCR15(0, 8, 7, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
}

// start.S
void dcache_inval_all(void);
void dcache_clean_all(void);
void dcache_clean_inv_all(void);

// log.c
void log_init(void);
void mlog(const char *fmt, ...);  // %x %u %d %c %s, width and 0 pad; every number is a uint32_t
extern uint32_t g_logt;            // event log on (N70CMD_EVLOG); off by default
// routine per-event lines (modem replies, card commands, sound streams, MMU switches): only with N70CMD_EVLOG
#define logt(...) do { if (g_logt) mlog(__VA_ARGS__); } while (0)
#define HASH_MULTIPLY(x) ((x) * 2654435761u)   // 2^32 / golden ratio: the high bits are the hash
uint64_t gtime(void);                   // global timer, 200 MHz
static inline uint32_t gt_lo(void) { return rd32(PERIPH(PL_GTIMER_PA)); }       // its low word

// main.c
void *memcpy(void *d, const void *s, size_t n);
void *memset(void *d, int c, size_t n);
enum { L2_SYNC = 0x730, L2_INVALIDATE = 0x770, L2_CLEAN = 0x7B0, L2_CLEAN_INVALIDATE = 0x7F0 };
void l2_range(uint32_t op, uint32_t lo, uint32_t hi);
void nap(uint32_t d);
int other_irq_pending(void);
void __attribute__((noreturn)) park(uint32_t reason);
void mon_main(void);                    // from start.S
void gic_tick_start(void);
void timer_arm(void);
int mon_wfi_wake(uint32_t pc, uint32_t cpsr);    // serve core 1's interrupt in a guest WFI
void irq_sync(uint32_t pc, uint32_t cpsr);
uint32_t trap_irq_c(struct frame *f);   // from vectors.S

// io.c
uint32_t io_value(uint32_t pa);
void io_reset(void);
uint32_t io_access(uint32_t pa, unsigned size, int write, uint32_t v);

// boot.c
void __attribute__((noreturn)) guest_boot(void);
// from vectors.S
uint32_t trap_smc_c(struct frame *f);
uint32_t trap_dabt_c(struct frame *f);
uint32_t trap_pabt_c(struct frame *f);
uint32_t trap_und_c(struct frame *f);
void trap_fiq_c(uint32_t lr, uint32_t spsr) __attribute__((noreturn));

// java.c, java_audio.c
void jfix_range(uint32_t va, uint32_t len);     // Java VM fixes over an I-cache sync
void jfix_all(void);
void guest_fix_tick(void);              // firmware fixes checked every monitor tick
// keyboard.c
int guest_keyboard_pending(void);
int guest_power_key(int down);

#include "limit.h"

#endif
