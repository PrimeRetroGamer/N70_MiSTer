// SPDX-License-Identifier: GPL-3.0-or-later
// The guest's side of the monitor: its traps (guest.c), shadow page tables (shadow.c), CP15 operations (cp15_run.c),
// SMC sites (sites.c), ROM changes (boot.c, patch.c, keyboard.c), Java VM changes (java.c, java_audio.c), secure ROM
// calls (secure.c), undefined instructions (undef.c) and diagnostics (svclog.c, swtrace.c, probe.c, watch.c).
#ifndef N70_GUEST_H
#define N70_GUEST_H

#include "mon.h"
#include "cp15.h"

#define G_NONE      0xFFFFFFFFu
#define SECURE_PAGE 0x00003000u             // OMAP HS secure ROM entry 0x3C00: stubbed
#define MODE_USR 0x10u
#define MODE_FIQ 0x11u
#define MODE_IRQ 0x12u
#define MODE_SVC 0x13u
#define MODE_MON 0x16u
#define MODE_ABT 0x17u
#define MODE_UND 0x1Bu
#define MODE_SYS 0x1Fu

#define ROM_VA 0x50000000u              // core.rom's first byte

// The breakpoints put into the phone's code. ARM: a CP15 patch's index, or one of
enum { BKPT_KEYBOARD = 0xFFFB, BKPT_PROBE = 0xFFFD, BKPT_FLASH = 0xFFFF };
// Thumb: java_audio.c's players (TBKPT_PLAYER + JAUD_*) and MIDI extras (TBKPT_EXTRA + 0..3), or one of
enum {
    TBKPT_PLAYER = 0xD0, TBKPT_CLOCK = 0xDE, TBKPT_KEYBOARD = 0xDF, TBKPT_SOURCE = 0xE8, TBKPT_REGISTER = 0xE9,
    TBKPT_EXTRA = 0xEA, TBKPT_FORMAT = 0xEE, TBKPT_FORMAT_RESULT = 0xEF, TBKPT_PROBE = 0xFD
};
#define BKPT(i)     (0xE1200070u | ((uint32_t)(i) >> 4 & 0xFFFu) << 8 | ((uint32_t)(i) & 0xFu))
#define TBKPT(id)   (0xBE00u | (uint32_t)(id))
static inline uint32_t bkpt_no(uint32_t insn)           // an ARM instruction's BKPT number, G_NONE: not a BKPT
{
    return (insn & 0xFFF000F0u) == BKPT(0) ? (insn >> 4 & 0xFFF0u) | (insn & 0xFu) : G_NONE;
}

// ---- guest.c
extern struct cp15_state g_cp;          // the guest's CP15
extern struct frame *g_f;               // frame of the trap being handled
extern uint32_t g_trap_mode;            // the monitor mode handling it (its banked sp/lr are not the guest's)
extern uint32_t g_epc;                  // pc of the instruction being emulated (for the I/O log)

// the host's address of guest physical memory, G_NONE: no memory there
static inline uint32_t gpa_host(uint32_t pa)
{
    if (pa < PL_NOR_SIZE)
        return (pa & ~0xFFFu) == SECURE_PAGE ? G_NONE : PL_NOR_BASE + pa;
    if (pa - PL_SDRAM_GPA < PL_SDRAM_SIZE)
        return PL_SDRAM_BASE + (pa - PL_SDRAM_GPA);
    if (pa - PL_SRAM_GPA < PL_SRAM_SIZE)
        return PL_SRAM_BASE + (pa - PL_SRAM_GPA);
    if (pa - PL_DSPMEM_GPA < PL_DSPMEM_SIZE)
        return PL_DSPMEM_BASE + (pa - PL_DSPMEM_GPA);
    return G_NONE;
}

static inline uint32_t gpa_rd32(uint32_t pa, int *ok)
{
    uint32_t h = gpa_host(pa);

    if (h == G_NONE) {
        *ok = 0;
        return 0;
    }
    return *(volatile uint32_t *)MON_VA_OF(h);
}

uint32_t gr_get(uint32_t mode, unsigned n);             // the guest's registers, by mode
void gr_set(uint32_t mode, unsigned n, uint32_t v);
uint32_t ld_get(void *c, unsigned mode, unsigned n);    // the same and guest memory, for ldst.c
void ld_set(void *c, unsigned mode, unsigned n, uint32_t v);
uint32_t ld_mem(void *c, uint32_t va, unsigned size, int write, int user, uint32_t *data);
uint32_t guest_fetch(uint32_t pc, int thumb, int *ok);
int guest_insn(uint32_t va, uint32_t *insn);
uint32_t gva_rd32(uint32_t va, int *ok);
uint32_t code_host(uint32_t pc);
void code_write(uint32_t host, uint32_t insn);
void __attribute__((noreturn)) gfatal(uint32_t kind, uint32_t a, uint32_t b);
void set_vectors(uint32_t base);
void publish_mmu(void);
uint32_t emulate_insn(uint32_t pc, int thumb, uint32_t insn, int smc);

// ---- vectors.S
void bank_get(uint32_t mode, uint32_t *r8_r14);
void bank_put(uint32_t mode, const uint32_t *r8_r14);
uint32_t bank_spsr(uint32_t mode);
void __attribute__((noreturn)) guest_enter(uint32_t pc, uint32_t cpsr);

// ---- shadow.c
static volatile uint32_t *const g_tt = (volatile uint32_t *)MON_VA_OF(PL_TT_BASE);      // the A9's L1 table
#define SW_OPEN   0x50013D28u           // EKA1's process switch opens its Manager window here
extern int g_sw_open;                   // and has not closed it yet
extern uint32_t g_st_ft[4], g_st_flskip, g_st_range, g_st_nf, g_st_nf_slow;     // counters for guest_shadow_stats

// one translation through the guest's own page tables
struct gw {
    uint32_t pa;
    uint32_t ap;        // the AP of the accessed subpage
    uint32_t uniform;   // all subpages of the 4KB page share ap (sections always)
    uint32_t sect;      // 1MB section
    uint32_t dom;
    uint32_t dmode;     // DACR bits for dom: 0 none, 1 client, 3 manager
    uint32_t l1, l2;    // the guest's descriptors (l2 = l1 for a section)
    uint32_t cb;        // the guest's C and B bits (3: write-back)
};

// 0 = ok, else an ARMv5 FSR (domain << 4 | status)
uint32_t gwalk(uint32_t va, int write, int user, struct gw *w);
uint32_t gtrans(uint32_t va);
enum { F_OK = 0, F_IO = 1, F_FAULT = 2, F_EMUL = 3 };
// make va accessible natively, or say why not; *fsr gets the guest FSR for F_FAULT, *pa the guest PA for F_IO
int shadow_fill(uint32_t va, int write, int user, int exec, uint32_t *fsr, uint32_t *pa);
void shadow_fill_space(uint32_t nth);
void shadow_init(void);
void shadow_drop_all(void);
void shadow_drop_mva(uint32_t va);
void shadow_revalidate(void);
void shadow_written(uint32_t pa);
int pt_page(uint32_t pa);               // guest PA pa is in a watched page-table page
void pt_dacr(uint32_t dacr);
void real_dacr(void);
int in_window(uint32_t va);

// ---- cp15_run.c, secure.c, swtrace.c
void cp15_init(void);
uint32_t cp15_trap(uint32_t pc, uint32_t word);
void secure_rom_call(void);
extern uint32_t g_swt_left;             // switches still to record
void swt_wfi(uint32_t slept);
void swt_rec(uint32_t pc);

// ---- sites.c
void smc_patch(uint32_t pc, uint32_t gm);
void smc_unpatch(uint32_t pc);
int smc_ours(uint32_t pc, uint32_t insn);

// ---- boot.c, patch.c, keyboard.c
struct patch_entry { uint32_t off, orig; };
extern uint32_t g_npatch;               // the CP15 patches
extern const struct patch_entry *g_patch;
extern uint32_t g_nf_pc;                // the fast flash read's BKPT
extern int g_nf_ok;
uint32_t nand_fast(uint32_t pc);
void nand_fast_install(uint8_t *rom, uint32_t size);
void loader_prio_install(uint8_t *rom, uint32_t size);
void sysap_light_install(uint8_t *rom, uint32_t size);
#define KBD_DRAIN_VA     0x50008800u
#define KBD_WS_RAW       0x505D1FA4u
extern int g_kbd_installed;
void keyboard_install(uint8_t *rom);
uint32_t keyboard_pop(uint32_t *type);
uint32_t keyboard_ws(struct frame *f);

// ---- java.c, java_audio.c
int javaclock_hit(struct frame *f, uint32_t pc);
int jfix_image_sync(void);
extern uint32_t g_jfix_hits[2];
int jaud_hit(struct frame *f, uint32_t pc, uint32_t k);
int midi_source_hit(struct frame *f, uint32_t pc);
int midi_register_hit(struct frame *f, uint32_t pc);
int media_format_hit(struct frame *f, uint32_t pc, int call);
int midi_extra_hit(struct frame *f, uint32_t pc, uint32_t op);
void midi_reap(void);
void jaud_new_vm(void);
int jaud_scan(int start);
void jaud_page(uint32_t h);

// ---- svclog.c, probe.c, watch.c
void svc_log_vector(void);
extern uint32_t g_fn_on, g_fn_va;
uint32_t fn_hit(struct frame *f);
extern uint32_t g_wp_on;
void wp_set(int on);
uint32_t wp_hit(struct frame *f, uint32_t pc);

#endif
