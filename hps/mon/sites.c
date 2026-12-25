// SPDX-License-Identifier: GPL-3.0-or-later
// I/O and CP15 instructions replaced by SMC, and the fast way to the FPGA's registers.
#include "guest.h"
#include "dev.h"

// I/O instructions trapped by SMC. An I/O access is a data abort, which overwrites the guest's lr_abt and
// spsr_abt: the guest's own abort handling runs in Abort mode and calls EKA1's I/O helpers there ('ldrh r0, [r0];
// mov pc, lr' at 5000b800), which would then return to the wrong place. So an ARM instruction in core.rom that made
// an I/O access from a privileged mode becomes an SMC with its condition (Monitor mode, banked registers the guest
// never uses; vectors.S smc_stub), emulated from then on from a table by the instruction's guest PA (the bootstrap
// runs the same words at their PA before the MMU is on). Only core.rom: read-only to the guest, never copied or
// reused as data. SMC is undefined in User mode: trap_und_c puts the original back there.
// The CP15 instructions (a BKPT from guest_boot, a prefetch abort) change over the same way at their first trap:
// their table entry is that BKPT.
#define SMC 0x01600070u                 // smc #0, without its condition
#define SMC_N 1024u
static uint32_t g_smc_pc[SMC_N], g_smc_orig[SMC_N], g_smc_n;     // g_smc_pc: guest PA

// the guest PA of an instruction at pc (G_NONE if unmapped)
static uint32_t smc_pa(uint32_t pc)
{
    struct gw w;

    return gwalk(pc, 0, 0, &w) ? G_NONE : w.pa;
}

static uint32_t smc_slot(uint32_t pc)
{
    uint32_t i, k;

    if (pc == G_NONE)
        return SMC_N;
    i = HASH_MULTIPLY(pc >> 2) >> 22;
    for (k = 0; k < SMC_N; k++, i = (i + 1u) & (SMC_N - 1u))
        if (g_smc_pc[i] == pc || !g_smc_pc[i])
            return i;
    return SMC_N;
}

void smc_patch(uint32_t pc, uint32_t gm)
{
    struct gw w;
    uint32_t h, i, insn;
    int ok = 1;

    if (gm == MODE_USR || g_smc_n >= SMC_N * 3u / 4u || gwalk(pc, 0, 0, &w))
        return;
    if (w.pa < PL_ROM_GPA || w.pa >= PL_ROM_GPA + 0x01000000u || (h = gpa_host(w.pa)) == G_NONE)
        return;
    insn = guest_fetch(pc, 0, &ok);
    if (!ok || insn >> 28 == 0xFu || (insn & 0x0FFFFFF0u) == SMC)
        return;
    i = smc_slot(w.pa);
    if (i >= SMC_N || g_smc_pc[i])
        return;
    g_smc_pc[i] = w.pa;
    g_smc_orig[i] = insn;
    g_smc_n++;
    code_write(h, (insn & 0xF0000000u) | SMC);
    icache_drop();
    if (g_smc_n <= 8u || !(g_smc_n & (g_smc_n - 1u)))
        logt("instruction at %08x (pa %08x, %08x) traps by SMC (%u sites)", pc, w.pa, insn, g_smc_n);
}

void smc_unpatch(uint32_t pc)
{
    uint32_t pa = smc_pa(pc), i = smc_slot(pa), h = code_host(pc);

    if (i >= SMC_N || g_smc_pc[i] != pa || h == G_NONE)
        gfatal(N70_FK_EMUL, pc, 0x5AC0);
    code_write(h, g_smc_orig[i]);   // the slot stays taken (open addressing): never patched again
    g_smc_orig[i] = 0;
    icache_drop();
    mlog("instruction at %08x: SMC taken back", pc);
}

// EKA1's register accessors ('ldr r0, [r0]; mov pc, lr' and friends in ekern) are shared by every driver, so
// once one emulated device used one it traps by SMC for all of them, the FPGA's pages (NAND controller,
// timers) included. An always-executed immediate-offset LDR/STR/LDRB/STRB/LDRH/STRH without writeback whose
// target is such a page is done here directly, without the device models' path. 1 if done.
uint32_t g_smc_fast;
static int smc_fpga_fast(uint32_t pc, uint32_t insn)
{
    uint32_t gm = g_f->spsr & PSR_MODE, rn = insn >> 16 & 15u, rd = insn >> 12 & 15u, off, va;
    unsigned size;
    int load = (int)(insn >> 20 & 1u);
    struct gw w;

    if (insn >> 28 != 0xEu || rn == 15u || rd == 15u)
        return 0;
    if ((insn & 0x0F200000u) == 0x05000000u) {         // LDR/STR{B} immediate, P=1 W=0
        off = insn & 0xFFFu;
        size = insn & 0x00400000u ? 1u : 4u;
    } else if ((insn & 0x0F6000F0u) == 0x014000B0u) {  // LDRH/STRH immediate, P=1 W=0
        off = (insn >> 4 & 0xF0u) | (insn & 0xFu);
        size = 2u;
    } else {
        return 0;
    }
    va = gr_get(gm, rn);
    va = insn & 0x00800000u ? va + off : va - off;
    if (va & (size - 1u))
        return 0;
    if (gwalk(va, !load, gm == MODE_USR, &w) || !core_page(w.pa))
        return 0;
    if (load)
        gr_set(gm, rd, core_read(w.pa, size));
    else
        core_write(w.pa, size, size == 4u ? gr_get(gm, rd) : gr_get(gm, rd) & (size == 2u ? 0xFFFFu : 0xFFu));
    g_f->lr = pc + 4u;
    g_smc_fast++;
    return 1;
}

uint32_t trap_smc_c(struct frame *f)
{
    uint32_t i0 = pf_i0(), t0 = pf_t0(), pc = f->lr - 4u, pa, i, r, next;

    g_f = f;
    g_trap_mode = MODE_MON;     // none of the guest's banked registers is in the frame
    ST->guest_pc = pc;
    ST->guest_cpsr = f->spsr;
    pa = smc_pa(pc);
    i = smc_slot(pa);
    if (i >= SMC_N || g_smc_pc[i] != pa || !g_smc_orig[i])
        gfatal(N70_FK_EMUL, pc, 0x5AC1);
    next = cp15_trap(pc, g_smc_orig[i]);
    if (next != G_NONE) {
        f->lr = next;
        irq_sync(pc, f->spsr);
        pf_add(PF_PCP15, t0);
        if (g_prof == PROF_FRAME)
            frame_profile_finish();
        pf_iadd(i0);
        return 0;
    }
    r = smc_fpga_fast(pc, g_smc_orig[i]) ? 0 : emulate_insn(pc, 0, g_smc_orig[i], 1);
    irq_sync(pc, f->spsr);
    pf_add(PF_DIO, t0);
    pf_iadd(i0);
    return r;
}

// pc holds an SMC this file put there
int smc_ours(uint32_t pc, uint32_t insn)
{
    uint32_t pa, i;

    if ((insn & 0x0FFFFFF0u) != SMC)
        return 0;
    pa = smc_pa(pc);
    i = smc_slot(pa);
    return i < SMC_N && g_smc_pc[i] == pa;
}
