// SPDX-License-Identifier: GPL-3.0-or-later
// Undefined instructions: what the ARM926 has and the A9 does not.
#include "guest.h"
#include "armcond.h"
#include "ldst.h"

// The A9 takes an ARM LDM with writeback and the base in its list (S=0, base not pc) as UNDEFINED; the ARM926
// runs it. Compiled S60 code pops that way ('ldmia sp!, {r4-r12, sp, lr}'). Emulate it: the base ends at its
// writeback value, the sp the matching push started from. 1 if it was one.
//
// Native code can run such a pop tens of thousands of times a second around a call ('push {r4-r12, sp, lr};
// ...; bl; pop {r4-r12, sp, lr}'). When the matching push sits a few words before, with only arithmetic and
// calls in between, every frame the pop meets is that push's, made natively by the A9. If the frame's sp slot
// holds the pop's writeback value (the A9 storing the sp it started from), loading sp from the frame is the
// same as the writeback: the pop alone loses its writeback bit, 'ldmia sp, {list}', which the A9 runs. The push
// and its frame stay as they are, so frames already on a stack (another thread inside the call, recursion)
// still match.
// Anything else stays trapped and emulated.
static uint32_t g_uldm_n, g_uldm_patched, g_uldm_kept;

// the 'push {list}' (STMDB sp!, same list) a pop at pc pairs with: up to 16 words before it, across data
// processing and multiplies that neither read nor write sp or pc, and BLs (the callee balances the stack)
static uint32_t uldm_push(uint32_t pc, uint32_t insn)
{
    uint32_t push = 0xE92D0000u | (insn & 0xFFFFu), k, w, a;
    int ok;

    if ((insn & 0xFFFF0000u) != 0xE8BD0000u || !(insn >> 13 & 1u) || (insn >> 15 & 1u))
        return 0;
    for (k = 1; k <= 16u; k++) {
        a = pc - 4u * k;
        w = guest_fetch(a, 0, &ok);
        if (!ok)
            return 0;
        if (w == push)
            return a;
        if ((w >> 24) == 0xEBu)
            continue;
        if ((w >> 28) == 0xEu && (w >> 26 & 3u) == 0u && (w >> 12 & 15u) != 13u && (w >> 12 & 15u) != 15u &&
            (w >> 16 & 15u) != 13u && (w >> 16 & 15u) != 15u)
            continue;
        return 0;
    }
    return 0;
}

// the word in the frame at sp that the pop loads into sp, read before the pop runs; 0 if not plain RAM
static int uldm_sp_slot(uint32_t insn, uint32_t mode, uint32_t *slot)
{
    uint32_t sp = gr_get(mode, 13u), va = sp + 4u * (uint32_t)__builtin_popcount(insn & 0x1FFFu), h;
    struct gw w;

    if ((va & 3u) || gwalk(va, 0, mode == MODE_USR, &w) || (h = gpa_host(w.pa)) == G_NONE)
        return 0;
    *slot = *(volatile uint32_t *)MON_VA_OF(h);
    return 1;
}

// after the pop ran: slot is what its frame held for sp, wb the sp it left
static void uldm_patch(uint32_t pc, uint32_t insn, uint32_t slot, uint32_t wb)
{
    uint32_t ppc = uldm_push(pc, insn), hpop;

    if (!ppc)
        return;
    if (slot != wb) {
        g_uldm_kept++;
        if (g_uldm_kept <= 4u || !(g_uldm_kept & (g_uldm_kept - 1u)))
            mlog("und ldm at %08x: its frame holds sp %08x, not %08x: kept emulated (#%u)", pc, slot, wb,
                 g_uldm_kept);
        return;
    }
    hpop = code_host(pc);
    if (hpop == G_NONE)
        return;
    code_write(hpop, insn & ~(1u << 21));
    icache_drop();
    g_uldm_patched++;
    if (g_uldm_patched <= 16u || !(g_uldm_patched & (g_uldm_patched - 1u)))
        mlog("und ldm at %08x (push at %08x): sp now loaded from the frame, no writeback (#%u)", pc, ppc,
             g_uldm_patched);
}

static int und_ldm(struct frame *f, uint32_t pc, uint32_t insn, uint32_t *ret)
{
    struct ldst_ops ops = { 0, (int)(g_cp.control >> 1 & 1u), ld_get, ld_set, ld_mem };
    struct ldst_result res;
    uint32_t rn = insn >> 16 & 15u;

    if ((insn >> 28) == 15u || (insn & 0x0E700000u) != 0x08300000u || rn == 15u || !(insn >> rn & 1u))
        return 0;
    g_uldm_n++;
    if (g_uldm_n <= 4u || !(g_uldm_n & (g_uldm_n - 1u)))
        mlog("und ldm #%u at %08x: %08x run as on the ARM926", g_uldm_n, pc, insn);
    if (!arm_cond(insn >> 28, f->spsr, 1)) {
        f->lr = pc + 4u;
        *ret = 0;
        return 1;
    }
    g_epc = pc;
    uint32_t slot = 0;
    int have_slot = rn == 13u && uldm_sp_slot(insn, f->spsr & PSR_MODE, &slot);
    ldst_uldm(insn, pc, f->spsr, &ops, &res);
    switch (res.status) {
    case LDST_DONE:
        if (have_slot)
            uldm_patch(pc, insn, slot, gr_get(f->spsr & PSR_MODE, 13u));
        f->spsr = (f->spsr & ~PSR_T) | (res.thumb ? PSR_T : 0u);
        f->lr = res.next_pc;
        *ret = 0;
        return 1;
    default:
        // a fault (registers untouched): forwarded as the UNDEFINED it was
        return 0;
    }
}

// The guest ran into unfilled memory at pc, so perhaps through the whole page before it: that page's first and
// last words as the data side sees them, and its guest and shadow entries. Whole code there means the
// instruction fetch saw something else; zeros mean nothing was written.
static void und_page_before(uint32_t pc)
{
    uint32_t va = (pc & ~0xFFFu) - 0x1000u, e = g_tt[va >> 20], sh = e, v[8], k;
    struct gw w;
    uint32_t fsr = gwalk(va, 0, 0, &w);
    int ok = 1;

    if ((e & 3u) == 1u)
        sh = ((volatile uint32_t *)MON_VA_OF(e & 0xFFFFFC00u))[va >> 12 & 0xFFu];
    for (k = 0; k < 4u; k++) {
        v[k] = gva_rd32(va + 4u * k, &ok);
        v[4u + k] = gva_rd32(va + 0xFF0u + 4u * k, &ok);
    }
    mlog("und   page before %08x: %08x %08x %08x %08x .. %08x %08x %08x %08x%s; fsr %x l2 %08x shadow %08x %08x", va,
         v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], ok ? "" : " (unmapped)", fsr, w.l2, e, sh);
}

static uint32_t g_und_n;

static uint32_t trap_und(struct frame *f)
{
    int thumb = (f->spsr & PSR_T) != 0, ok;
    uint32_t pc = f->lr - (thumb ? 2u : 4u), w, r;

    g_f = f;
    g_trap_mode = MODE_UND;
    if (!thumb) {
        w = guest_fetch(pc, 0, &ok);
        if (ok && und_ldm(f, pc, w, &r))
            return r;
        if (ok && smc_ours(pc, w)) {
            smc_unpatch(pc);        // an SMC site run in User mode
            f->lr = pc;
            return 0;
        }
    }

    // the guest's own undefined instruction handler; the first ones and then every 4096th are logged
    g_und_n++;
    if (g_und_n <= 32u || !(g_und_n & 0xFFFu)) {
        w = guest_fetch(pc, thumb, &ok);
        mlog("und #%u at %08x %s %08x%s cpsr %08x", g_und_n, pc, thumb ? "T" : "A", w, ok ? "" : " (no fetch)",
             f->spsr);
        if (w == 0xFFFFFFFFu || !ok) {  // ran into unfilled memory: the registers show where the jump came from
            und_page_before(pc);
            mlog("und   r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x r7 %08x r12 %08x sp %08x lr %08x",
                 f->r[0], f->r[1], f->r[2], f->r[3], f->r[4], f->r[5], f->r[6], f->r[7], f->r[12],
                 gr_get(f->spsr & PSR_MODE, 13),
                 (f->spsr & PSR_MODE) == MODE_UND ? 0u : gr_get(f->spsr & PSR_MODE, 14));  // lr_und: this trap's
        }
    }
    return 1;
}

uint32_t trap_und_c(struct frame *f)
{
    uint32_t i0 = pf_i0(), started = pf_t0(), result = trap_und(f);
    pf_add(PF_UND, started);
    pf_iadd(i0);
    return result;
}
