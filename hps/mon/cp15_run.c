// SPDX-License-Identifier: GPL-3.0-or-later
// Carrying out the guest's CP15 operations: MMU, TLB and cache upkeep, control registers, idling.
#include "guest.h"
#include "dev.h"

// the kernel's thread switch: its two writes of the DACR
enum { SWITCH_DACR_A = 0x50010F50, SWITCH_DACR_B = 0x50013CC8 };

static uint32_t g_gdacr_old;        // the DACR the shadow entries were made under
static uint32_t g_flush_pc, g_flush_seq;
uint32_t g_fl_total, g_fl_real;     // whole TLB flushes, and those that checked the tables

// A guest clean / invalidate of one D-cache line by MVA: clean it (never discard: memory is coherent here) through
// the monitor's alias, as the guest's VA may not be in the shadow table. Code the guest wrote and cleans this way
// (SecPdd's trampoline, run with the MMU off) must reach memory: the A9's instruction fetch does not see L1 D.
static void clean_line(uint32_t va)
{
    struct gw w;
    uint32_t host;

    if (gwalk(va, 0, 0, &w))
        return;
    host = gpa_host(w.pa);
    if (host == G_NONE)
        return;
    dsb();
    line_clean(MON_VA_OF(host));
    dsb();
}

static uint32_t g_cpk_n[24], g_cpk_t[24];               // each CP15 action kind: count and time
static uint32_t g_imball_n, g_imball_t, g_imball_scans;
static uint32_t g_imblog;                               // ranges still to log (guest_imb_log)
static uint32_t g_site_n[256], g_site_pc[256];          // traps of each CP15 patch

// every 5 s while profiling: the busiest CP15 instructions and the cost of each kind
void guest_cp15_stats(void)
{
    uint32_t k, j, best, bi;

    for (j = 0; j < 12u; j++) {
        best = 0;
        bi = 0;
        for (k = 0; k < 256u; k++)
            if (g_site_n[k] > best) {
                best = g_site_n[k];
                bi = k;
            }
        if (!best)
            break;
        mlog("prof   cp15 site %08x: %u", g_site_pc[bi], best);
        g_site_n[bi] = 0;
    }
    memset(g_site_n, 0, sizeof g_site_n);
    for (k = 0; k < 24u; k++)
        if (g_cpk_n[k])
            mlog("prof   cp15 kind %u: %u, %u us per 5 s", k, g_cpk_n[k], g_cpk_t[k] / GT_PER_US);
    memset(g_cpk_n, 0, sizeof g_cpk_n);
    memset(g_cpk_t, 0, sizeof g_cpk_t);
}

// EKA1 flushes the I-TLB and the D-TLB with two instructions ('mcrne c8, c5, 0; tst; mcrne c8, c6,
// 0' at every process switch). The second has nothing to check when no trap came in between and the
// instructions between them cannot store (a page-table write in a Manager domain does not trap)
static void flush_tlb(uint32_t pc)
{
    uint32_t t0 = pf_t0(), seq = 0, i, d = pc - g_flush_pc, mid;

    for (i = 0; i < N70T_N; i++)
        seq += ST->traps[i];
    g_fl_total++;
    if (seq == g_flush_seq + 1u && (d == 4u || (d == 8u && guest_insn(pc - 4u, &mid) &&
                                                 (mid & 0x0C000000u) == 0 &&
                                                 (mid & 0x0E000090u) != 0x00000090u))) {
        g_st_flskip++;
    } else {
        g_fl_real++;
        shadow_revalidate();
    }
    g_flush_pc = pc;
    g_flush_seq = seq;
    pf_add(PF_DROP, t0);
}

// the whole instruction cache is invalidated: perhaps a freshly loaded image with code to patch
static void sync_all(uint32_t pc)
{
    g_imball_n++;
    if (g_imblog) {
        uint32_t u[2];

        g_imblog--;
        guest_user_sample(u, 0);
        mlog("imb all at %08x lr %08x sp %08x", pc, u[0], u[1]);
    }
    if (jfix_image_sync()) {
        uint32_t t = gt_lo();

        g_imball_scans++;
        jfix_all();
        g_imball_t += gt_lo() - t;
    }
    dcache_clean_all();
    icache_drop();
}

// Idle: sleep until the guest has an interrupt (an ARM926 WFI wakes on a pending IRQ or FIQ even
// with CPSR I set). Core 1's own interrupts on the way (the monitor tick, every 100 us under the
// speed limit) are served here without ending the wait, so the phone's idle code never sees a
// wake with nothing pending.
static void idle(uint32_t pc)
{
    uint32_t w0, s0;

    ST->traps[N70T_WFI]++;
    dev_advance();
    if (ic_irq())
        return;
    w0 = dev_tr_t();
    s0 = gt_lo();
    g_guest_idle = 1u;
    g_pf_sleep_from = s0 ? s0 : 1u;
    do {
        timer_arm();
        dsb();
        __asm__ volatile("wfi");
    } while (!mon_wfi_wake(pc, g_f->spsr));
    g_guest_idle = 0;
    g_pf_sleep_from = 0;
    pf_sleep(s0);
    if (g_prof == PROF_FRAME)
        g_frame_idle += gt_lo() - s0;
    TRACE("tr %u wfi %u", w0, dev_tr_t() - w0);     // the dispatch after it names the wake source
    swt_wfi(gt_lo() - s0);
}

static void cp15_action(uint32_t k, uint32_t a, uint32_t pc)
{
    switch (k) {
    case CP15_ACT_MMU_MODE:
        logt("guest MMU %s at %08x (ttbr %08x dacr %08x)", a ? "on" : "off", pc, g_cp.ttbr, g_cp.dacr);
        shadow_drop_all();
        // SecPdd copies code and runs it with the MMU off (0x5993xxxx, at PA 0x100FExxx): on the ARM926 its
        // writes reach memory uncached or by its own cleans, so make everything the guest wrote fetchable
        // (rare: boot and SecPdd's calls)
        dcache_clean_all();
        icache_drop();
        real_dacr();
        break;
    case CP15_ACT_SET_DACR:
        // entries in the guest's domains follow the real DACR; only the fallback domain's were made from
        // its old mode
        if ((g_cp.dacr ^ g_gdacr_old) >> (2u * MON_DOMAIN) & 3u)
            shadow_drop_all();
        g_gdacr_old = g_cp.dacr;
        pt_dacr(g_cp.dacr);
        real_dacr();
        break;
    case CP15_ACT_SHADOW_RESET:
        shadow_drop_all();
        break;
    case CP15_ACT_SHADOW_DROP_ALL:
        flush_tlb(pc);
        break;
    case CP15_ACT_SHADOW_DROP_MVA:
        shadow_drop_mva(a);
        break;
    case CP15_ACT_VECTOR_BASE:
        set_vectors(a);
        break;
    case CP15_ACT_CLEAN_INV_D_ALL:
    case CP15_ACT_CLEAN_D_SW:
    case CP15_ACT_CLEAN_INV_D_SW:
        // the A9's caches are physical and every device model runs on this core, so data needs no cleaning. Code
        // does: after this the ARM926 may run what it wrote, with an I-cache invalidate only if it had fetched
        // there before. (Written through a non-cacheable guest mapping, code needs no clean: shadow_fill's W^X
        // flip)
        dcache_clean_all();
        break;
    case CP15_ACT_IMB_MVA:
        // one I-cache line (Symbian's IMB_Range loops over every line, after cleaning each D line): clean
        // that D line again and invalidate the whole I-cache, which costs far less than cleaning all of D
        // for each line
        if (!(a & 0xFC0u))
            jfix_range(a, 4u);              // once per page, at its first line
        clean_line(a);
        icache_drop();
        break;
    case CP15_ACT_IMB_ALL:
        sync_all(pc);
        break;
    case CP15_ACT_DRAIN:
        dsb();
        break;
    case CP15_ACT_WFI:
        idle(pc);
        break;
    case CP15_ACT_CLEAN_D_MVA:
    case CP15_ACT_INV_D_MVA:
    case CP15_ACT_CLEAN_INV_D_MVA:
        clean_line(a);
        break;
    case CP15_ACT_NOP:
        break;
    default:
        gfatal(N70_FK_CP15, k, a);
    }
}

static void cp15_apply(const struct cp15_result *r, uint32_t pc)
{
    uint32_t i, k, t0;

    for (i = 0; i < r->nact; i++) {
        k = r->act[i].kind;
        t0 = pf_t0();
        cp15_action(k, r->act[i].arg, pc);
        if (g_prof && k < 24u) {
            g_cpk_n[k]++;
            g_cpk_t[k] += gt_lo() - t0;
        }
    }
    publish_mmu();
}

// the instructions looked for
#define MOVPC_BIC       0xE3CEF003u     // bic pc, lr, #3: what boot.c makes of 'mov pc, lr'
#define RANGE_CLEAN     0x2E070F3Au     // mcrcs p15, 0, r0, c7, c10, 1
#define RANGE_IMB       0x2E070F35u     // mcrcs p15, 0, r0, c7, c5, 1
#define MCR_DACR        0xEE030F10u     // mcr p15, 0, r0, c3, c0, 0

// EKA1's whole-D-cache loops (ekern 0x50011C80 clean+invalidate, 0x50012C44 clean), one set/way op per line:
//   mcr p15,0,r1,c7,c14|c10,2 ; add r1,r1,r0 ; tst r1,r3 ; beq . ; bic r1,r1,r3 ; adds r1,r1,r2 ; blo . ; mov pc,lr
// On the A9 the guest and the device models share core 1's coherent caches (the monitor cleans video memory
// itself), so set/way maintenance has nothing to do: finish the loop in one trap, as it ends (r1 = 0, Z and C).
static const uint32_t g_setway_loop[6] = { 0xE0811000u, 0xE1110003u, 0x0AFFFFFBu, 0xE1C11003u, 0xE0911002u,
                                           0x3AFFFFF8u };

// EKA1's range loops (ekern 0x50012C8C D clean, 0x50012CD0 I invalidate; IMB_Range runs both, up to 32 KB),
// one MVA op per line:
//   subs r1,r1,r2 ; mcrcs p15,0,r0,c7,c10|c5,1 ; addcs r0,r0,r2 ; bhi . ; mov pc,lr
// On the first trap, clean the D lines of the rest of the range (code the guest
// wrote must reach memory for the I-side) and invalidate the I-cache once; continue at 'mov pc,lr' with r0, r1
// and the flags as the loop leaves them. The 'mov pc,lr' is 'bic pc,lr,#3' by the time the guest runs (the mov-pc
// patch), so both forms are matched. A 32 KB IMB_Range (the Java VM's JIT) is then one trap, not ~2000.
static const uint32_t g_range_loop[3] = { 0x20800002u, 0x8AFFFFFBu, 0xE1A0F00Eu };

static int range_loop(uint32_t pc, uint32_t orig, uint32_t gm)
{
    uint32_t k, r0, r1, r2, old, nzcv = PSR_C, page = 1u, base = G_NONE;
    struct gw w;
    int ok;

    if ((orig != RANGE_CLEAN && orig != RANGE_IMB) || !(g_f->spsr & PSR_C))
        return 0;
    if (guest_fetch(pc - 4u, 0, &ok) != 0xE0511002u || !ok)
        return 0;
    for (k = 0; k < 3u; k++) {
        uint32_t i = guest_fetch(pc + 4u + 4u * k, 0, &ok);
        if (!ok || (i != g_range_loop[k] && !(k == 2u && i == MOVPC_BIC)))
            return 0;
    }
    r0 = gr_get(gm, 0);
    r1 = gr_get(gm, 1);
    r2 = gr_get(gm, 2);
    if (g_imblog && orig == RANGE_IMB) {
        uint32_t u[2];
        g_imblog--;
        guest_user_sample(u, 0);
        mlog("imb %08x +%x lr %08x sp %08x", r0, r1 + r2, u[0], u[1]);
    }
    if ((r2 != 16u && r2 != 32u && r2 != 64u) || r1 > 0x10000u)
        return 0;                   // not the kernel's ranges: one trap per line
    if (orig == RANGE_IMB) {
        if (g_prof == PROF_FRAME) {
            g_frame_syncs++;
            g_frame_sync_bytes += r1 + r2;
        }
        jfix_range(r0, r1 + r2);    // before the D clean: a rewrite reaches memory with it
    }
    dsb();
    for (;;) {
        r0 += r2;                   // addcs
        if (!r1) {                  // bhi not taken (Z)
            nzcv = PSR_Z | PSR_C;
            break;
        }
        old = r1;                   // subs r1, r1, r2
        r1 = old - r2;
        nzcv = (r1 >> 31) << 31 | (r1 ? 0u : 1u) << 30 | (old >= r2 ? 1u : 0u) << 29 |
               (((old ^ r2) & (old ^ r1)) >> 31) << 28;
        if (old < r2)
            break;                  // mcrcs not taken, bhi not taken
        if ((r0 & ~0xFFFu) != page) {
            page = r0 & ~0xFFFu;
            base = gwalk(r0, 0, 0, &w) ? G_NONE : gpa_host(w.pa & ~0xFFFu);
        }
        if (base != G_NONE)
            line_clean(MON_VA_OF(base + (r0 & 0xFFFu)));
    }
    dsb();
    if (orig == RANGE_IMB)
        icache_drop();
    gr_set(gm, 0, r0);
    gr_set(gm, 1, r1);
    g_f->spsr = (g_f->spsr & ~PSR_FLAGS) | nzcv;
    g_st_range++;
    return 1;
}

// N70CMD_IMBLOG (diagnostics): log the next n I-side ranges ("imb VA +LEN lr LR sp SP"): the Java VM's JIT
// installs each compiled method this way. Set the high bit for a report.
void guest_imb_log(uint32_t n)
{
    if (n >> 31) {
        mlog("imb: %u whole cache syncs, %u RAM searches for loaded images in %u us; java patches by range sync %u, "
             "by search %u", g_imball_n, g_imball_scans, g_imball_t / GT_PER_US, g_jfix_hits[0], g_jfix_hits[1]);
        return;
    }
    g_imblog = n;
    mlog("imb: logging the next %u I-cache ranges", n);
}

static int setway_loop(uint32_t pc, uint32_t orig)
{
    uint32_t k;
    int ok;

    if ((orig & 0xFFFFFFF0u) != 0xEE071F50u || ((orig & 0xFu) != 0xEu && (orig & 0xFu) != 0xAu))
        return 0;
    for (k = 0; k < 6u; k++)
        if (guest_fetch(pc + 4u + 4u * k, 0, &ok) != g_setway_loop[k] || !ok)
            return 0;
    return 1;
}

// MMU on: the ARM926 still fetches the next instructions physically, and the code relies on it for one branch
// ('add pc, pc, rN', 'mov pc, rN', 'add pc, lr, rN', 'sub pc, rN, rM', after nops), as in SecPdd's secure-ROM
// trampoline. Emulate that branch from the physical pc; G_NONE if the next instructions are not of that kind.
static uint32_t mmu_on_branch(uint32_t pa_pc, uint32_t gm)
{
    uint32_t k, a, i, op, rn, rm, vn, vm;
    const uint32_t *p;

    for (k = 1; k <= 4u; k++) {
        a = pa_pc + 4u * k;
        if (gpa_host(a) == G_NONE)
            return G_NONE;
        p = (const uint32_t *)MON_VA_OF(gpa_host(a));
        i = *p;
        if (i == 0xE1A00000u)                       // mov r0, r0
            continue;
        // AL data processing, register operand without shift, S clear, Rd = pc
        if ((i & 0xFE10FFF0u) != 0xE000F000u)
            return G_NONE;
        op = i >> 21 & 15u;
        rn = i >> 16 & 15u;
        rm = i & 15u;
        vn = rn == 15u ? a + 8u : gr_get(gm, rn);
        vm = rm == 15u ? a + 8u : gr_get(gm, rm);
        switch (op) {
        case 0x4: return vn + vm;                  // add
        case 0x2: return vn - vm;                  // sub
        case 0xD: return vm;                       // mov
        default: return G_NONE;
        }
    }
    return G_NONE;
}

// the BKPT word at pc: the guest's next pc, or G_NONE if it is not a CP15 patch's
uint32_t cp15_trap(uint32_t pc, uint32_t word)
{
    uint32_t idx, orig, gm = g_f->spsr & PSR_MODE, rd, rdv, was_on, was_off_ok;
    struct cp15_result r;
    struct gw w;

    // in User mode a BKPT is only a program's own breakpoint: CP15 is the kernel's
    idx = bkpt_no(word);
    if (idx >= g_npatch || gm == MODE_USR)
        return G_NONE;
    orig = g_patch[idx].orig;
    if (g_trap_mode == MODE_ABT)
        smc_patch(pc, gm);      // before it runs: it may switch the MMU
    if (g_prof && idx < 256u) {
        g_site_n[idx]++;
        g_site_pc[idx] = pc;
    }
    if (g_swt_left && (pc == SWITCH_DACR_A || pc == SWITCH_DACR_B))
        swt_rec(pc);
    rd = orig >> 12 & 15u;
    rdv = rd == 15u ? pc + 8u : gr_get(gm, rd);
    // 'mcr p15, 0, Rd, c3, c0, 0': every thread switch writes the DACR twice, nearly always with the value it
    // has. That changes nothing: the watched pages in its Manager domains were marked when the value came into
    // force or when they were noted (pt_dacr, pt_note). Only the process switch window needs each write.
    if ((orig & 0xFFFF0FFFu) == MCR_DACR && (g_cp.control & 1u)) {
        ST->traps[N70T_CP15]++;
        if (rdv != g_cp.dacr || g_sw_open || pc == SW_OPEN) {
            r.nact = 1;
            r.act[0].kind = CP15_ACT_SET_DACR;
            r.act[0].arg = 0;
            g_cp.dacr = rdv;
            cp15_apply(&r, pc);
        }
        return pc + 4u;
    }
    // MMU off: the ARM926 runs the next instructions from its prefetch (typically 'nop; mov pc, rPhys'), so
    // continue at the physical address the next pc had
    was_on = g_cp.control & 1u;
    was_off_ok = was_on;                    // 0: MMU off now, pc is physical
    uint32_t tw = pf_t0();
    if (was_on && gwalk(pc + 4u, 0, 0, &w) != 0)
        was_on = 0;
    sub_add(PS_CP15_WALK, tw);
    tw = pf_t0();
    r = cp15_exec(&g_cp, orig, rdv, g_f->spsr & PSR_FLAGS);
    ST->traps[N70T_CP15]++;
    cp15_apply(&r, pc);
    sub_add(PS_CP15_APPLY, tw);
    tw = pf_t0();
    if (r.kind == CP15_RES_RD)
        gr_set(gm, rd, r.value);
    else if (r.kind == CP15_RES_FLAGS)
        g_f->spsr = (g_f->spsr & ~PSR_FLAGS) | r.value;
    if (setway_loop(pc, orig)) {
        gr_set(gm, 1, 0);
        g_f->spsr = (g_f->spsr & ~PSR_FLAGS) | PSR_Z | PSR_C;
        return pc + 0x1Cu;
    }
    if (range_loop(pc, orig, gm))
        return pc + 12u;
    sub_add(PS_CP15_LOOPS, tw);
    if (was_on && !(g_cp.control & 1u)) {
        logt("guest MMU off at %08x: continues at pa %08x", pc, w.pa);
        return w.pa;
    }
    if (!was_off_ok && (g_cp.control & 1u)) {
        uint32_t np = mmu_on_branch(pc, gm);
        if (np != G_NONE) {
            logt("guest MMU on at pa %08x: branch to %08x", pc, np);
            return np;
        }
    }
    return pc + 4u;
}

void cp15_init(void)
{
    cp15_reset(&g_cp);
    g_gdacr_old = g_cp.dacr;
    real_dacr();
}
