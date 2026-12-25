// SPDX-License-Identifier: GPL-3.0-or-later
// The N70 guest on A9 core 1: it runs natively at PL1. The monitor
//  - replaces every CP15 instruction in the ROM with BKPT #index (patch list from tools/mkpatch.py) and
//    emulates the original on the prefetch abort (cp15.c);
//  - shadows the guest's ARMv5 page tables: the real table starts empty, each translation fault walks the
//    guest's tables and installs an equivalent ARMv7 entry in the guest's own domain, and the real DACR is the
//    guest's (with MON_DOMAIN forced Client), so a DACR write drops nothing; TLB and TTBR
//    changes drop entries;
//  - leaves I/O unmapped, so each access aborts and is emulated (ldst.c and io.c).
// Guest exceptions the monitor does not handle go to the guest's vectors through vectors.S.
#include "guest.h"
#include "dev.h"
#include "ldst.h"

extern uint32_t fwd_und, fwd_svc, fwd_pabt_t, fwd_dabt, fwd_irq;

struct cp15_state g_cp;
uint32_t g_hdacr = DACR_IDENT;              // vectors.S: the real DACR while the guest runs
struct frame *g_f;                          // frame of the trap being handled
uint32_t g_trap_mode;                       // the monitor mode handling it (its banked sp/lr are not the guest's)

// ---- guest physical memory

// the host PA of len contiguous bytes of guest RAM at guest PA pa (for the FPGA copy engine), 0 if not RAM
uint32_t guest_pa_host(uint32_t pa, uint32_t len)
{
    uint32_t h = gpa_host(pa);

    if (h == G_NONE || !len || gpa_host(pa + len - 1u) != h + len - 1u)
        return 0;
    return h;
}

uint8_t *guest_pa_ptr(uint32_t pa, uint32_t len)
{
    uint32_t h = guest_pa_host(pa, len);

    return h ? (uint8_t *)MON_VA_OF(h) : 0;
}

// ---- guest registers

uint32_t gr_get(uint32_t mode, unsigned n)
{
    uint32_t b[7];

    if (mode == MODE_USR)
        mode = MODE_SYS;
    if (n < 8u || (n < 13u && mode != MODE_FIQ))
        return g_f->r[n];
    if (n == 15u)
        return 0;
    if (mode == g_trap_mode) {
        if (n == 13u)
            // vectors.S parks the interrupted sp_<mode> in TPIDRURO (abt), TPIDRURW (irq), TPIDRPRW (und)
            return mode == MODE_ABT ? MRC15(0, 13, 0, 3) : mode == MODE_IRQ ? MRC15(0, 13, 0, 2) : MRC15(0, 13, 0, 4);
        if (n == 14u)
            gfatal(N70_FK_EMUL, 0xE14, mode);
    }
    bank_get(mode, b);
    return b[n - 8u];
}

void gr_set(uint32_t mode, unsigned n, uint32_t v)
{
    uint32_t b[7];

    if (mode == MODE_USR)
        mode = MODE_SYS;
    if (n < 8u || (n < 13u && mode != MODE_FIQ)) {
        g_f->r[n] = v;
        return;
    }
    if (mode == g_trap_mode) {
        if (n == 13u && mode == MODE_ABT) {
            MCR15(0, 13, 0, 3, v);
            return;
        }
        gfatal(N70_FK_EMUL, 0xE00 | n, mode);
    }
    bank_get(mode, b);
    b[n - 8u] = v;
    bank_put(mode, b);
}

uint32_t ld_get(void *c, unsigned mode, unsigned n) { (void)c; return gr_get(mode, n); }
void ld_set(void *c, unsigned mode, unsigned n, uint32_t v) { (void)c; gr_set(mode, n, v); }

uint32_t g_epc;                 // pc of the instruction being emulated (for the I/O log)

uint32_t ld_mem(void *c, uint32_t va, unsigned size, int write, int user, uint32_t *data)
{
    uint32_t fsr, pa, h, i;
    struct gw w;
    (void)c;

    uint32_t ts = pf_t0();
    fsr = gwalk(va, write, user, &w);
    sub_add(PS_IO_DATA_WALK, ts);
    if (fsr)
        return fsr;
    pa = w.pa;
    h = gpa_host(pa);
    if (h == G_NONE) {
        if (write)
            io_access(pa, size, 1, *data, g_epc);
        else
            *data = io_access(pa, size, 0, 0, g_epc);
        return 0;
    }
    // RAM (unaligned access emulation, or an I/O instruction that also touches RAM): byte at a time
    if (write) {
        shadow_written(pa);
        for (i = 0; i < size; i++)
            *(volatile uint8_t *)MON_VA_OF(gpa_host(pa + i)) = (uint8_t)(*data >> (8u * i));
    } else {
        *data = 0;
        for (i = 0; i < size; i++)
            *data |= (uint32_t)*(volatile uint8_t *)MON_VA_OF(gpa_host(pa + i)) << (8u * i);
    }
    return 0;
}

uint32_t guest_fetch(uint32_t pc, int thumb, int *ok)
{
    struct gw w;
    uint32_t h, v;

    *ok = 0;
    if (gwalk(pc, 0, 0, &w)) {
        // the CPU did fetch it (a BKPT trap), through a shadow entry made under another DACR (EKA1 enters its
        // IRQ handler with the interrupted process's domains and fixes DACR there): ask the A9 where from
        uint32_t par;
        MCR15(0, 3, 0, 0, g_hdacr);         // ATS1CPR checks domains: the guest's, briefly
        isb();
        MCR15(0, 7, 8, 0, pc & ~0xFFFu);    // ATS1CPR: privileged read translation, never aborts
        isb();
        par = MRC15(0, 7, 4, 0);
        MCR15(0, 3, 0, 0, DACR_MON);
        isb();
        if ((par & 1u) || (par & 0xFFFFF000u) - PL_WIN_PA >= PL_WIN_SIZE)
            return 0;
        h = (par & 0xFFFFF000u) | (pc & 0xFFCu);
        *ok = 1;
        v = *(volatile uint32_t *)MON_VA_OF(h);
        return thumb ? (pc & 2u ? v >> 16 : v & 0xFFFFu) : v;
    }
    h = gpa_host(w.pa & ~3u);
    if (h == G_NONE)
        return 0;
    *ok = 1;
    v = *(volatile uint32_t *)MON_VA_OF(h);
    return thumb ? (w.pa & 2u ? v >> 16 : v & 0xFFFFu) : v;
}

// profile samples: the user-mode sp and lr, and n words from the user stack (0 where unmapped)
void guest_user_sample(uint32_t *out, uint32_t n)
{
    uint32_t b[7], k, h;
    struct gw w;

    bank_get(MODE_SYS, b);
    out[0] = b[6];
    out[1] = b[5];
    for (k = 0; k < n; k++) {
        out[2u + k] = 0;
        if (gwalk(b[5] + 4u * k, 0, 1, &w))
            continue;
        h = gpa_host(w.pa & ~3u);
        if (h != G_NONE)
            out[2u + k] = *(volatile uint32_t *)MON_VA_OF(h);
    }
}

// the guest instruction at va (1), read through the guest's tables
int guest_insn(uint32_t va, uint32_t *insn)
{
    struct gw w;
    int ok = 1;

    if (gwalk(va, 0, 0, &w))
        return 0;
    *insn = gpa_rd32(w.pa, &ok);
    return ok;
}

// a guest VA word through the guest's tables (0 and !*ok if unmapped)
uint32_t gva_rd32(uint32_t va, int *ok)
{
    struct gw w;

    if (gwalk(va & ~3u, 0, 0, &w) || gpa_host(w.pa) == G_NONE) {
        *ok = 0;
        return 0;
    }
    return gpa_rd32(w.pa, ok);
}

uint32_t code_host(uint32_t pc)
{
    struct gw w;

    if (gwalk(pc, 0, 0, &w))
        return G_NONE;
    return gpa_host(w.pa);
}

void code_write(uint32_t host, uint32_t insn)
{
    uint32_t va = MON_VA_OF(host);

    *(volatile uint32_t *)va = insn;
    dsb();
    line_clean_code(va);
    dsb();
}

// ---- traps

void __attribute__((noreturn)) gfatal(uint32_t kind, uint32_t a, uint32_t b)
{
    volatile struct n70st_fatal *r = &ST->fatal_rec;
    uint32_t i;

    r->kind = kind;
    r->pc = g_f ? ST->guest_pc : 0;
    r->spsr = g_f ? g_f->spsr : 0;
    for (i = 0; i < 13; i++)
        r->r[i] = g_f ? g_f->r[i] : 0;
    r->lr = g_f ? g_f->lr : 0;
    r->info[0] = a;
    r->info[1] = b;
    r->info[2] = g_cp.control;
    r->info[3] = g_cp.ttbr;
    r->dfsr = MRC15(0, 5, 0, 0);
    r->dfar = MRC15(0, 6, 0, 0);
    r->ifsr = MRC15(0, 5, 0, 1);
    r->ifar = MRC15(0, 6, 0, 2);
    ST->fatal++;
    mlog("FATAL kind %u at guest pc %08x: %08x %08x (ctrl %08x ttbr %08x)", kind, r->pc, a, b, g_cp.control,
         g_cp.ttbr);
    park(N70ST_PARK_FATAL);
}

static uint32_t g_gvbase;

void set_vectors(uint32_t base)
{
    g_gvbase = base;
    fwd_und = base + 0x04u;
    fwd_svc = base + 0x08u;
    svc_log_vector();
    fwd_pabt_t = base + 0x0Cu;
    fwd_dabt = base + 0x10u;
    fwd_irq = base + 0x18u;
    dcache_clean_all();
}

void publish_mmu(void)
{
    ST->g_ctrl = g_cp.control;
    ST->g_ttbr = g_cp.ttbr;
    ST->g_dacr = g_cp.dacr;
}

// The guest's abort handling runs in abort mode (EKA1: the handler, then its exception dispatch with IRQs on),
// and uses lr_abt as a working register: a pointer in the handler, the return address in leaf functions. Every
// monitor trap that is itself an abort (a shadow fill, a CP15 BKPT) taken then would overwrite the guest's
// lr_abt and spsr_abt. So before the guest handler runs: the whole address
// space goes into the shadow tables (no fills on the way), the handlers' FSR/FAR reads run natively from the A9's
// DFSR/DFAR (set to the guest's values here; no BKPT), and any abort-mode trap left is logged. An interrupt taken
// in the handler is part of it: EKA1's IRQ entry and exit write the DACR, so CP15 traps by SMC too (smc_patch).
static uint32_t g_abt_native, g_abt_entries, g_abt_traps;

static uint32_t abt_handler(uint32_t vec)
{
    int ok = 1;
    uint32_t v = guest_fetch(vec, 0, &ok), off;

    if (!ok)
        return 0;
    if ((v & 0xFFFFF000u) == 0xE59FF000u) {         // ldr pc, [pc, #imm]
        v = guest_fetch(vec + 8u + (v & 0xFFFu), 0, &ok);
        return ok ? v : 0;
    }
    if ((v & 0xFF000000u) == 0xEA000000u) {         // b
        off = (v & 0x00FFFFFFu) << 2;
        if (off & 0x02000000u)
            off |= 0xFC000000u;
        return vec + 8u + off;
    }
    return 0;
}

static void abt_native_reads(uint32_t h)
{
    uint32_t k, pc, w, i, orig, n = 0, hh;
    int ok;

    if (!h)
        return;
    for (k = 0; k < 96u; k++) {
        pc = h + 4u * k;
        ok = 1;
        w = guest_fetch(pc, 0, &ok);
        i = bkpt_no(w);
        if (!ok || i >= g_npatch)
            continue;
        orig = g_patch[i].orig;
        if ((orig & 0xFFFF0FFFu) != 0xEE150F10u && (orig & 0xFFFF0FFFu) != 0xEE160F10u)
            continue;                               // mrc p15, 0, Rd, c5|c6, c0, 0
        hh = code_host(pc);
        if (hh == G_NONE)
            continue;
        code_write(hh, orig);
        n++;
    }
    icache_drop();
    mlog("abort handler at %08x: %u FSR/FAR reads run natively", h, n);
}

// forward an abort to the guest's own handler: the native abort already set lr_abt and spsr_abt
static uint32_t forward_abort(uint32_t fsr, uint32_t far, int pabt)
{
    uint32_t c = ++ST->traps[pabt ? N70T_GPABT : N70T_GDABT];

    if (pabt) {
        g_cp.ifsr = fsr;
    } else {
        g_cp.fsr = fsr;
        g_cp.far = far;
    }
    g_abt_entries++;
    if (!g_abt_native && (g_cp.control & 1u)) {
        g_abt_native = 1;
        abt_native_reads(abt_handler(g_gvbase + 0x10u));
        abt_native_reads(abt_handler(g_gvbase + 0x0Cu));
    }
    shadow_fill_space(g_abt_entries);
    MCR15(0, 5, 0, 0, g_cp.fsr);            // what the handler's native reads return
    MCR15(0, 6, 0, 0, g_cp.far);
    // the first ones and then every power of two: enough to find an abort loop without flooding the log
    if (c <= 32u || !(c & (c - 1u)))
        mlog("guest %s #%u: pc %08x fsr %03x far %08x cpsr %08x", pabt ? "pabt" : "dabt", c,
             g_f ? g_f->lr - (pabt ? 4u : 8u) : 0,
             fsr, far, g_f ? g_f->spsr : 0);
    // a user-mode abort: its registers and the words at r0, r1 and the user sp (heap cells, the caller)
    if (g_f && c <= 4u && (g_f->spsr & PSR_MODE) == MODE_USR) {
        uint32_t *r = g_f->r, k, j, a, v[8];
        int ok;
        mlog("  r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x", r[0], r[1], r[2], r[3], r[4], r[5], r[6]);
        mlog("  r7 %08x r8 %08x r9 %08x r10 %08x r11 %08x r12 %08x usp %08x ulr %08x ttb %08x", r[7], r[8], r[9],
             r[10], r[11], r[12], gr_get(MODE_USR, 13), gr_get(MODE_USR, 14), g_cp.ttbr);
        for (j = 0; j < 4u; j++) {
            a = j == 3u ? gr_get(MODE_USR, 13) : j == 2u ? r[10] : r[j];
            for (k = 0; k < 8u; k++) {
                ok = 1;
                v[k] = gva_rd32((a & ~3u) + 4u * k, &ok);
                if (!ok)
                    v[k] = 0xDEADDEADu;
            }
            mlog("  [%s %08x] %08x %08x %08x %08x %08x %08x %08x %08x",
                 j == 3u ? "sp" : j == 2u ? "r10" : j ? "r1" : "r0",
                 a, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
        }
    }
    return 1;
}

static uint32_t emulate(uint32_t pc, int thumb)
{
    uint32_t insn;
    int ok;

    uint32_t ts = pf_t0();
    insn = guest_fetch(pc, thumb, &ok);
    if (!ok)
        gfatal(N70_FK_EMUL, pc, 0xFE7C);
    sub_add(PS_IO_FETCH, ts);
    return emulate_insn(pc, thumb, insn, 0);
}

// smc: from smc_stub (Monitor mode), which cannot enter the guest's abort handler: a fault puts the original
// instruction back and runs it again, natively, to take the abort the A9's way
uint32_t emulate_insn(uint32_t pc, int thumb, uint32_t insn, int smc)
{
    struct ldst_ops ops = { 0, (int)(g_cp.control >> 1 & 1u), ld_get, ld_set, ld_mem };
    struct ldst_result res;
    uint32_t ts;

    g_epc = pc;
    ts = pf_t0();
    ldst_exec(insn, thumb, pc, g_f->spsr, &ops, &res);
    sub_add(PS_IO_EMULATE, ts);
    switch (res.status) {
    case LDST_DONE:
        // an exception return (LDM ^ with pc) takes the state from the restored SPSR, T included
        if (res.spsr_restore) {
            g_f->spsr = bank_spsr(g_f->spsr & PSR_MODE);
            g_f->lr = res.next_pc & (g_f->spsr & PSR_T ? ~1u : ~3u);
            return 0;
        }
        g_f->spsr = (g_f->spsr & ~PSR_T) | (res.thumb ? PSR_T : 0u);
        g_f->lr = res.next_pc;
        return 0;
    case LDST_FAULT:
        if (smc) {
            smc_unpatch(pc);
            g_f->lr = pc;
            return 0;
        }
        return forward_abort(res.fsr, res.fault_va, 0);
    default:
        gfatal(N70_FK_EMUL, insn, pc);
    }
}

static uint32_t dabt(struct frame *f);
static uint32_t pabt(struct frame *f);

// a fault on the monitor window: the guest's wild pointer (forwarded as its abort), or the monitor itself
// faulting there (fatal, with what the hardware said)
static void window_fault(const char *k, uint32_t fsr, uint32_t far, uint32_t pc, uint32_t cpsr)
{
    static uint32_t n;
    uint32_t l1 = g_tt[far >> 20], l2 = 0;

    if ((l1 & 3u) == 1u)
        l2 = *(volatile uint32_t *)MON_VA_OF((l1 & 0xFFFFFC00u) | (far >> 10 & 0x3FCu));
    if (in_window(pc) || n++ < 16u)
        mlog("window %s: fsr %03x far %08x pc %08x cpsr %08x dacr %08x l1 %08x l2 %08x", k, fsr, far, pc, cpsr,
             MRC15(0, 3, 0, 0), l1, l2);
    if (in_window(pc))
        gfatal(N70_FK_WINDOW, far, pc);
}

uint32_t g_pf_t[PF_N], g_pf_n[PF_N], g_pf_c[PF_N];

// the guest is in its abort handling: in abort mode, or in an interrupt taken there
static uint32_t in_abt(uint32_t spsr)
{
    uint32_t m = spsr & PSR_MODE;

    return m == MODE_ABT || (m == MODE_IRQ && (bank_spsr(MODE_IRQ) & PSR_MODE) == MODE_ABT);
}

// a monitor trap by an abort taken then: the guest's lr_abt and spsr_abt are lost (see forward_abort)
static void abt_mode_trap(const char *what, uint32_t pc, uint32_t r)
{
    g_abt_traps++;
    if (g_abt_traps <= 32u || !(g_abt_traps & (g_abt_traps - 1u)))
        mlog("abort-mode trap #%u: %s at %08x (%s; guest lr_abt and spsr_abt overwritten)", g_abt_traps, what, pc,
             r ? "a guest abort again" : "handled by the monitor");
    if (!r) {
        MCR15(0, 5, 0, 0, g_cp.fsr);
        MCR15(0, 6, 0, 0, g_cp.far);
    }
}

uint32_t trap_dabt_c(struct frame *f)
{
    uint32_t i0 = pf_i0(), t0 = pf_t0(), io = ST->traps[N70T_IO], fill = ST->traps[N70T_FILL];
    uint32_t abt = in_abt(f->spsr), pc = f->lr - 8u;
    uint32_t r = dabt(f), ts = pf_t0();

    if (abt)
        abt_mode_trap(ST->traps[N70T_IO] != io ? "I/O access" : "data abort", pc, r);

    irq_sync(f->lr - 8u, f->spsr);
    if (ST->traps[N70T_IO] != io)
        sub_add(PS_IO_SYNC, ts);
    pf_add(ST->traps[N70T_IO] != io ? PF_DIO : ST->traps[N70T_FILL] != fill ? PF_DFILL : PF_DOTHER, t0);
    pf_iadd(i0);
    return r;
}

uint32_t trap_pabt_c(struct frame *f)
{
    uint32_t i0 = pf_i0(), t0 = pf_t0(), cp = ST->traps[N70T_CP15];
    uint32_t abt = in_abt(f->spsr), pc = f->lr - 4u;
    uint32_t r = pabt(f);

    if (abt)
        abt_mode_trap(ST->traps[N70T_CP15] != cp ? "CP15 BKPT" : "prefetch abort", pc, r);

    irq_sync(f->lr - 4u, f->spsr);
    pf_add(ST->traps[N70T_CP15] != cp ? PF_PCP15 : PF_PFILL, t0);
    if (g_prof == PROF_FRAME)
        frame_profile_finish();
    pf_iadd(i0);
    return r;
}

// fault status, the A9's DFSR
enum {
    FS_ALIGN = 0x01, FS_DEBUG = 0x02, FS_TRANS_SECT = 0x05, FS_TRANS_PAGE = 0x07, FS_DOMAIN_SECT = 0x09,
    FS_DOMAIN_PAGE = 0x0B, FS_PERM_SECT = 0x0D, FS_PERM_PAGE = 0x0F,
};

static uint32_t dabt(struct frame *f)
{
    uint32_t dfsr = MRC15(0, 5, 0, 0), dfar = MRC15(0, 6, 0, 0), st = (dfsr & 0xFu) | (dfsr >> 6 & 0x10u);
    uint32_t pc = f->lr - 8u, gm = f->spsr & PSR_MODE, fsr = 0, pa;
    int thumb = (f->spsr & PSR_T) != 0, write = (dfsr >> 11) & 1u, user = gm == MODE_USR;

    g_f = f;
    g_trap_mode = MODE_ABT;
    ST->guest_pc = pc;
    ST->guest_cpsr = f->spsr;
    if (st == FS_DEBUG && g_wp_on)         // debug event: the diagnostic watchpoint
        return wp_hit(f, pc);
    if (st == FS_ALIGN) {      // alignment: ARMv5 rules (the guest's A bit decides whether it faults)
        ST->traps[N70T_ALIGN]++;
        return emulate(pc, thumb);
    }
    // translation faults, permission faults when an entry installed for one mode is used from another, and
    // domain faults (the real DACR is the guest's: forwarded, as shadow_fill's walk gives the guest's FSR)
    if (st != FS_TRANS_SECT && st != FS_TRANS_PAGE && st != FS_PERM_SECT && st != FS_PERM_PAGE &&
        st != FS_DOMAIN_SECT && st != FS_DOMAIN_PAGE)
        gfatal(N70_FK_DABT, dfsr, dfar);
    if (in_window(dfar) || in_window(pc))
        window_fault("dabt", dfsr, dfar, pc, f->spsr);
    g_st_ft[st == FS_TRANS_SECT ? 0 : st == FS_TRANS_PAGE ? 1 : st == FS_PERM_SECT || st == FS_PERM_PAGE ? 2 : 3]++;
    uint32_t ts = pf_t0(), sf = shadow_fill(dfar, write, user, 0, &fsr, &pa);
    if (sf == F_IO)
        sub_add(PS_IO_WALK, ts);
    switch (sf) {
    case F_OK:
        if (st == FS_DOMAIN_SECT || st == FS_DOMAIN_PAGE)
            gfatal(N70_FK_DABT, dfsr, MRC15(0, 3, 0, 0));   // the real DACR disagrees with the guest's
        f->lr = pc;
        return 0;
    case F_FAULT:
        return forward_abort(fsr, dfar, 0);
    default: {
        uint32_t r = emulate(pc, thumb);

        if (!r && !thumb && sf == F_IO)
            smc_patch(pc, gm);
        return r;
    }
    }
}

// Code newly mapped for fetching: the ARM926 kernel writes some code through mappings that were uncached or
// write-through there, so it never cleans it; here all guest memory is write-back and the A9's instruction fetch
// does not see L1 D. Clean the page (or the whole cache, for a section) to the point of unification first.
static void code_visible(uint32_t va, uint32_t gpa)
{
    uint32_t host = gpa_host(gpa & ~0xFFFu), a;

    if (host == G_NONE)
        return;
    if ((g_tt[va >> 20] & 3u) == 2u) {
        dcache_clean_all();
        return;
    }
    dsb();
    for (a = MON_VA_OF(host & ~0xFFFu); a < MON_VA_OF(host & ~0xFFFu) + 0x1000u; a += 32u)
        line_clean_code(a);
    dsb();
}

// a Thumb breakpoint of ours was carried out
static int thumb_bkpt(struct frame *f, uint32_t pc, uint32_t id)
{
    switch (id) {
    case TBKPT_CLOCK:
        return javaclock_hit(f, pc);
    case TBKPT_SOURCE:
        return midi_source_hit(f, pc);
    case TBKPT_REGISTER:
        return midi_register_hit(f, pc);
    case TBKPT_FORMAT:
    case TBKPT_FORMAT_RESULT:
        return media_format_hit(f, pc, id == TBKPT_FORMAT);
    }
    if (id - TBKPT_EXTRA < 4u)
        return midi_extra_hit(f, pc, id - TBKPT_EXTRA);
    if (id >= TBKPT_PLAYER && id < TBKPT_CLOCK)
        return jaud_hit(f, pc, id - TBKPT_PLAYER);
    return 0;
}

static uint32_t bkpt(struct frame *f, uint32_t pc, int thumb)
{
    uint32_t t0 = pf_t0(), word, no, next;
    int ok;

    word = guest_fetch(pc, thumb, &ok);
    sub_add(PS_CP15_FETCH, t0);
    if (!ok)
        return forward_abort(FS_DEBUG, 0, 1);
    if (g_fn_on && pc == (g_fn_va & ~1u) && word == (thumb ? TBKPT(TBKPT_PROBE) : BKPT(BKPT_PROBE)))
        return fn_hit(f);
    if (thumb) {
        if (word == TBKPT(TBKPT_KEYBOARD) && pc == KBD_WS_RAW && g_kbd_installed)
            return keyboard_ws(f);
        if ((word & 0xFF00u) == TBKPT(0) && thumb_bkpt(f, pc, word & 0xFFu))
            return 0;
        return forward_abort(FS_DEBUG, 0, 1);
    }
    no = bkpt_no(word);
    if (no == BKPT_KEYBOARD && pc == KBD_DRAIN_VA + 0xCu && g_kbd_installed) {
        f->r[0] = keyboard_pop(&f->r[1]);
        f->lr = pc + 4u;
        return 0;
    }
    if (no == BKPT_FLASH && g_nf_ok && pc == g_nf_pc) {
        f->lr = nand_fast(pc);
        return 0;
    }
    next = cp15_trap(pc, word);
    if (next == G_NONE)
        return forward_abort(FS_DEBUG, 0, 1);
    f->lr = next;
    return 0;
}

static uint32_t pabt(struct frame *f)
{
    uint32_t ifsr = MRC15(0, 5, 0, 1), ifar = MRC15(0, 6, 0, 2), st = (ifsr & 0xFu) | (ifsr >> 6 & 0x10u);
    uint32_t pc = f->lr - 4u, gm = f->spsr & PSR_MODE, fsr = 0, pa;
    int thumb = (f->spsr & PSR_T) != 0;

    g_f = f;
    g_trap_mode = MODE_ABT;
    ST->guest_pc = pc;
    ST->guest_cpsr = f->spsr;
    if (st == FS_DEBUG)         // debug event: BKPT
        return bkpt(f, pc, thumb);
    if (st != FS_TRANS_SECT && st != FS_TRANS_PAGE && st != FS_PERM_SECT && st != FS_PERM_PAGE &&
        st != FS_DOMAIN_SECT && st != FS_DOMAIN_PAGE)
        gfatal(N70_FK_PABT, ifsr, ifar);
    if (in_window(ifar))
        window_fault("pabt", ifsr, ifar, pc, f->spsr);
    switch (shadow_fill(ifar, 0, gm == MODE_USR, 1, &fsr, &pa)) {
    case F_OK:
        if (st == FS_DOMAIN_SECT || st == FS_DOMAIN_PAGE)
            gfatal(N70_FK_PABT, ifsr, MRC15(0, 3, 0, 0));
        code_visible(ifar, pa);
        f->lr = pc;
        return 0;
    case F_FAULT:
        return forward_abort(fsr, ifar, 1);
    default:
        if ((pa & ~0xFFFu) == SECURE_PAGE && !(g_cp.control & 1u)) {
            secure_rom_call();
            return 0;
        }
        gfatal(N70_FK_PABT, ifar, pa);
    }
}

void trap_fiq_c(uint32_t lr, uint32_t spsr)
{
    gfatal(N70_FK_FIQ, lr, spsr);
}
