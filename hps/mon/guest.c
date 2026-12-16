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
#include "../common/n70_midi_bus.h"
#include "../common/n70_media_type.h"
#include "mon.h"
#include "cp15.h"
#include "ldst.h"
#include "dev.h"

#define G_NONE      0xFFFFFFFFu
#define SECURE_PAGE 0x00003000u             // OMAP HS secure ROM entry 0x3C00: stubbed
#define MODE_USR 0x10u
#define MODE_FIQ 0x11u
#define MODE_IRQ 0x12u
#define MODE_ABT 0x17u
#define MODE_UND 0x1Bu
#define MODE_SYS 0x1Fu

// ARMv7 short descriptors for guest memory: normal, inner and outer WB-WA (as the monitor's window maps it,
// n70_platform.h PL_OWB*; domain: shadow_fill)
#define D_SECT      0x00005006u
#define D_PAGE_TBL  0x00000001u
#define D_SMALL     0x00000146u
#define D_SMALL_DEV 0x00000007u     // shareable device, XN: a guest device page in the N70 core

extern uint32_t fwd_und, fwd_svc, fwd_pabt_t, fwd_dabt, fwd_irq;
extern void bank_get(uint32_t mode, uint32_t *r8_r14);
extern void bank_put(uint32_t mode, const uint32_t *r8_r14);
extern uint32_t bank_spsr(uint32_t mode);
extern void __attribute__((noreturn)) guest_enter(uint32_t pc, uint32_t cpsr);

struct patch_entry { uint32_t off, orig; };
#define PATCH_MOVPC 0x80000000u                 // entry kind bit in off (tools/mkpatch.py)

static struct cp15_state g_cp;
uint32_t g_hdacr = DACR_IDENT;              // vectors.S: the real DACR while the guest runs
static volatile uint32_t *const g_tt = (volatile uint32_t *)MON_VA_OF(PL_TT_BASE);
static uint32_t g_pool_used;
// the guest descriptor behind each shadow entry: page entries by pool table, then MBs by L1 index
static volatile uint32_t *const g_gl2 = (volatile uint32_t *)MON_VA_OF(PL_GDESC_BASE);
static volatile uint32_t *const g_gl1 = (volatile uint32_t *)MON_VA_OF(PL_GDESC_BASE + PL_L2POOL_N * 0x400u);
static uint16_t g_pool_free[PL_L2POOL_N];   // pool tables given back by shadow_revalidate
static uint32_t g_nfree;
static uint32_t g_touched[4096 / 32];       // guest L1 indices with a real entry
static uint32_t g_npatch;
static const struct patch_entry *g_patch;
static struct frame *g_f;                   // frame of the trap being handled
static uint32_t g_trap_mode;                // the monitor mode handling it (its banked sp/lr are not the guest's)

// ---------------------------------------------------------------- guest physical memory

static uint32_t gpa_host(uint32_t pa)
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

uint8_t *guest_pa_ptr(uint32_t pa, uint32_t len)
{
    uint32_t h = gpa_host(pa);

    if (h == G_NONE || !len || gpa_host(pa + len - 1u) != h + len - 1u)
        return 0;
    return (uint8_t *)MON_VA_OF(h);
}

// the host PA of len contiguous bytes of guest RAM at guest PA pa (for the FPGA copy engine), 0 if not RAM
uint32_t guest_pa_host(uint32_t pa, uint32_t len)
{
    uint32_t h = gpa_host(pa);

    if (h == G_NONE || !len || gpa_host(pa + len - 1u) != h + len - 1u)
        return 0;
    return h;
}

// a whole guest MB that is RAM, contiguous and section aligned on the host
static int gsec_ram(uint32_t pa)
{
    uint32_t h;

    pa &= 0xFFF00000u;
    h = gpa_host(pa);
    return pa != 0 && h != G_NONE && !(h & 0xFFFFFu) && gpa_host(pa + 0xFFFFFu) == h + 0xFFFFFu;
}

static uint32_t gpa_rd32(uint32_t pa, int *ok)
{
    uint32_t h = gpa_host(pa);

    if (h == G_NONE) {
        *ok = 0;
        return 0;
    }
    return *(volatile uint32_t *)MON_VA_OF(h);
}

// ---------------------------------------------------------------- guest translation (ARMv5)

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
static uint32_t gwalk(uint32_t va, int write, int user, struct gw *w)
{
    uint32_t l1, l2, st, ok_ap, s = g_cp.control >> 8 & 1u, r = g_cp.control >> 9 & 1u;
    int ok = 1;

    w->sect = 0;
    w->uniform = 1;
    w->l1 = w->l2 = 0;
    w->cb = 3u;
    if (!(g_cp.control & 1u)) {
        w->pa = va;
        w->ap = 3;
        w->dom = 0;
        w->dmode = 3;
        w->sect = 1;
        return 0;
    }
    l1 = gpa_rd32((g_cp.ttbr & 0xFFFFC000u) + (va >> 20) * 4u, &ok);
    if (!ok)
        return 0x0Cu;   // external abort on translation (first level)
    w->l1 = w->l2 = l1;
    w->cb = l1 >> 2 & 3u;
    w->dom = l1 >> 5 & 15u;
    switch (l1 & 3u) {
    case 0:
        return 0x05u;
    case 2:
        w->sect = 1;
        w->pa = (l1 & 0xFFF00000u) | (va & 0xFFFFFu);
        w->ap = l1 >> 10 & 3u;
        st = 0x0Du;
        break;
    case 1:
        l2 = gpa_rd32((l1 & 0xFFFFFC00u) + (va >> 12 & 0xFFu) * 4u, &ok);
        goto second;
    default:
        l2 = gpa_rd32((l1 & 0xFFFFF000u) + (va >> 10 & 0x3FFu) * 4u, &ok);
    second:
        if (!ok)
            return 0x0Eu | w->dom << 4;
        w->l2 = l2;
        w->cb = l2 >> 2 & 3u;
        st = 0x0Fu;
        switch (l2 & 3u) {
        case 0:
            return 0x07u | w->dom << 4;
        case 1:
            w->pa = (l2 & 0xFFFF0000u) | (va & 0xFFFFu);
            w->ap = l2 >> (4u + 2u * (va >> 14 & 3u)) & 3u;
            break;
        case 2:
            w->pa = (l2 & 0xFFFFF000u) | (va & 0xFFFu);
            w->ap = l2 >> (4u + 2u * (va >> 10 & 3u)) & 3u;
            break;
        default:
            w->pa = (l2 & 0xFFFFFC00u) | (va & 0x3FFu);
            w->ap = l2 >> 4 & 3u;
            w->uniform = 0;     // tiny page: only its 1KB
            break;
        }
        if ((l2 & 3u) != 3u) {
            uint32_t a = l2 >> 4 & 0xFFu;
            w->uniform = a == (a & 3u) * 0x55u;
        }
        break;
    }
    w->dmode = g_cp.dacr >> (2u * w->dom) & 3u;
    if (w->dmode == 0 || w->dmode == 2)
        return (st - 4u) | w->dom << 4;     // domain fault: 0x9 section, 0xB page
    if (w->dmode == 3)
        return 0;
    switch (w->ap) {
    case 0: ok_ap = !write && (user ? r : (s || r)); break;
    case 1: ok_ap = !user; break;
    case 2: ok_ap = !user || !write; break;
    default: ok_ap = 1; break;
    }
    return ok_ap ? 0 : st | w->dom << 4;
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

// ARMv7 AP[2:0] for the walked entry (0x8 = cannot be shown natively: never install)
static uint32_t native_ap(const struct gw *w)
{
    uint32_t s = g_cp.control >> 8 & 1u, r = g_cp.control >> 9 & 1u;

    if (w->dmode == 3 && w->dom == MON_DOMAIN)
        return 3u;          // fallback domain: effective permissions (Manager: all)
    switch (w->ap) {
    case 1: return 1u;
    case 2: return 2u;
    case 3: return 3u;
    default:
        if (s && !r)
            return 5u;
        if (r && !s)
            return 7u;
        if (!s && !r)
            return 0u;      // no access (a Manager domain still reaches it natively)
        return 8u;
    }
}

// the real DACR for the guest
static void real_dacr(void)
{
    g_hdacr = (g_cp.control & 1u) ? (g_cp.dacr & ~(3u << (2u * MON_DOMAIN))) | (1u << (2u * MON_DOMAIN))
                                  : DACR_IDENT;
}

static void tt_sync(volatile uint32_t *p)
{
    dsb();
    MCR15(0, 7, 10, 1, (uint32_t)p);    // DCCMVAC: the table walker reads DDR (outer non-cacheable)
    dsb();
}

static void tlb_all(void)
{
    dsb();
    MCR15(0, 8, 7, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
}

static int in_window(uint32_t va)
{
    return va - MON_WIN_VA < MON_WIN_END - MON_WIN_VA;
}

static void shadow_drop_all_(void);

static void shadow_drop_all(void)
{
    uint32_t t0 = pf_t0();

    shadow_drop_all_();
    pf_add(PF_DROP, t0);
}

// Shadow tables are kept by the guest coarse table they mirror: EKA1's moving model points the run area's L1
// entries at another process's tables on each switch, and relinking a kept table (its entries checked against
// the guest's) spares the refault of every page. A table may serve several MBs (refcount).
#define GMAP_NONE 0xFFFFu
static volatile uint16_t *const g_gmap = (volatile uint16_t *)MON_VA_OF(PL_GDESC_BASE + PL_L2POOL_N * 0x400u + 0x4000u);
static uint32_t g_pool_key[PL_L2POOL_N];    // guest table PA | 1, 0 = not kept
static uint16_t g_pool_ref[PL_L2POOL_N];    // L1 entries pointing at it
static uint8_t g_pool_dom[PL_L2POOL_N];
static uint32_t g_pool_pass[PL_L2POOL_N], g_pass, g_evict;
static uint32_t g_st_relink, g_st_new, g_st_reval, g_st_zero, g_st_ft[4], g_st_flskip, g_flush_pc, g_flush_seq, g_st_range, g_st_nf, g_st_nf_slow;

static uint32_t tab_of(uint32_t e)
{
    return ((e & 0xFFFFFC00u) - PL_L2POOL_BASE) >> 10;
}

static void pool_unkey(uint32_t k)
{
    if (g_pool_key[k]) {
        g_gmap[((g_pool_key[k] & ~1u) - PL_SDRAM_GPA) >> 10] = GMAP_NONE;
        g_pool_key[k] = 0;
    }
}

static void pool_unref(uint32_t k)
{
    if (g_pool_ref[k] && --g_pool_ref[k] == 0 && !g_pool_key[k] && g_nfree < PL_L2POOL_N)
        g_pool_free[g_nfree++] = (uint16_t)k;
}

// zero the entries of pool table k whose guest descriptors (the coarse table at guest PA base) changed since
// they were made; once per pass. 1 if any.
// The guest table and the descriptor copy (g_gl2) are compared first: both go through the L2, the pool table
// does not (the walker reads it from DDR).
// The pool entry is read only where they differ; the copy then takes the guest's word, so an entry that was
// never filled is not looked at again (shadow_fill writes the copy whenever it makes the entry).
static int pool_check(uint32_t k, uint32_t base)
{
    volatile uint32_t *t = (volatile uint32_t *)MON_VA_OF(PL_L2POOL_BASE + k * 0x400u);
    volatile uint32_t *c = &g_gl2[k * 256u];
    const volatile uint32_t *g;
    uint32_t b, gd;
    int changed = 0;

    if (g_pool_pass[k] == g_pass)
        return 0;
    g_pool_pass[k] = g_pass;
    if (base - PL_SDRAM_GPA >= PL_SDRAM_SIZE) {
        // not in SDRAM (never kept so): every live entry goes
        for (b = 0; b < 256u; b++)
            if (t[b]) {
                t[b] = 0;
                dsb();
                MCR15(0, 7, 10, 1, (uint32_t)&t[b]);
                changed = 1;
                g_st_zero++;
            }
        return changed;
    }
    g = (const volatile uint32_t *)MON_VA_OF(PL_SDRAM_BASE + (base - PL_SDRAM_GPA));
    for (b = 0; b < 256u; b++) {
        gd = g[b];
        if (gd == c[b])
            continue;
        c[b] = gd;
        if (!t[b])
            continue;
        t[b] = 0;
        dsb();
        MCR15(0, 7, 10, 1, (uint32_t)&t[b]);
        changed = 1;
        g_st_zero++;
    }
    return changed;
}

static int pt_maybe_written(uint32_t pa);
static uint32_t g_st_relink_skip;

// the kept table for the guest coarse table of l1, checked against it; -1 if none. The check is skipped when the
// table's page is watched and was not written since its last check (not dirty, not in a Manager domain, not
// evicted from the watch list): the table cannot have changed (the PT audit, N70CMD_PTAUDIT, checks exactly
// that for every clean page).
static int pool_find(uint32_t l1)
{
    uint32_t base = l1 & 0xFFFFFC00u, k, dom = l1 >> 5 & 15u;

    if ((l1 & 3u) != 1u || base - PL_SDRAM_GPA >= PL_SDRAM_SIZE)
        return -1;
    k = g_gmap[(base - PL_SDRAM_GPA) >> 10];
    if (k == GMAP_NONE)
        return -1;
    // the fallback domain's entries depend on its mode: never shared with another domain
    if (g_pool_dom[k] != dom && (g_pool_dom[k] == MON_DOMAIN || dom == MON_DOMAIN))
        return -1;
    if (pt_maybe_written(base))
        pool_check(k, base);
    else
        g_st_relink_skip++;
    return (int)k;
}

static void mb_link(uint32_t i, uint32_t k, uint32_t dom)
{
    g_tt[i] = (PL_L2POOL_BASE + k * 0x400u) | D_PAGE_TBL | dom;
    tt_sync(&g_tt[i]);
    g_pool_ref[k]++;
}

// Guest page-table pages (the L1 table and every coarse table a fill walked) are watched: their shadow mappings
// are read-only, a guest write marks the page dirty and maps it writable, and a guest TLB flush checks only the
// entries made from dirty pages, then protects them again. A page that becomes a page-table page while it may
// still be mapped writable makes the next flush a whole drop.
#define PT_PAGES (PL_SDRAM_SIZE >> 12)
#define PT_LIST 128u
static uint32_t g_ptpg[PT_PAGES / 32u], g_ptdirty[PT_PAGES / 32u], g_pt_new;
// pages also mapped in a guest Manager domain, where the A9 ignores AP: checked at every flush while such a
// window is open, and at the flush after it closed. Pages whose shadow entry was evicted from the
// watch list may stay writable: those are checked at every flush (g_ptevict)
static uint32_t g_ptmgr[PT_PAGES / 32u], g_ptevict[PT_PAGES / 32u];
// a bit per word of the three maps above that may be non-zero: a flush looks only at those words
#define PT_WORDS (PT_PAGES / 32u)
static uint32_t g_pt_any[(PT_WORDS + 31u) / 32u];
static int g_sw_open;
static uint16_t g_pt_mb[PL_SDRAM_SIZE >> 20];
static uint32_t g_pool_base[PL_L2POOL_N];   // guest coarse table a pool table mirrors (0: from a section)
static struct { volatile uint32_t *pte; uint32_t page, gpa, dom; } g_ptp[PT_LIST];
static uint32_t g_ptp_n, g_ptp_next, g_st_ptw;

// pool tables by the 4KB guest page their coarse table is in (k + 1 chains; 0 ends), so a flush's page check
// visits only that page's tables instead of every table in use
static uint16_t g_pb_head[PT_PAGES], g_pb_next[PL_L2POOL_N];
static uint8_t g_pb_in[PL_L2POOL_N];

static void pb_remove(uint32_t k)
{
    uint32_t pg;
    uint16_t *l;

    if (!g_pb_in[k])
        return;
    g_pb_in[k] = 0;
    pg = (g_pool_base[k] - PL_SDRAM_GPA) >> 12;
    for (l = &g_pb_head[pg]; *l; l = &g_pb_next[*l - 1u])
        if (*l == k + 1u) {
            *l = g_pb_next[k];
            return;
        }
}

static void pb_set(uint32_t k, uint32_t base)
{
    uint32_t pg;

    pb_remove(k);
    g_pool_base[k] = base;
    if (!base || base - PL_SDRAM_GPA >= PL_SDRAM_SIZE)
        return;
    pg = (base - PL_SDRAM_GPA) >> 12;
    g_pb_next[k] = g_pb_head[pg];
    g_pb_head[pg] = (uint16_t)(k + 1u);
    g_pb_in[k] = 1;
}

// a watched page that may have been written since its last check (an unwatched page: always)
static int pt_maybe_written(uint32_t pa)
{
    uint32_t o = pa - PL_SDRAM_GPA, w = o >> 17, b = o >> 12 & 31u;

    if (o >= PL_SDRAM_SIZE || !(g_ptpg[w] >> b & 1u))
        return 1;
    return (int)((g_ptdirty[w] | g_ptmgr[w] | g_ptevict[w]) >> b & 1u);
}

// set the bit of the page at SDRAM offset o in one of the three maps
static void pt_flag(uint32_t *map, uint32_t o)
{
    map[o >> 17] |= 1u << (o >> 12 & 31u);
    g_pt_any[o >> 22] |= 1u << (o >> 17 & 31u);
}

static int pt_page(uint32_t pa)
{
    uint32_t o = pa - PL_SDRAM_GPA;

    return o < PL_SDRAM_SIZE && (g_ptpg[o >> 17] >> (o >> 12 & 31u) & 1u);
}

static void pt_mark(uint32_t pa)
{
    uint32_t o = pa - PL_SDRAM_GPA;

    if (o >= PL_SDRAM_SIZE || (g_ptpg[o >> 17] >> (o >> 12 & 31u) & 1u))
        return;
    g_ptpg[o >> 17] |= 1u << (o >> 12 & 31u);
    g_pt_mb[o >> 20]++;
    g_pt_new = 1;
}

static uint32_t g_mgr_why[3];

static void pt_mgr_(uint32_t gpa, uint32_t why)
{
    uint32_t o = gpa - PL_SDRAM_GPA;

    uint32_t *b = why == 1u ? g_ptevict : g_ptmgr;

    if (!(b[o >> 17] >> (o >> 12 & 31u) & 1u))
        g_mgr_why[why]++;
    pt_flag(b, o);
}

static void pt_note(volatile uint32_t *pte, uint32_t page, uint32_t gpa, uint32_t dom)
{
    uint32_t k;

    if ((g_cp.dacr >> (2u * dom) & 3u) == 3u && !g_sw_open)
        pt_mgr_(gpa, 0);
    for (k = 0; k < g_ptp_n; k++)
        if (g_ptp[k].pte == pte) {
            g_ptp[k].page = page;
            g_ptp[k].gpa = gpa;
            g_ptp[k].dom = dom;
            return;
        }
    if (g_ptp_n < PT_LIST) {
        k = g_ptp_n++;
    } else {
        // an evicted entry may stay writable: its page is checked at every flush from now on
        k = g_ptp_next++ % PT_LIST;
        pt_mgr_(g_ptp[k].gpa, 1);
    }
    g_ptp[k].pte = pte;
    g_ptp[k].page = page;
    g_ptp[k].gpa = gpa;
    g_ptp[k].dom = dom;
}

// a DACR write: watched pages now in a Manager domain are checked at every flush
// diagnostics: guest pcs of DACR writes that put a watched page in a Manager domain (outside the switch)
static uint32_t g_dw_pc[8], g_dw_n[8], g_dw_dacr[8];

// ---- EKA1's process switch (RM-84 core ROM, same addresses in v5.0737 and v5.1003) opens a Manager window for domain 2 at 0x50013d28 and
// closes it at 0x50013ea0. Inside, it stores only to the L1 entries of moving chunks (the guest L1 table), to an
// array 0x80000 above them (by the same VA), to chunk objects, its stack and kernel globals; never to a coarse
// table. An IRQ in the window leaves it through 0x50011268 (kernel DACR, no Manager domain) and comes back
// through 0x50011224/0x50011240 (the process DACR, the window's value). So for this window only the L1 table's
// pages and the array's pages can have been written behind the write protection; anything else in a Manager
// domain stays as checked as before.
#define SW_OPEN   0x50013d28u
static const uint32_t g_sw_code[][2] = {   // the stores of the helpers that run in the window, the IRQ entry
    { 0x50013f2cu, 0xE78A300Bu }, { 0x50013f30u, 0xE789200Bu }, { 0x50013f40u, 0xE48A3004u },
    { 0x50013f44u, 0xE4891004u }, { 0x50013f8cu, 0xE489B004u }, { 0x50013ff8u, 0xE787300Bu },
    { 0x50013ffcu, 0xE78A200Bu }, { 0x5001400cu, 0xE4873004u }, { 0x50014010u, 0xE48A1004u },
    { 0x5001405cu, 0xE48B7004u }, { 0x50011264u, 0xE59FC2A0u },
};
static int g_sw_state;          // 0 not checked yet, 1 this ROM, -1 another ROM (no window handling)
static uint32_t g_sw_ttb, g_sw_pg[16], g_sw_npg;   // pages the window can write, for the L1 table at g_sw_ttb

// guest va -> pa by the guest's tables, no permission check; ~0 if not mapped (fine tables: not handled)
static uint32_t gtrans(uint32_t va)
{
    uint32_t l1, l2;
    int ok = 1;

    if (!(g_cp.control & 1u))
        return va;
    l1 = gpa_rd32((g_cp.ttbr & 0xFFFFC000u) + (va >> 20) * 4u, &ok);
    if (!ok)
        return ~0u;
    if ((l1 & 3u) == 2u)
        return (l1 & 0xFFF00000u) | (va & 0xFFFFFu);
    if ((l1 & 3u) != 1u)
        return ~0u;
    l2 = gpa_rd32((l1 & 0xFFFFFC00u) + (va >> 10 & 0x3FCu), &ok);
    if (!ok)
        return ~0u;
    if ((l2 & 3u) == 2u)
        return (l2 & 0xFFFFF000u) | (va & 0xFFFu);
    if ((l2 & 3u) == 1u)
        return (l2 & 0xFFFF0000u) | (va & 0xFFFFu);
    return ~0u;
}

static void sw_add(uint32_t pa)
{
    uint32_t k;

    pa &= ~0xFFFu;
    for (k = 0; k < g_sw_npg; k++)
        if (g_sw_pg[k] == pa)
            return;
    if (g_sw_npg < 16u)
        g_sw_pg[g_sw_npg++] = pa;
    else
        g_sw_state = -1;    // more than expected: give up on the window handling
}

// the L1 table's pages and, for every VA the guest maps it at, the array 0x80000 above
static void sw_pages(void)
{
    uint32_t ttb = g_cp.ttbr & 0xFFFFC000u, i, j, l1, e, va, p, n = 0;
    int ok = 1;

    g_sw_ttb = ttb;
    g_sw_npg = 0;
    for (p = 0; p < 4u; p++)
        sw_add(ttb + p * 0x1000u);
    for (i = 0; i < 4096u && g_sw_state > 0; i++) {
        l1 = gpa_rd32(ttb + i * 4u, &ok);
        if (!ok)
            break;
        if ((l1 & 3u) == 3u)
            g_sw_state = -1;        // a fine table: not expected on EKA1
        for (j = 0; j < 256u && ((l1 & 3u) == 1u || j == 0); j++) {
            va = ~0u;
            if ((l1 & 3u) == 2u) {
                if ((l1 & 0xFFF00000u) == (ttb & 0xFFF00000u))
                    va = i << 20 | (ttb & 0xFFFFFu);
            } else if ((l1 & 3u) == 1u) {
                e = gpa_rd32((l1 & 0xFFFFFC00u) + j * 4u, &ok);
                if (((e & 3u) == 2u && (e & 0xFFFFF000u) == ttb) ||
                    ((e & 3u) == 1u && ((e & 0xFFFF0000u) | (j & 15u) << 12) == ttb))
                    va = i << 20 | j << 12;
            }
            if (va == ~0u)
                continue;
            n++;
            for (p = 0; p < 4u; p++) {
                uint32_t pa = gtrans(va + 0x80000u + p * 0x1000u);
                if (pa == ~0u)
                    g_sw_state = -1;
                else
                    sw_add(pa);
            }
        }
    }
    if (!n)
        g_sw_state = -1;            // the L1 table not mapped anywhere: the window cannot be what we think
    logt("shadow: switch window pages for L1 table %08x: %u mappings, %u pages%s", ttb, n, g_sw_npg,
         g_sw_state > 0 ? "" : " (window handling off)");
}

static int sw_check(void)
{
    uint32_t k, pa;
    int ok = 1;

    if (g_sw_state)
        return g_sw_state > 0;
    g_sw_state = 1;
    for (k = 0; k < sizeof g_sw_code / sizeof g_sw_code[0]; k++) {
        pa = gtrans(g_sw_code[k][0]);
        if (pa == ~0u || gpa_rd32(pa, &ok) != g_sw_code[k][1] || !ok)
            g_sw_state = -1;
    }
    logf("shadow: process switch window %s", g_sw_state > 0 ? "known (L1 table pages only)" : "not this ROM");
    return g_sw_state > 0;
}

// the pages the window may have written are checked at the next flush
static void sw_mark(void)
{
    uint32_t k, o;

    static uint32_t n;

    // again when the L1 table moves, and now and then (the array's mapping is the kernel's, but cheap to recheck)
    if ((g_cp.ttbr & 0xFFFFC000u) != g_sw_ttb || !g_sw_npg || !(++n & 0x3FFFu))
        sw_pages();
    for (k = 0; k < g_sw_npg; k++)
        if (pt_page(g_sw_pg[k])) {
            o = g_sw_pg[k] - PL_SDRAM_GPA;
            pt_flag(g_ptdirty, o);
        }
}

static uint32_t g_sw_dacr;      // the DACR the window opened with

// g_ptmgr (cleared) from scratch: the watched pages in a domain that is Manager now (not the switch window's)
static void pt_mgr_now(void)
{
    uint32_t k, o, dacr = g_cp.dacr;

    if (g_sw_open)
        dacr &= ~0x30u;
    for (k = 0; k < g_ptp_n; k++)
        if ((dacr >> (2u * g_ptp[k].dom) & 3u) == 3u) {
            o = g_ptp[k].gpa - PL_SDRAM_GPA;
            pt_flag(g_ptmgr, o);
        }
}

// a DACR write outside the switch window: watched pages in Manager domains are checked at every flush while
// such a DACR is in force, and at the flush after it ends
static void pt_dacr_general(uint32_t dacr)
{
    uint32_t k, pc = ST->guest_pc, any = 0, j;

    for (k = 0; k < g_ptp_n; k++)
        if ((dacr >> (2u * g_ptp[k].dom) & 3u) == 3u) {
            any = 1;
            pt_mgr_(g_ptp[k].gpa, 2);
        }
    if (any) {
        for (j = 0; j < 8u && g_dw_n[j] && g_dw_pc[j] != pc; j++)
            ;
        if (j < 8u) {
            g_dw_pc[j] = pc;
            g_dw_dacr[j] = dacr;
            g_dw_n[j]++;
        }
    }
}

static void pt_dacr(uint32_t dacr)
{
    uint32_t pc = ST->guest_pc;

    if (pc == SW_OPEN && sw_check()) {
        g_sw_open = 1;
        g_sw_dacr = dacr;
        sw_mark();
        if (g_sw_state > 0) {
            pt_dacr_general(dacr & ~0x30u);     // domain 2 is the window's; other Manager domains as usual
            return;
        }
        g_sw_open = 0;
    }
    if (g_sw_open) {
        sw_mark();
        if (g_sw_state <= 0)
            g_sw_open = 0;              // the recheck found something unexpected: as a general window
    }
    if (g_sw_open) {
        if ((pc == 0x50011224u || pc == 0x50011240u) && dacr == g_sw_dacr) {
            pt_dacr_general(dacr & ~0x30u);     // back into the window from an IRQ
            return;
        }
        if (pc != 0x50011268u)                  // out to an IRQ with the kernel DACR: the window waits
            g_sw_open = 0;
    }
    pt_dacr_general(dacr);
}

static void shadow_drop_all_(void)
{
    uint32_t i, b;

    // only the cleared entries' cache lines go to DDR for the walker
    for (i = 0; i < 4096u / 32u; i++) {
        while (g_touched[i]) {
            b = (uint32_t)__builtin_ctz(g_touched[i]);
            g_touched[i] &= ~(1u << b);
            g_tt[i * 32u + b] = 0;
            dsb();
            MCR15(0, 7, 10, 1, (uint32_t)&g_tt[i * 32u + b]);
        }
    }
    for (i = 0; i < g_pool_used; i++) {
        pool_unkey(i);
        pb_remove(i);
        g_pool_ref[i] = 0;
    }
    for (i = 0; i < PT_WORDS; i++)
        g_ptdirty[i] = g_ptmgr[i] = g_ptevict[i] = 0;
    for (i = 0; i < sizeof g_pt_any / sizeof g_pt_any[0]; i++)
        g_pt_any[i] = 0;
    g_sw_open = 0;
    g_ptp_n = 0;
    g_pt_new = 0;
    g_pool_used = 0;
    g_nfree = 0;
    tlb_all();
    ST->traps[N70T_DROP]++;
}

// a zeroed pool table, its lines in DDR for the walker (a reused one still holds old entries there)
static uint32_t pool_alloc(void)
{
    uint32_t k = 0, n;
    volatile uint32_t *t;

    if (g_nfree) {
        k = g_pool_free[--g_nfree];
    } else if (g_pool_used < PL_L2POOL_N) {
        k = g_pool_used++;
    } else {
        for (n = 0; n < PL_L2POOL_N; n++) {
            k = g_evict++ % PL_L2POOL_N;
            if (!g_pool_ref[k] && g_pool_key[k])
                break;
        }
        if (n == PL_L2POOL_N) {
            shadow_drop_all();
            k = g_pool_used++;
        } else {
            pool_unkey(k);
        }
    }
    t = (volatile uint32_t *)MON_VA_OF(PL_L2POOL_BASE + k * 0x400u);
    for (n = 0; n < 256u; n++)
        t[n] = 0;
    dsb();
    for (n = 0; n < 0x400u; n += 32u)
        MCR15(0, 7, 10, 1, (uint32_t)t + n);
    dsb();
    g_pool_ref[k] = 0;
    g_pool_key[k] = 0;
    return k;
}

// one guest L1 entry j after a flush: unchanged keeps the shadow entry, else relink a kept table or drop it
static uint32_t l1_check(uint32_t j)
{
    uint32_t e = g_tt[j], cur;
    int ok = 1, k;

    cur = gpa_rd32((g_cp.ttbr & 0xFFFFC000u) + j * 4u, &ok);
    if (e && ok && cur == g_gl1[j] && (cur & 3u) != 3u)
        return 0;
    if ((e & 3u) == 1u)
        pool_unref(tab_of(e));
    if (ok && (k = pool_find(cur)) >= 0) {
        mb_link(j, (uint32_t)k, (cur >> 5 & 15u) << 5);
        g_gl1[j] = cur;
        g_st_relink++;
        return 1;
    }
    g_tt[j] = 0;
    dsb();
    MCR15(0, 7, 10, 1, (uint32_t)&g_tt[j]);
    g_touched[j / 32u] &= ~(1u << (j % 32u));
    return 1;
}

// A guest TLB flush (EKA1: every switch to a moving process, which rewrites the L1 entries of the run area).
// Dropping the whole shadow made the guest refault its working set after each switch; only entries made from
// page-table pages the guest wrote since are checked: kept when their guest descriptors are unchanged, relinked
// to the table kept for a new coarse table, or dropped.
// one watched page after a flush: its L1 entries and the coarse tables in it checked, its watch-list entries
// read-only again. Bit 0: a shadow entry went; bit 1: a writable mapping of it was protected again.
static uint32_t pt_protect(uint32_t gpa)
{
    uint32_t k, changed = 0;

    for (k = 0; k < g_ptp_n; k++) {
        if (g_ptp[k].gpa != gpa)
            continue;
        uint32_t e = *g_ptp[k].pte;
        if ((e & 0xFFFFF003u) != (g_ptp[k].page & 0xFFFFF003u) || (e & 0x200u))
            continue;
        *g_ptp[k].pte = e | 0x200u;
        dsb();
        MCR15(0, 7, 10, 1, (uint32_t)g_ptp[k].pte);
        changed |= 2u;
    }
    return changed;
}

// protect 0: the caller protects the page's watch-list entries itself (one pass for all checked pages)
static uint32_t pt_page_check(uint32_t gpa, uint32_t ttb, int protect)
{
    uint32_t j, k, k1, changed = 0;

    g_st_ptw++;
    // L1 entries in the page
    uint32_t ts = pf_t0();
    if (gpa - ttb < 0x4000u) {
        uint32_t j0 = (gpa - ttb) >> 2, cur;
        const volatile uint32_t *gl1 = (const volatile uint32_t *)MON_VA_OF(gpa_host(gpa)) - j0;
        for (j = j0; j < j0 + 1024u; j += 32u) {
            uint32_t t = g_touched[j / 32u];
            while (t) {
                uint32_t bb = (uint32_t)__builtin_ctz(t);
                t &= t - 1u;
                cur = gl1[j + bb];
                if (cur != g_gl1[j + bb] || (cur & 3u) == 3u)   // nearly all are unchanged
                    changed |= l1_check(j + bb);
            }
        }
    }
    sub_add(PS_FL_L1, ts);
    ts = pf_t0();
    // coarse tables in the page
    if (gpa - PL_SDRAM_GPA < PL_SDRAM_SIZE)
        for (k1 = g_pb_head[(gpa - PL_SDRAM_GPA) >> 12]; k1; k1 = g_pb_next[k1 - 1u]) {
            k = k1 - 1u;
            if (g_pool_ref[k] || g_pool_key[k]) {
                uint32_t tc = pf_t0();
                changed |= (uint32_t)pool_check(k, g_pool_base[k]);
                sub_add(PS_FL_COMPARE, tc);
                g_psub[PS_FL_TABLE_N]++;
            }
        }
    sub_add(PS_FL_TABLES, ts);
    if (protect) {
        ts = pf_t0();
        changed |= pt_protect(gpa);
        sub_add(PS_FL_PROTECT, ts);
    }
    return changed;
}

// audit (N70CMD_PTAUDIT): every flush also checks the watched pages the dirty/manager/evict masks left out, and
// logs each one whose guest descriptors had changed (a write the optimized flush would have missed)
static uint32_t g_pt_audit, g_pt_audit_hits, g_pt_audit_logged;

void guest_pt_audit(uint32_t on)
{
    g_pt_audit = on;
    logf("pt audit %s (%u missed changes so far)", on ? "on" : "off", g_pt_audit_hits);
}

// the pages of map word w: those marked since the last flush are checked; the first 32 go to pg, for one protect
// pass over all of them (beyond that each is protected here)
static uint32_t pt_word_check(uint32_t w, uint32_t ttb, uint32_t *pg, uint32_t *npg)
{
    uint32_t m0 = g_ptdirty[w] | g_ptmgr[w] | g_ptevict[w];
    uint32_t m, gpa, changed = 0;

    for (m = m0; m; m &= m - 1u) {
        gpa = PL_SDRAM_GPA + ((w * 32u + (uint32_t)__builtin_ctz(m)) << 12);
        changed |= pt_page_check(gpa, ttb, *npg >= 32u);
        if (*npg < 32u)
            pg[*npg] = gpa;
        ++*npg;
    }
    g_ptdirty[w] = g_ptmgr[w] = 0;
    if (g_ptevict[w])
        g_pt_any[w / 32u] |= 1u << (w & 31u);     // stays: checked at every flush
    if (g_pt_audit)
        for (m = g_ptpg[w] & ~m0; m; m &= m - 1u) {
            gpa = PL_SDRAM_GPA + ((w * 32u + (uint32_t)__builtin_ctz(m)) << 12);
            uint32_t r = pt_page_check(gpa, ttb, 1);
            if (r) {
                changed = 1;
                g_pt_audit_hits++;
                if (g_pt_audit_logged < 64u) {
                    g_pt_audit_logged++;
                    logf("pt audit: %s in %08x (pc %08x dacr %08x ttb %08x sw %d)",
                         r & 1u ? "missed change" : "writable, not dirty", gpa,
                         ST->guest_pc, g_cp.dacr, ttb, g_sw_open);
                }
            }
        }
    return changed;
}

static void shadow_revalidate(void)
{
    uint32_t w, s, any, ttb = g_cp.ttbr & 0xFFFFC000u, changed = 0, pg[32], npg, k;

    if (!(g_cp.control & 1u) || g_pt_new) {
        shadow_drop_all();
        return;
    }
    g_pass++;
    g_st_reval++;
    npg = 0;
    for (s = 0; s < sizeof g_pt_any / sizeof g_pt_any[0]; s++) {
        any = g_pt_audit ? ~0u : g_pt_any[s];
        g_pt_any[s] = 0;
        for (; any; any &= any - 1u) {
            w = s * 32u + (uint32_t)__builtin_ctz(any);
            if (w < PT_WORDS)
                changed |= pt_word_check(w, ttb, pg, &npg);
        }
    }
    // every page was checked now: from here on only pages whose domain is Manager in the DACR in force can be
    // written behind the protection (per page: one domain that is always Manager must not keep the others in)
    pt_mgr_now();
    uint32_t ts = pf_t0();
    // the checked pages' watch-list entries read-only again, in one pass over the list
    if (npg)
        for (k = 0; k < g_ptp_n; k++) {
            uint32_t e, i;
            for (i = 0; i < npg && i < 32u && pg[i] != g_ptp[k].gpa; i++)
                ;
            if (i == npg || i == 32u)
                continue;
            e = *g_ptp[k].pte;
            if ((e & 0xFFFFF003u) != (g_ptp[k].page & 0xFFFFF003u) || (e & 0x200u))
                continue;
            *g_ptp[k].pte = e | 0x200u;
            dsb();
            MCR15(0, 7, 10, 1, (uint32_t)g_ptp[k].pte);
            changed |= 2u;
        }
    sub_add(PS_FL_PROTECT, ts);
    ts = pf_t0();
    if (changed)
        tlb_all();
    sub_add(PS_FL_TLB, ts);
}

void guest_shadow_stats(void)
{
    {
        uint32_t w, n = 0, nl = 0;
        for (w = 0; w < PT_PAGES / 32u; w++)
            n += (uint32_t)__builtin_popcount(g_ptmgr[w]);
        for (w = 0; w < PT_PAGES / 32u; w++)
            nl += (uint32_t)__builtin_popcount(g_ptpg[w]);
        logf("shadow: %u of %u pt pages always checked; new since: at fill %u, evicted %u, dacr %u; watch list %u",
             n, nl, g_mgr_why[0], g_mgr_why[1], g_mgr_why[2], g_ptp_n);
        uint32_t ttb = g_cp.ttbr & 0xFFFFC000u, k, c, shown = 0;
        for (w = 0; w < PT_PAGES / 32u && shown < 24u; w++)
            for (uint32_t m = g_ptmgr[w]; m && shown < 24u; m &= m - 1u) {
                uint32_t gpa = PL_SDRAM_GPA + ((w * 32u + (uint32_t)__builtin_ctz(m)) << 12);
                for (k = c = 0; k < g_pool_used; k++)
                    if (g_pool_base[k] - gpa < 0x1000u && (g_pool_ref[k] || g_pool_key[k]))
                        c++;
                uint32_t dm = 0, va = 0;
                for (k = 0; k < g_ptp_n; k++)
                    if (g_ptp[k].gpa == gpa) {
                        dm |= 1u << g_ptp[k].dom;
                        va = (uint32_t)g_ptp[k].pte;
                    }
                logf("shadow:   mgr page %08x%s, %u tables, domains %04x, pte %08x", gpa,
                     gpa - ttb < 0x4000u ? " (L1 table)" : "", c, dm, va);
                shown++;
            }
        for (k = 0; k < 8u && g_dw_n[k]; k++)
            logf("shadow:   manager dacr write at %08x: %u (last %08x)", g_dw_pc[k], g_dw_n[k], g_dw_dacr[k]);
        for (k = 0; k < 8u; k++)
            g_dw_n[k] = 0;
        g_mgr_why[0] = g_mgr_why[1] = g_mgr_why[2] = 0;
    }
    logf("shadow: %u pt pages checked, %u paired flushes skipped; %u cache range loops in one trap; %u relinks "
         "unchecked (clean page)", g_st_ptw, g_st_flskip, g_st_range, g_st_relink_skip);
    g_st_ptw = g_st_flskip = g_st_range = g_st_relink_skip = 0;
    if (g_st_nf || g_st_nf_slow)
        logf("nand: %u blocks read fast, %u by the phone's loop", g_st_nf, g_st_nf_slow);
    g_st_nf = g_st_nf_slow = 0;
    logf("shadow: %u flushes, %u tables relinked, %u new, %u in use, %u free; %u entries zeroed; faults sect-tr %u "
         "page-tr %u perm %u dom %u", g_st_reval, g_st_relink, g_st_new, g_pool_used, g_nfree, g_st_zero, g_st_ft[0],
         g_st_ft[1], g_st_ft[2], g_st_ft[3]);
    g_st_reval = g_st_relink = g_st_new = g_st_zero = g_st_ft[0] = g_st_ft[1] = g_st_ft[2] = g_st_ft[3] = 0;
}

static void shadow_drop_mva(uint32_t va)
{
    uint32_t i = va >> 20, e = g_tt[i], shared = 0;
    volatile uint32_t *t;

    if (in_window(va) || !e)
        return;
    if ((e & 3u) == 1u) {
        t = (volatile uint32_t *)MON_VA_OF(e & 0xFFFFFC00u);
        t[va >> 12 & 0xFFu] = 0;
        tt_sync(&t[va >> 12 & 0xFFu]);
        shared = g_pool_ref[tab_of(e)] > 1u;
    } else {
        g_tt[i] = 0;
        tt_sync(&g_tt[i]);
    }
    if (shared) {
        tlb_all();      // the entry also served another MB
        return;
    }
    dsb();
    MCR15(0, 8, 7, 1, va & 0xFFFFF000u);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
}

static void __attribute__((noreturn)) gfatal(uint32_t kind, uint32_t a, uint32_t b);

enum { F_OK = 0, F_IO = 1, F_FAULT = 2, F_EMUL = 3 };

// make va accessible natively, or say why not; *fsr gets the guest FSR for F_FAULT, *pa the guest PA for F_IO
// Guest pages that are not write-back (C and B both set) there: the ARM926 kernel writes code into them (SecPdd's
// trampoline) and runs it without cleaning, as its writes go to memory. Here every page is write-back and the A9's
// instruction fetch does not see L1 D, so such pages are W^X: a data fill maps them execute-never; an instruction
// fetch cleans the page, invalidates the I-cache and maps it read-only and executable; a write maps it back.
static uint32_t g_wx_n;

static uint32_t gr_get(uint32_t mode, unsigned n);

static int shadow_fill(uint32_t va, int write, int user, int exec, uint32_t *fsr, uint32_t *pa)
{
    struct gw w;
    uint32_t f = gwalk(va, write, user, &w), host, ap, i = va >> 20, e, page, dom, pk, wx;
    volatile uint32_t *t;

    if (f) {
        *fsr = f;
        return F_FAULT;
    }
    *pa = w.pa;
    host = gpa_host(w.pa);
    if (host == G_NONE && !dev_fpga_page(w.pa))
        return F_IO;
    ap = native_ap(&w);
    if (ap == 8u || (!w.uniform && exec))
        gfatal(N70_FK_SHADOW, va, w.ap | w.uniform << 8);
    if (!w.uniform)
        return F_EMUL;      // the 1 KB subpages differ in access, which the A9 cannot map: each data access traps
    if (in_window(va))
        gfatal(N70_FK_WINDOW, va, w.pa);
    wx = host != G_NONE && w.cb != 3u;
    if (wx && w.dmode == 3u && (g_cp.control & 1u) && va >> 20 != 0x410u) {
        static uint32_t n;
        // the A9 ignores execute-never in a Manager domain: code written there would run uncleaned. The only such
        // pages seen are the kernel's page tables and their info array (0x410xxxxx), which never run
        if (n++ < 8u)
            logf("wx: page %08x (pa %08x, cb %u) is in Manager domain %u", va, w.pa, w.cb, w.dom);
    }
    if (g_cp.control & 1u) {
        pt_mark((g_cp.ttbr & 0xFFFFC000u) + (va >> 20) * 4u);
        if ((w.l1 & 3u) == 1u)
            pt_mark(w.l1 & 0xFFFFFC00u);
    }
    if (wx && exec) {
        uint32_t a;
        dsb();
        for (a = MON_VA_OF(host & ~0xFFFu); a < MON_VA_OF(host & ~0xFFFu) + 0x1000u; a += 32u)
            MCR15(0, 7, 10, 1, a);          // DCCMVAC
        dsb();
        MCR15(0, 7, 5, 0, 0);
        MCR15(0, 7, 5, 6, 0);
        dsb();
        isb();
        if (ap >= 1u && ap <= 3u)
            ap = ap == 1u ? 5u : 7u;
        g_wx_n++;
        if (g_wx_n <= 16u || !(g_wx_n & (g_wx_n - 1u)))
            logt("wx: exec %08x (pa %08x, cb %u) flip #%u", va, w.pa, w.cb, g_wx_n);
    }
    e = g_tt[i];
    dom = w.dom << 5;
    if ((e & 3u) == 1u && (e & 0x1E0u) != dom) {
        // the guest's L1 entry for this MB changed domain without a drop: retag the table
        g_tt[i] = e = (e & ~0x1E0u) | dom;
        g_pool_dom[tab_of(e)] = (uint8_t)w.dom;
        tt_sync(&g_tt[i]);
        tlb_all();
    }
    g_gl1[i] = w.l1;
    if (host != G_NONE && w.sect && !wx && gsec_ram(w.pa) && (!e || (e & 3u) == 2u) &&
        !((w.pa & 0xFFF00000u) - PL_SDRAM_GPA < PL_SDRAM_SIZE && g_pt_mb[((w.pa & 0xFFF00000u) - PL_SDRAM_GPA) >> 20])) {
        g_tt[i] = (host & 0xFFF00000u) | D_SECT | dom | (ap & 3u) << 10 | (ap >> 2) << 15;
        tt_sync(&g_tt[i]);
    } else {
        if ((e & 3u) != 1u) {
            if (e) {
                // a section from MMU-off identity or a guest section over non-RAM pages: split it
                g_tt[i] = 0;
                tt_sync(&g_tt[i]);
                tlb_all();
            }
            int kk;
            g_pass++;
            kk = pool_find(w.l1);
            if (kk >= 0) {
                pk = (uint32_t)kk;
                g_st_relink++;
            } else {
                uint32_t gb = (w.l1 & 0xFFFFFC00u) - PL_SDRAM_GPA;
                pk = pool_alloc();
                g_pool_dom[pk] = (uint8_t)w.dom;
                pb_set(pk, (w.l1 & 3u) == 1u ? (w.l1 & 0xFFFFFC00u) : 0);
                if ((w.l1 & 3u) == 1u && gb < PL_SDRAM_SIZE && g_gmap[gb >> 10] == GMAP_NONE) {
                    g_gmap[gb >> 10] = (uint16_t)pk;
                    g_pool_key[pk] = (w.l1 & 0xFFFFFC00u) | 1u;
                }
                g_st_new++;
            }
            mb_link(i, pk, dom);
            e = g_tt[i];
        }
        t = (volatile uint32_t *)MON_VA_OF(e & 0xFFFFFC00u);
        if (host == G_NONE)
            page = (PL_FPGA_PA + (w.pa & 0x000FF000u)) | D_SMALL_DEV;
        else
            page = (gpa_host(w.pa & ~0xFFFu) & 0xFFFFF000u) | D_SMALL | (wx && !exec ? 1u : 0u);
        page |= (ap & 3u) << 4 | (ap >> 2) << 9;
        if (host != G_NONE && pt_page(w.pa)) {
            uint32_t o = (w.pa & ~0xFFFu) - PL_SDRAM_GPA;
            if (write)
                pt_flag(g_ptdirty, o);
            else
                page |= 0x200u;
            pt_note(&t[va >> 12 & 0xFFu], page, w.pa & ~0xFFFu, w.dom);
        }
        t[va >> 12 & 0xFFu] = page;
        tt_sync(&t[va >> 12 & 0xFFu]);
        g_gl2[((e & 0xFFFFFC00u) - PL_L2POOL_BASE) / 4u + (va >> 12 & 0xFFu)] = w.l2;
    }
    g_touched[i / 32u] |= 1u << (i % 32u);
    if (wx && exec) {
        tlb_all();      // made read-only: no other MB sharing the table may keep it writable in the TLB
        ST->traps[N70T_FILL]++;
        return F_OK;
    }
    // a new entry where the A9 had none (faults are not cached): no branch predictor flush; every removal does one
    dsb();
    MCR15(0, 8, 7, 1, va & 0xFFFFF000u);
    dsb();
    isb();
    ST->traps[N70T_FILL]++;
    return F_OK;
}

// ---------------------------------------------------------------- guest registers

static uint32_t gr_get(uint32_t mode, unsigned n)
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

static void gr_set(uint32_t mode, unsigned n, uint32_t v)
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

static uint32_t ld_get(void *c, unsigned mode, unsigned n) { (void)c; return gr_get(mode, n); }
static void ld_set(void *c, unsigned mode, unsigned n, uint32_t v) { (void)c; gr_set(mode, n, v); }

static uint32_t g_epc;      // pc of the instruction being emulated (for the I/O log)

static uint32_t ld_mem(void *c, uint32_t va, unsigned size, int write, int user, uint32_t *data)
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
        if (pt_page(pa))
            pt_flag(g_ptdirty, pa - PL_SDRAM_GPA);
        for (i = 0; i < size; i++)
            *(volatile uint8_t *)MON_VA_OF(gpa_host(pa + i)) = (uint8_t)(*data >> (8u * i));
    } else {
        *data = 0;
        for (i = 0; i < size; i++)
            *data |= (uint32_t)*(volatile uint8_t *)MON_VA_OF(gpa_host(pa + i)) << (8u * i);
    }
    return 0;
}

static uint32_t guest_fetch(uint32_t pc, int thumb, int *ok)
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
        MCR15(0, 3, 0, 0, 0xC0000001u);     // DACR_MON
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

// ---------------------------------------------------------------- traps

static void __attribute__((noreturn)) gfatal(uint32_t kind, uint32_t a, uint32_t b)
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
    logf("FATAL kind %u at guest pc %08x: %08x %08x (ctrl %08x ttbr %08x)", kind, r->pc, a, b, g_cp.control,
         g_cp.ttbr);
    park(N70ST_PARK_FATAL);
}

extern uint32_t svc_vec;
extern char svc_stub[];
static uint32_t g_svc_left, g_svc_all, g_svc_armed, g_svc_quiet;

// bit 30 of N70CMD_SVCLOG: start the log (every process) at the next wallet list reply (ssi.c)
void guest_svc_wallet(void)
{
    uint32_t n = g_svc_armed;

    if (!n)
        return;
    g_svc_armed = 0;
    g_svc_left = n;
    g_svc_all = 2u;
    svc_vec = (uint32_t)svc_stub;
    dsb();
    logf("svc log: armed log starts, %u calls, every process", n);
}

static uint32_t g_gvbase;

static void set_vectors(uint32_t base)
{
    g_gvbase = base;
    fwd_und = base + 0x04u;
    fwd_svc = base + 0x08u;
    svc_vec = g_svc_left ? (uint32_t)svc_stub : fwd_svc;
    fwd_pabt_t = base + 0x0Cu;
    fwd_dabt = base + 0x10u;
    fwd_irq = base + 0x18u;
    dcache_clean_all();
}

static void publish_mmu(void)
{
    ST->g_ctrl = g_cp.control;
    ST->g_ttbr = g_cp.ttbr;
    ST->g_dacr = g_cp.dacr;
}

static uint32_t gva_rd32(uint32_t va, int *ok);
static uint32_t code_host(uint32_t pc);
static void code_write(uint32_t host, uint32_t insn);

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
        if (!ok || (w & 0xFFF000F0u) != 0xE1200070u)
            continue;
        i = (w >> 8 & 0xFFFu) << 4 | (w & 0xFu);
        if (i >= g_npatch)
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
    MCR15(0, 7, 5, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
    logf("abort handler at %08x: %u FSR/FAR reads run natively", h, n);
}

static void shadow_fill_space(void)
{
    uint32_t ttb = g_cp.ttbr & 0xFFFFC000u, i, j, l1, l2, va, nf = 0, fsr, pa, t0 = gt_lo(), full = 0;
    struct gw w;
    int ok;

    if (!(g_cp.control & 1u))
        return;
    for (i = 0; i < 4096u && !full; i++) {
        ok = 1;
        l1 = gpa_rd32(ttb + 4u * i, &ok);
        if (!ok || !(l1 & 3u))
            continue;
        for (j = 0; j < ((l1 & 3u) == 2u ? 1u : 256u); j++) {
            va = i << 20 | j << 12;
            if ((l1 & 3u) != 2u) {
                ok = 1;
                l2 = gpa_rd32((l1 & 3u) == 1u ? (l1 & 0xFFFFFC00u) + 4u * j : (l1 & 0xFFFFF000u) + 16u * j, &ok);
                if (!ok || !(l2 & 3u))
                    continue;
            }
            if (in_window(va))
                continue;
            if (!g_nfree && g_pool_used >= PL_L2POOL_N - 16u) {
                full = 1;                           // a drop on the way would undo it all
                break;
            }
            if (gwalk(va, 0, 0, &w) || gpa_host(w.pa) == G_NONE || native_ap(&w) == 8u || !w.uniform)
                continue;                           // no access, I/O, mixed subpages: left to traps
            if (shadow_fill(va, 0, 0, 0, &fsr, &pa) == F_OK)
                nf++;
        }
    }
    if (g_abt_entries <= 8u || !(g_abt_entries & (g_abt_entries - 1u)))
        logf("abort #%u: %u pages put in the shadow tables in %u us%s", g_abt_entries, nf, (gt_lo() - t0) / 200u,
             full ? " (shadow pool full: stopped)" : "");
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
    shadow_fill_space();
    MCR15(0, 5, 0, 0, g_cp.fsr);            // what the handler's native reads return
    MCR15(0, 6, 0, 0, g_cp.far);
    // the first ones and then every power of two: enough to find an abort loop without flooding the log
    if (c <= 32u || !(c & (c - 1u)))
        logf("guest %s #%u: pc %08x fsr %03x far %08x cpsr %08x", pabt ? "pabt" : "dabt", c, g_f ? g_f->lr - (pabt ? 4u : 8u) : 0,
             fsr, far, g_f ? g_f->spsr : 0);
    // a user-mode abort: its registers and the words at r0, r1 and the user sp (heap cells, the caller)
    if (g_f && c <= 4u && (g_f->spsr & 0x1Fu) == 0x10u) {
        uint32_t *r = g_f->r, k, j, a, v[8];
        int ok;
        logf("  r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x", r[0], r[1], r[2], r[3], r[4], r[5], r[6]);
        logf("  r7 %08x r8 %08x r9 %08x r10 %08x r11 %08x r12 %08x usp %08x ulr %08x ttb %08x", r[7], r[8], r[9],
             r[10], r[11], r[12], gr_get(MODE_USR, 13), gr_get(MODE_USR, 14), g_cp.ttbr);
        for (j = 0; j < 4u; j++) {
            a = j == 3u ? gr_get(MODE_USR, 13) : j == 2u ? r[10] : r[j];
            for (k = 0; k < 8u; k++) {
                ok = 1;
                v[k] = gva_rd32((a & ~3u) + 4u * k, &ok);
                if (!ok)
                    v[k] = 0xDEADDEADu;
            }
            logf("  [%s %08x] %08x %08x %08x %08x %08x %08x %08x %08x", j == 3u ? "sp" : j == 2u ? "r10" : j ? "r1" : "r0",
                 a, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
        }
    }
    return 1;
}

static uint32_t g_gdacr_old;
uint32_t g_fl_total, g_fl_real;

// a guest clean / invalidate of one D-cache line by MVA: clean it (never discard: memory is coherent here) through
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
    MCR15(0, 7, 10, 1, MON_VA_OF(host));    // DCCMVAC
    dsb();
}

// the guest instruction at va (1), read through the guest's tables
static int guest_insn(uint32_t va, uint32_t *insn)
{
    struct gw w;
    int ok = 1;

    if (gwalk(va, 0, 0, &w))
        return 0;
    *insn = gpa_rd32(w.pa, &ok);
    return ok;
}

// profile: count and time of each CP15 action kind, logged with prof (guest_cp15_stats)
static uint32_t g_cpk_n[24], g_cpk_t[24];

// Patches by discovery path: range sync, or search of all RAM (whole I-cache sync, JIT switched off).
static uint32_t g_jfix_hits[2], g_imball_n, g_imball_t, g_imball_scans;
static int jfix_image_sync(void);
static uint32_t g_imblog;          // N70CMD_IMBLOG (below)

static uint32_t g_site_n[256], g_site_pc[256];

void guest_cp15_stats(void)
{
    uint32_t k, j, best, bi;

    // the busiest CP15 sites of these 5 s (profile)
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
        logf("prof   cp15 site %08x: %u", g_site_pc[bi], best);
        g_site_n[bi] = 0;
    }
    for (k = 0; k < 256u; k++)
        g_site_n[k] = 0;

    for (k = 0; k < 24u; k++)
        if (g_cpk_n[k])
            logf("prof   cp15 kind %u: %u, %u us per 5 s", k, g_cpk_n[k], g_cpk_t[k] / 200u);
    for (k = 0; k < 24u; k++)
        g_cpk_n[k] = g_cpk_t[k] = 0;
}

static void cp15_apply_(uint32_t k, uint32_t a, uint32_t pc);

static void cp15_apply(const struct cp15_result *r, uint32_t pc)
{
    uint32_t i;

    for (i = 0; i < r->nact; i++) {
        uint32_t k = r->act[i].kind, ts = pf_t0();
        cp15_apply_(k, r->act[i].arg, pc);
        if (g_prof && k < 24u) {
            g_cpk_n[k]++;
            g_cpk_t[k] += gt_lo() - ts;
        }
    }
    publish_mmu();
}

static void swt_wfi(uint32_t slept);

static void cp15_apply_(uint32_t k, uint32_t a, uint32_t pc)
{
    {

        switch (k) {
        case CP15_ACT_MMU_MODE:
            logt("guest MMU %s at %08x (ttbr %08x dacr %08x)", a ? "on" : "off", pc, g_cp.ttbr, g_cp.dacr);
            shadow_drop_all();
            // SecPdd copies code and runs it with the MMU off (0x5993xxxx, at PA 0x100fexxx): on the ARM926 its
            // writes reach memory uncached or by its own cleans, so make everything the guest wrote fetchable
            // (rare: boot and SecPdd's calls)
            dcache_clean_all();
            MCR15(0, 7, 5, 0, 0);
            MCR15(0, 7, 5, 6, 0);
            dsb();
            isb();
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
        case CP15_ACT_SHADOW_DROP_ALL: {
            // EKA1 flushes the I-TLB and the D-TLB with two instructions ('mcrne c8, c5, 0; tst; mcrne c8, c6,
            // 0' at every process switch). The second has nothing to check when no trap came in between and the
            // instructions between them cannot store (a page-table write in a Manager domain does not trap)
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
            break;
        }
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
            // there before. (Written through a non-cacheable guest mapping, code needs no clean: shadow_fill's W^X flip)
            dcache_clean_all();
            break;
        case CP15_ACT_IMB_MVA:
            // one I-cache line (Symbian's IMB_Range loops over every line, after cleaning each D line): clean
            // that D line again and invalidate the whole I-cache, which costs far less than cleaning all of D
            // for each line
            if (!(a & 0xFC0u))
                jfix_range(a, 4u);              // once per page, at its first line
            clean_line(a);
            MCR15(0, 7, 5, 0, 0);
            MCR15(0, 7, 5, 6, 0);
            dsb();
            isb();
            break;
        case CP15_ACT_IMB_ALL:
            g_imball_n++;
            if (g_imblog) {
                uint32_t u[2];
                g_imblog--;
                guest_user_sample(u, 0);
                logf("imb all at %08x lr %08x sp %08x", pc, u[0], u[1]);
            }
            if (jfix_image_sync()) {
                uint32_t t = gt_lo();
                g_imball_scans++;
                jfix_all();
                g_imball_t += gt_lo() - t;
            }
            dcache_clean_all();
            MCR15(0, 7, 5, 0, 0);
            MCR15(0, 7, 5, 6, 0);
            dsb();
            isb();
            break;
        case CP15_ACT_DRAIN:
            dsb();
            break;
        case CP15_ACT_WFI:
            // idle: sleep until the guest has an interrupt (an ARM926 WFI wakes on a pending IRQ or FIQ even
            // with CPSR I set). Core 1's own interrupts on the way (the monitor tick, every 100 us under the
            // speed limit) are served here without ending the wait, so the phone's idle code never sees a
            // wake with nothing pending.
            dev_advance();
            if (!dev_irq()) {
                uint32_t w0 = g_prof == 3u ? dev_tr_t() : 0, s0 = gt_lo();
                uint32_t sleep_start = g_prof == N70_PROF_FRAME ? gt_lo() : 0;
                g_guest_idle = 1u;
                do {
                    timer_arm();
                    dsb();
                    __asm__ volatile("wfi");
                } while (!mon_wfi_wake(pc, g_f->spsr));
                g_guest_idle = 0;
                if (g_prof == N70_PROF_FRAME)
                    g_frame_idle += gt_lo() - sleep_start;
                if (g_prof == 3u)
                    dev_tr_wfi(w0, dev_tr_t());
                swt_wfi(gt_lo() - s0);
            }
            ST->traps[N70T_WFI]++;
            break;
        case CP15_ACT_CLEAN_D_MVA:
        case CP15_ACT_INV_D_MVA:
        case CP15_ACT_CLEAN_INV_D_MVA:
            clean_line(a);
            break;
        case CP15_ACT_NOP:
        case CP15_ACT_ALIGN_MODE:
            break;
        default:
            gfatal(N70_FK_CP15, k, a);
        }
    }
}

// EKA1's whole-D-cache loops (ekern 0x50011C80 clean+invalidate, 0x50012C44 clean), one set/way op per line:
//   mcr p15,0,r1,c7,c14|c10,2 ; add r1,r1,r0 ; tst r1,r3 ; beq . ; bic r1,r1,r3 ; adds r1,r1,r2 ; blo . ; mov pc,lr
// On the A9 the guest and the device models share core 1's coherent caches (the monitor cleans video memory
// itself), so set/way maintenance has nothing to do: finish the loop in one trap, as it ends (r1 = 0, Z and C).
static const uint32_t g_setway_loop[6] = { 0xE0811000u, 0xE1110003u, 0x0AFFFFFBu, 0xE1C11003u, 0xE0911002u,
                                           0x3AFFFFF8u };

// EKA1's range loops (ekern 0x50012c8c D clean, 0x50012cd0 I invalidate; IMB_Range runs both, up to 32 KB),
// one MVA op per line:
//   subs r1,r1,r2 ; mcrcs p15,0,r0,c7,c10|c5,1 ; addcs r0,r0,r2 ; bhi . ; mov pc,lr
// On the first trap, clean the D lines of the rest of the range (code the guest
// wrote must reach memory for the I-side) and invalidate the I-cache once; continue at 'mov pc,lr' with r0, r1
// and the flags as the loop leaves them. The 'mov pc,lr' is 'bic pc,lr,#3' by the time the guest runs (the mov-pc
// patch), so both forms are matched. A 32 KB IMB_Range (the Java VM's JIT) is then one trap, not ~2000.
static const uint32_t g_range_loop[3] = { 0x20800002u, 0x8AFFFFFBu, 0xE1A0F00Eu };

// N70CMD_IMBLOG (diagnostics): log the next n I-side ranges ("imb VA +LEN lr LR sp SP"): the Java VM's JIT
// installs each compiled method this way. Set the high bit for a report.
void guest_imb_log(uint32_t n)
{
    if (n >> 31) {
        logf("imb: %u whole cache syncs, %u RAM searches for loaded images in %u us; java patches by range sync %u, "
             "by search %u", g_imball_n, g_imball_scans, g_imball_t / 200u, g_jfix_hits[0], g_jfix_hits[1]);
        return;
    }
    g_imblog = n;
    logf("imb: logging the next %u I-cache ranges", n);
}

static int range_loop(uint32_t pc, uint32_t orig, uint32_t gm)
{
    uint32_t k, r0, r1, r2, old, nzcv = 0x20000000u, page = 1u, base = G_NONE;
    struct gw w;
    int ok;

    if ((orig != 0x2E070F3Au && orig != 0x2E070F35u) || !(g_f->spsr & 0x20000000u))
        return 0;
    if (guest_fetch(pc - 4u, 0, &ok) != 0xE0511002u || !ok)
        return 0;
    for (k = 0; k < 3u; k++) {
        uint32_t i = guest_fetch(pc + 4u + 4u * k, 0, &ok);
        if (!ok || (i != g_range_loop[k] && !(k == 2u && i == 0xE3CEF003u)))
            return 0;
    }
    r0 = gr_get(gm, 0);
    r1 = gr_get(gm, 1);
    r2 = gr_get(gm, 2);
    if (g_imblog && orig == 0x2E070F35u) {
        uint32_t u[2];
        g_imblog--;
        guest_user_sample(u, 0);
        logf("imb %08x +%x lr %08x sp %08x", r0, r1 + r2, u[0], u[1]);
    }
    if ((r2 != 16u && r2 != 32u && r2 != 64u) || r1 > 0x10000u)
        return 0;                   // not the kernel's ranges: one trap per line
    if (orig == 0x2E070F35u) {
        if (g_prof == N70_PROF_FRAME) {
            g_frame_syncs++;
            g_frame_sync_bytes += r1 + r2;
        }
        jfix_range(r0, r1 + r2);    // before the D clean: a rewrite reaches memory with it
    }
    dsb();
    for (;;) {
        r0 += r2;                   // addcs
        if (!r1) {                  // bhi not taken (Z)
            nzcv = 0x60000000u;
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
            MCR15(0, 7, 10, 1, MON_VA_OF(base + (r0 & 0xFFFu)));   // DCCMVAC
    }
    dsb();
    if (orig == 0x2E070F35u) {
        MCR15(0, 7, 5, 0, 0);
        MCR15(0, 7, 5, 6, 0);
        dsb();
        isb();
    }
    gr_set(gm, 0, r0);
    gr_set(gm, 1, r1);
    g_f->spsr = (g_f->spsr & 0x0FFFFFFFu) | nzcv;
    g_st_range++;
    return 1;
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

// returns the guest's next pc, or G_NONE if the BKPT is not one of ours
// thread switch trace (N70CMD_SWTRACE, diagnostics): at the context-restore DACR write 0x50010f50 (every thread
// switch) and the address-space switch 0x50013cc8, 8 words at PL_TRACE_BASE + 0x80000: {global timer, pc, current
// thread [0x8000295c], current process [0x80002964], monitor time total (5 ns, profile on), CP15 traps, I/O traps,
// time in 0.1 ms}; word 0 at PL_TRACE_BASE + 0x7FFF0 = entries written (up to SWT_N, then it stops)
#define SWT_N 32768u
static uint32_t g_swt_left, g_swt_i;

void guest_swtrace(uint32_t n)
{
    g_swt_i = 0;
    g_swt_left = n > SWT_N ? SWT_N : n;
    *(volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE + 0x7FFF0u) = 0;
    logf("swtrace: next %u switches", g_swt_left);
}

// an idle wait (WFI) while the trace runs: {global timer at the wake, ~0, slept (5 ns), pending lines IH1,
// IH2 bank 0, bank 1, banks 2|3, time in 0.1 ms}
static void swt_wfi(uint32_t slept)
{
    volatile uint32_t *r;
    uint32_t p[6];

    if (!g_swt_left)
        return;
    r = (volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE + 0x80000u) + 8u * g_swt_i;
    dev_pending(p);
    r[0] = gt_lo();
    r[1] = ~0u;
    r[2] = slept;
    r[3] = p[0];
    r[4] = p[1];
    r[5] = p[2];
    r[6] = p[3] | p[4];
    r[7] = dev_tr_t();
    g_swt_i++;
    *(volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE + 0x7FFF0u) = g_swt_i;
    if (!--g_swt_left)
        logf("swtrace: %u entries recorded", g_swt_i);
}

static void swt_rec(uint32_t pc)
{
    volatile uint32_t *r = (volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE + 0x80000u) + 8u * g_swt_i;
    uint32_t pa, th = 0, pr = 0;
    int ok = 1;

    if ((pa = gtrans(0x8000295cu)) != ~0u)
        th = gpa_rd32(pa, &ok);
    if ((pa = gtrans(0x80002964u)) != ~0u)
        pr = gpa_rd32(pa, &ok);
    r[0] = gt_lo();
    r[1] = pc;
    r[2] = th;
    r[3] = pr;
    r[4] = g_pf_c[PF_DFILL] + g_pf_c[PF_DIO] + g_pf_c[PF_DOTHER] + g_pf_c[PF_PCP15] + g_pf_c[PF_PFILL] +
           g_pf_c[PF_IRQ] + g_pf_c[PF_UND];
    r[5] = ST->traps[N70T_CP15];
    r[6] = ST->traps[N70T_IO];
    r[7] = dev_tr_t();
    g_swt_i++;
    *(volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE + 0x7FFF0u) = g_swt_i;
    if (!--g_swt_left)
        logf("swtrace: %u switches recorded", g_swt_i);
}

static void smc_patch(uint32_t pc, uint32_t gm);

static uint32_t cp15_trap(uint32_t pc, uint32_t word)
{
    uint32_t idx, orig, gm = g_f->spsr & 0x1Fu, rd, rdv, was_on, was_off_ok;
    struct cp15_result r;
    struct gw w;

    // in User mode a BKPT is only a program's own breakpoint: CP15 is the kernel's
    if ((word & 0xFFF000F0u) != 0xE1200070u || gm == MODE_USR)
        return G_NONE;
    idx = (word >> 4 & 0xFFF0u) | (word & 0xFu);
    if (idx >= g_npatch)
        return G_NONE;
    orig = g_patch[idx].orig;
    if (g_trap_mode == MODE_ABT)
        smc_patch(pc, gm);      // before it runs: it may switch the MMU
    if (g_prof && idx < 256u) {
        g_site_n[idx]++;
        g_site_pc[idx] = pc;
    }
    if (g_swt_left && (pc == 0x50010f50u || pc == 0x50013cc8u))
        swt_rec(pc);
    rd = orig >> 12 & 15u;
    rdv = rd == 15u ? pc + 8u : gr_get(gm, rd);
    // 'mcr p15, 0, Rd, c3, c0, 0': every thread switch writes the DACR twice, nearly always with the value it
    // has. That changes nothing: the watched pages in its Manager domains were marked when the value came into
    // force or when they were noted (pt_dacr, pt_note). Only the process switch window needs each write.
    if ((orig & 0xFFFF0FFFu) == 0xEE030F10u && (g_cp.control & 1u)) {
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
    r = cp15_exec(&g_cp, orig, rdv, g_f->spsr & 0xF0000000u);
    ST->traps[N70T_CP15]++;
    cp15_apply(&r, pc);
    sub_add(PS_CP15_APPLY, tw);
    tw = pf_t0();
    if (r.kind == CP15_RES_RD)
        gr_set(gm, rd, r.value);
    else if (r.kind == CP15_RES_FLAGS)
        g_f->spsr = (g_f->spsr & 0x0FFFFFFFu) | r.value;
    if (setway_loop(pc, orig)) {
        gr_set(gm, 1, 0);
        g_f->spsr = (g_f->spsr & 0x0FFFFFFFu) | 0x60000000u;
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

// OMAP HS secure ROM (not dumped): answer its calls
static void secure_rom_call(void)
{
    static const uint8_t hash[16] = { 0x19, 0x5f, 0x11, 0x1a, 0x95, 0x43, 0xa8, 0x64,
                                      0x4e, 0x77, 0xe1, 0x67, 0x72, 0x96, 0xab, 0x23 };
    uint32_t gm = g_f->spsr & 0x1Fu, cmd, args, buf, i, lr = gr_get(gm, 14), sp = gr_get(gm, 13);
    int ok = 1;

    cmd = gpa_rd32(g_f->r[4] + 12u, &ok) >> 16;
    args = gpa_rd32(g_f->r[5], &ok);
    if (cmd == 0x0Fu) {
        buf = gpa_rd32(args + 4u, &ok);
        for (i = 0; i < 16u && ok; i++)
            *(volatile uint8_t *)MON_VA_OF(gpa_host(buf + i)) = hash[i];
    }
    logt("secure ROM call: cmd %x args %08x lr %08x%s", cmd, args, lr, ok ? "" : " (bad pointer)");
    {
        // what the call carries: the argument list and what its words point at
        uint32_t k, w[8], v[4], j;
        int ok2 = 1;
        for (k = 0; k < 8u; k++)
            w[k] = gpa_rd32(args + 4u * k, &ok2);
        logt("secure   r6 %08x r7 %08x args %08x %08x %08x %08x %08x %08x %08x %08x", g_f->r[6], g_f->r[7], w[0], w[1],
             w[2], w[3], w[4], w[5], w[6], w[7]);
        for (k = 0; k < 8u; k++) {
            if ((w[k] & 3u) || w[k] < 0x10000000u || gpa_host(w[k]) == G_NONE || gpa_host(w[k] + 15u) == G_NONE)
                continue;           // only aligned pointers into SDRAM
            for (j = 0; j < 4u; j++)
                v[j] = gpa_rd32(w[k] + 4u * j, &ok2);
            logt("secure   [%u] %08x: %08x %08x %08x %08x", k, w[k], v[0], v[1], v[2], v[3]);
        }
    }
    g_f->r[0] = 1;
    g_f->r[4] = 1;
    gr_set(gm, 13, sp + 4u);
    g_f->lr = (lr & ~0xFFFu) + 0xCu;
}

static uint32_t emulate_insn(uint32_t pc, int thumb, uint32_t insn, int smc);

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

static void smc_unpatch(uint32_t pc);

// smc: from smc_stub (Monitor mode), which cannot enter the guest's abort handler: a fault puts the original
// instruction back and runs it again, natively, to take the abort the A9's way
static uint32_t emulate_insn(uint32_t pc, int thumb, uint32_t insn, int smc)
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
            g_f->spsr = bank_spsr(g_f->spsr & 0x1Fu);
            g_f->lr = res.next_pc & (g_f->spsr & 0x20u ? ~1u : ~3u);
            return 0;
        }
        g_f->spsr = (g_f->spsr & ~0x20u) | (res.thumb ? 0x20u : 0u);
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

// ---- I/O instructions trapped by SMC. An I/O access is a data abort, which overwrites the guest's lr_abt and
// spsr_abt: the guest's own abort handling runs in Abort mode and calls EKA1's I/O helpers there ('ldrh r0, [r0];
// mov pc, lr' at 5000b800 in 5.1003), which would then return to the wrong place. So an ARM instruction in
// core.rom that made an I/O
// access from a privileged mode becomes an SMC with its condition (Monitor mode, banked registers the guest never
// uses; vectors.S smc_stub) and is emulated from a table by the instruction's guest PA (the bootstrap runs the
// same words at their PA before the MMU is on) from then on. Only core.rom: read-only to the guest,
// never copied or reused as data. SMC is undefined in User mode: trap_und_c puts the original back there.
// The CP15 instructions (a BKPT from guest_boot, a prefetch abort) change over the same way at their first trap:
// their table entry is that BKPT.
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
    i = (pc >> 2) * 2654435761u >> 22;

    for (k = 0; k < SMC_N; k++, i = (i + 1u) & (SMC_N - 1u))
        if (g_smc_pc[i] == pc || !g_smc_pc[i])
            return i;
    return SMC_N;
}

static void smc_patch(uint32_t pc, uint32_t gm)
{
    struct gw w;
    uint32_t h, i, insn;
    int ok = 1;

    if (gm == MODE_USR || g_smc_n >= SMC_N * 3u / 4u || gwalk(pc, 0, 0, &w))
        return;
    if (w.pa < PL_ROM_GPA || w.pa >= PL_ROM_GPA + 0x01000000u || (h = gpa_host(w.pa)) == G_NONE)
        return;
    insn = guest_fetch(pc, 0, &ok);
    if (!ok || insn >> 28 == 0xFu || (insn & 0x0FFFFFF0u) == 0x01600070u)
        return;
    i = smc_slot(w.pa);
    if (i >= SMC_N || g_smc_pc[i])
        return;
    g_smc_pc[i] = w.pa;
    g_smc_orig[i] = insn;
    g_smc_n++;
    code_write(h, (insn & 0xF0000000u) | 0x01600070u);     // smc<c> #0
    MCR15(0, 7, 5, 0, 0);       // ICIALLU
    MCR15(0, 7, 5, 6, 0);       // BPIALL
    dsb();
    isb();
    if (g_smc_n <= 8u || !(g_smc_n & (g_smc_n - 1u)))
        logt("instruction at %08x (pa %08x, %08x) traps by SMC (%u sites)", pc, w.pa, insn, g_smc_n);
}

static void smc_unpatch(uint32_t pc)
{
    uint32_t pa = smc_pa(pc), i = smc_slot(pa), h = code_host(pc);

    if (i >= SMC_N || g_smc_pc[i] != pa || h == G_NONE)
        gfatal(N70_FK_EMUL, pc, 0x5AC0);
    code_write(h, g_smc_orig[i]);   // the slot stays taken (open addressing): never patched again
    g_smc_orig[i] = 0;
    MCR15(0, 7, 5, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
    logf("instruction at %08x: SMC taken back", pc);
}

// EKA1's register accessors ('ldr r0, [r0]; mov pc, lr' and friends in ekern) are shared by every driver, so
// once one emulated device used one it traps by SMC for all of them, the FPGA's pages (NAND controller,
// timers) included. An always-executed immediate-offset LDR/STR/LDRB/STRB/LDRH/STRH without writeback whose
// target is such a page is done here directly, without the device models' path. 1 if done.
uint32_t g_smc_fast;
static int smc_fpga_fast(uint32_t pc, uint32_t insn)
{
    uint32_t gm = g_f->spsr & 0x1Fu, rn = insn >> 16 & 15u, rd = insn >> 12 & 15u, off, va;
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
    if (gwalk(va, !load, gm == MODE_USR, &w) || !dev_fpga_page(w.pa))
        return 0;
    if (load)
        gr_set(gm, rd, dev_fpga_read(w.pa, size));
    else
        dev_fpga_write(w.pa, size, size == 4u ? gr_get(gm, rd) : gr_get(gm, rd) & (size == 2u ? 0xFFFFu : 0xFFu));
    g_f->lr = pc + 4u;
    g_smc_fast++;
    return 1;
}

uint32_t trap_smc_c(struct frame *f)
{
    uint32_t i0 = pf_i0(), t0 = pf_t0(), pc = f->lr - 4u, pa, i, r, next;

    g_f = f;
    g_trap_mode = 0x16u;        // Monitor mode: none of the guest's banked registers is in the frame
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
        if (g_prof == N70_PROF_FRAME)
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

static uint32_t dabt(struct frame *f);
static uint32_t pabt(struct frame *f);

// ---- fast flash reads. mednand.pdd (RM-84) reads a 512-byte block as 32 x {wait for FIFO status
// bit 2, four words from the data FIFO, write 4 back}, every access across the HPS-to-FPGA bridge:
//   50069820 push {r0-r7,lr} ; mov r0,#32 ; ldr r3,=0x580bcc18 ; ldrb r2,[r3] ; tst r2,#4 ; beq . ;
//            ldr r2,=0x580bcc54 ; ldr r4-r7,[r2] ; mov r2,#4 ; strb r2,[r3] ; stmia r1!,{r4-r7} ;
//            subs r0,r0,#1 ; bne ; pop {r0-r7,pc}
// The chip's pages are in DDR already (PL_NAND_BASE, what the core's controller reads). 'mov r0,#32' is a
// BKPT: when fast reads are on and the controller holds a read page, the monitor copies the block from DDR
// into the buffer, moves the controller's cursor on by 512 and goes on at the pop (everything the loop
// touched besides the buffer is restored there). Otherwise the loop runs as on the phone.
// (at 0x50069820 in v5.0737, 0x50069150 in v5.1003: found by its words at boot)
static uint32_t g_nf_pc;            // the BKPT's VA
#define NF_BKPT     0xE12FFF7Fu         // bkpt #0xffff: not a CP15 patch index
#define NF_ROM_VA   0x50000000u         // core.rom's first byte (tools/mkpatch.py offsets)
static const uint32_t g_nf_code[17] = {
    0xE92D40FFu, 0xE3A00020u, 0xE59F3B30u, 0xE5D32000u, 0xE3120004u, 0x0AFFFFFCu, 0xE59F2B24u, 0xE5924000u,
    0xE5925000u, 0xE5926000u, 0xE5927000u, 0xE3A02004u, 0xE5C32000u, 0xE8A100F0u, 0xE2500001u, 0x1AFFFFF2u,
    0xE8BD80FFu,
};
static int g_nf_ok;

static void nand_fast_install(uint8_t *rom, uint32_t size)
{
    volatile uint32_t *r = (volatile uint32_t *)rom, *w;
    uint32_t i, k, n = 0, at = 0;

    g_nf_ok = 0;
    for (i = 0; i + 17u <= size / 4u; i++) {
        if (r[i] != g_nf_code[0] || r[i + 1u] != g_nf_code[1])
            continue;
        for (k = 2; k < 17u && r[i + k] == g_nf_code[k]; k++)
            ;
        if (k == 17u) {
            at = i;
            n++;
        }
    }
    if (n != 1u)
        return;                         // none, or more than one: leave the driver alone
    w = r + at;
    // the two literal loads ('ldr r3, [pc, #0xb30]' at +8, 'ldr r2, [pc, #0xb24]' at +0x18) must give the
    // controller's FIFO status and data registers
    if (at + 6u + 0xB2Cu / 4u >= size / 4u || w[2u + 0xB38u / 4u] != 0x580BCC18u ||
        w[6u + 0xB2Cu / 4u] != 0x580BCC54u)
        return;
    w[1] = NF_BKPT;
    g_nf_pc = NF_ROM_VA + 4u * at + 4u;
    g_nf_ok = 1;
}

// the block straight from DDR; 0 if anything is not as expected (the loop then runs)
static int nand_fast_copy(uint32_t gm)
{
    uint32_t pos = dev_nand_pos(), page, cur, src, dst, k, n, done, h[2];
    struct gw w;

    if (!(pos >> 31))
        return 0;
    page = pos >> 10 & 0x1FFFFu;
    cur = pos & 0x3FFu;
    dst = gr_get(gm, 1);
    if (cur + 512u > 528u || (dst & 3u))
        return 0;
    // the buffer's (at most two) pages: writable by the guest's mode, ordinary write-back RAM, not a watched
    // page table
    for (k = 0; k < 2u; k++) {
        uint32_t va = k ? (dst + 511u) & ~0xFFFu : dst;
        if (gwalk(va, 1, gm == MODE_USR, &w) || w.cb != 3u || pt_page(w.pa & ~0xFFFu))
            return 0;
        h[k] = gpa_host(w.pa & ~0xFFFu);
        if (h[k] == G_NONE)
            return 0;
    }
    src = PL_NAND_BASE + page * 528u + cur;
    // the core writes the chip from the FPGA side; the window maps it inner write-back, outer non-cacheable:
    // drop any L1 lines of the block first (the monitor never writes there while the core has the NAND)
    for (k = src & ~31u; k < src + 512u; k += 32u)
        MCR15(0, 7, 6, 1, MON_VA_OF(k));    // DCIMVAC
    dsb();
    for (done = 0; done < 512u; done += n) {
        uint32_t va = dst + done, hd = h[(va & ~0xFFFu) != (dst & ~0xFFFu)] + (va & 0xFFFu);
        n = 0x1000u - (va & 0xFFFu);
        if (n > 512u - done)
            n = 512u - done;
        if (!(cur & 3u)) {
            volatile uint32_t *s = (volatile uint32_t *)MON_VA_OF(src + done), *d = (volatile uint32_t *)MON_VA_OF(hd);
            for (k = 0; k < n / 4u; k++)
                d[k] = s[k];
        } else {
            volatile uint8_t *s = (volatile uint8_t *)MON_VA_OF(src + done), *d = (volatile uint8_t *)MON_VA_OF(hd);
            for (k = 0; k < n; k++)
                d[k] = s[k];
        }
    }
    dsb();
    dev_nand_skip(512u);
    return 1;
}

static uint32_t nand_fast(uint32_t pc)
{
    uint32_t gm = g_f->spsr & 0x1Fu;

    if (nand_fast_copy(gm)) {
        g_st_nf++;
        // as the loop leaves them: 'subs r0, r0, #1' to 0 (Z, C)
        g_f->spsr = (g_f->spsr & 0x0FFFFFFFu) | 0x60000000u;
        return pc + 0x3Cu;                  // pop {r0-r7, pc}
    }
    g_st_nf_slow++;
    gr_set(gm, 0, 32u);                     // mov r0, #32
    return pc + 4u;
}

// The file server's LoaderThread (efile) sets itself to EPriorityAbsoluteBackground (300). User::LoadLogicalDevice
// and every RLoader::Connect then wait until no thread above 300 is ready. A Java game that busy-waits on
// System.currentTimeMillis between frames keeps its priority-350 thread always ready, so a sound effect's
// DevSound setup (Bal attach loads EHWA) would wait for the next key press. The patch sets the loader to
// EPriorityAbsoluteForeground (400): 'movs r1, #150' (x2 = 300) -> 'movs r1, #200'.
static const uint16_t g_ldp_code[4] = { 0xA802u, 0x9402u, 0x2196u, 0x0049u };  // add r0,sp,#8; str r4,[sp,#8]

static void loader_prio_install(uint8_t *rom, uint32_t size)
{
    volatile uint16_t *h = (volatile uint16_t *)rom;
    uint32_t i, n = 0, at = 0, nh = size / 2u;

    for (i = 0; i + 4u <= nh; i++)
        if (h[i] == g_ldp_code[0] && h[i + 1u] == g_ldp_code[1] && h[i + 2u] == g_ldp_code[2] &&
            h[i + 3u] == g_ldp_code[3]) {
            at = i;
            n++;
        }
    if (n != 1u) {
        logf("loader priority: %u matches, left at 300", n);
        return;
    }
    h[at + 2u] = 0x21C8u;
    logf("loader priority: LoaderThread 300 -> 400 at %08x", NF_ROM_VA + 2u * (at + 2u));
}

// SysAp turns the backlight back on at once because a window server plug-in (z:nspswsplugin.dll) reports the
// next key after the screen dims. SysAp loads it only when startup is declared complete, so during the first-time
// setup screens the light waits for its other detector: a second without any key. The patch loads the plug-in
// while SysAp is being constructed. The late load's 30 bytes hold the code: a branch over it, then the routine.
#define SYSAP_LOAD_VA   0x509F7C2Cu     // ConstructL: stores the new control at this + 0xB8
#define SYSAP_LATE_VA   0x509FBBA6u     // startup complete: creates the plug-in's client at this + 0xE4

static void sysap_light_install(uint8_t *rom, uint32_t size)
{
    static const uint16_t load[3] = { 0x1C39u, 0x31B8u, 0x6008u };     // adds r1, r7; adds r1, #0xB8; str r0, [r1]
    static const uint16_t late[15] = { 0x68ACu, 0x3420u, 0x9414u, 0x1C28u, 0x30B8u, 0x6800u, 0xF003u, 0xFAA1u,
                                       0x1C01u, 0x9814u, 0xF002u, 0xF927u, 0x1C29u, 0x31E4u, 0x6008u };
    static const uint16_t call[3] = { 0xF003u, 0xFFBCu, 0x46C0u };     // bl routine; nop
    static const uint16_t code[15] = {
        0xE00Du,                        // b past the routine
        0xB500u,                        // routine: push {lr}
        0x21B8u, 0x5078u,               // movs r1, #0xB8; str r0, [r7, r1]
        0xF003u, 0xFAA3u,               // bl CCoeControl::Window
        0x1C01u,                        // adds r1, r0, #0
        0x68B8u, 0x3020u,               // ldr r0, [r7, #8]; adds r0, #0x20 (the RWsSession)
        0xF002u, 0xF928u,               // bl the plug-in client's NewL
        0x21E4u, 0x5078u,               // movs r1, #0xE4; str r0, [r7, r1]
        0xBD00u, 0x46C0u,               // pop {pc}; nop
    };
    volatile uint16_t *at = (volatile uint16_t *)(rom + (SYSAP_LOAD_VA - NF_ROM_VA));
    volatile uint16_t *old = (volatile uint16_t *)(rom + (SYSAP_LATE_VA - NF_ROM_VA));
    uint32_t i;

    if (SYSAP_LATE_VA - NF_ROM_VA + sizeof late > size)
        return;
    for (i = 0; i < 3u; i++)
        if (at[i] != load[i])
            goto differs;
    for (i = 0; i < 15u; i++)
        if (old[i] != late[i])
            goto differs;
    for (i = 0; i < 15u; i++)
        old[i] = code[i];
    for (i = 0; i < 3u; i++)
        at[i] = call[i];
    logf("backlight: SysAp loads its key plug-in at construction");
    return;
differs:
    logf("backlight: SysAp code differs, setup screens left as they are");
}

// a fault on the monitor window: the guest's wild pointer (forwarded as its abort), or the monitor itself
// faulting there (fatal, with what the hardware said)
static void window_fault(const char *k, uint32_t fsr, uint32_t far, uint32_t pc, uint32_t cpsr)
{
    static uint32_t n;
    uint32_t l1 = g_tt[far >> 20], l2 = 0;

    if ((l1 & 3u) == 1u)
        l2 = *(volatile uint32_t *)MON_VA_OF((l1 & 0xFFFFFC00u) | (far >> 10 & 0x3FCu));
    if (in_window(pc) || n++ < 16u)
        logf("window %s: fsr %03x far %08x pc %08x cpsr %08x dacr %08x l1 %08x l2 %08x", k, fsr, far, pc, cpsr,
             MRC15(0, 3, 0, 0), l1, l2);
    if (in_window(pc))
        gfatal(N70_FK_WINDOW, far, pc);
}

uint32_t g_pf_t[PF_N], g_pf_n[PF_N], g_pf_c[PF_N];

// the guest is in its abort handling: in abort mode, or in an interrupt taken there
static uint32_t in_abt(uint32_t spsr)
{
    uint32_t m = spsr & 0x1Fu;

    return m == MODE_ABT || (m == MODE_IRQ && (bank_spsr(MODE_IRQ) & 0x1Fu) == MODE_ABT);
}

// a monitor trap by an abort taken then: the guest's lr_abt and spsr_abt are lost (see forward_abort)
static void abt_mode_trap(const char *what, uint32_t pc, uint32_t r)
{
    g_abt_traps++;
    if (g_abt_traps <= 32u || !(g_abt_traps & (g_abt_traps - 1u)))
        logf("abort-mode trap #%u: %s at %08x (%s; guest lr_abt and spsr_abt overwritten)", g_abt_traps, what, pc,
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
    if (g_prof == N70_PROF_FRAME)
        frame_profile_finish();
    pf_iadd(i0);
    return r;
}

// ---- data watchpoint (N70CMD_WATCH, diagnostics): the A9's two watchpoints on the 8 bytes at a guest VA,
// stores only, any mode. A hit is a debug-event data abort: logged (instruction, registers, old words), both
// watchpoints off until the next monitor tick (the store then completes), where the new words are logged too.
#define MRC14(op1, crn, crm, op2) ({ uint32_t _v; \
    __asm__ volatile("mrc p14, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : "=r"(_v)); _v; })
#define MCR14(op1, crn, crm, op2, v) \
    __asm__ volatile("mcr p14, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : : "r"((uint32_t)(v)) : "memory")
static uint32_t g_wp_va, g_wp_on, g_wp_hits, g_wp_rearm, g_wp_log;
#define WP_WCR  (1u | 3u << 1 | 2u << 3 | 0xFu << 5)    // enabled, PL0 and PL1, stores, 4 bytes

static void wp_set(int on)
{
    MCR14(0, 0, 0, 7, 0);
    MCR14(0, 0, 1, 7, 0);
    isb();
    if (on) {
        MCR14(0, 0, 0, 6, g_wp_va);
        MCR14(0, 0, 1, 6, g_wp_va + 4u);
        isb();
        MCR14(0, 0, 0, 7, WP_WCR);
        MCR14(0, 0, 1, 7, WP_WCR);
    }
    isb();
}

void guest_watch(uint32_t va, uint32_t nlog)
{
    uint32_t didr = MRC14(0, 0, 0, 0), dscr = MRC14(0, 0, 1, 0), auth = MRC14(0, 7, 14, 6);

    logf("watch: didr %08x dscr %08x auth %08x", didr, dscr, auth);
    if (!va) {
        g_wp_on = 0;
        wp_set(0);
        logf("watch off (%u hits)", g_wp_hits);
        return;
    }
    if ((auth & 3u) != 3u) {
        logf("watch: invasive debug not allowed (DBGEN low), not armed");
        return;
    }
    MCR14(0, 1, 0, 4, 0);                   // DBGOSLAR: OS lock off
    isb();
    MCR14(0, 0, 2, 2, dscr | 1u << 15);     // DBGDSCRext: monitor debug mode
    isb();
    dscr = MRC14(0, 0, 1, 0);
    if (!(dscr & 1u << 15)) {
        logf("watch: monitor debug mode did not stick (dscr %08x), not armed", dscr);
        return;
    }
    g_wp_va = va & ~3u;
    g_wp_hits = g_wp_rearm = 0;
    g_wp_log = nlog ? nlog : 16u;
    g_wp_on = 1;
    wp_set(1);
    logf("watch: stores to %08x..%08x armed (dscr %08x)", g_wp_va, g_wp_va + 7u, dscr);
}

static void wp_words(uint32_t *v)
{
    int ok = 1;
    v[0] = gva_rd32(g_wp_va, &ok);
    v[1] = gva_rd32(g_wp_va + 4u, &ok);
    if (!ok)
        v[0] = v[1] = 0xDEADDEADu;
}

// the monitor tick: arm again after a hit
void guest_watch_tick(void)
{
    uint32_t v[2];

    if (!g_wp_on || !g_wp_rearm)
        return;
    g_wp_rearm = 0;
    if (g_wp_hits <= g_wp_log) {
        wp_words(v);
        logf("watch:   now %08x %08x", v[0], v[1]);
    }
    wp_set(1);
}

static uint32_t wp_hit(struct frame *f, uint32_t pc)
{
    uint32_t v[2], insn = 0, *r = f->r;

    g_wp_hits++;
    if (g_wp_hits <= g_wp_log) {
        wp_words(v);
        guest_insn(pc & ~3u, &insn);        // Thumb: the word holding the halfword
        logf("watch: hit #%u pc %08x insn %08x cpsr %08x wfar %08x old %08x %08x", g_wp_hits, pc, insn, f->spsr,
             MRC14(0, 0, 6, 0), v[0], v[1]);
        logf("  r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x r7 %08x", r[0], r[1], r[2], r[3], r[4],
             r[5], r[6], r[7]);
        logf("  r8 %08x r9 %08x r10 %08x r11 %08x r12 %08x usp %08x ulr %08x ttb %08x", r[8], r[9], r[10], r[11],
             r[12], gr_get(MODE_USR, 13), gr_get(MODE_USR, 14), g_cp.ttbr);
        uint32_t sp = gr_get(MODE_USR, 13), k, j, st[8];
        for (j = 0; j < 4u; j++) {
            for (k = 0; k < 8u; k++) {
                int ok = 1;
                st[k] = gva_rd32(sp + 32u * j + 4u * k, &ok);
            }
            logf("  [sp+%02x] %08x %08x %08x %08x %08x %08x %08x %08x", 32u * j, st[0], st[1], st[2], st[3], st[4],
                 st[5], st[6], st[7]);
        }
    }
    wp_set(0);
    g_wp_rearm = 1;
    f->lr = pc;             // the store runs again, unwatched
    return 0;
}

static uint32_t dabt(struct frame *f)
{
    uint32_t dfsr = MRC15(0, 5, 0, 0), dfar = MRC15(0, 6, 0, 0), st = (dfsr & 0xFu) | (dfsr >> 6 & 0x10u);
    uint32_t pc = f->lr - 8u, gm = f->spsr & 0x1Fu, fsr = 0, pa;
    int thumb = (f->spsr & 0x20u) != 0, write = (dfsr >> 11) & 1u, user = gm == MODE_USR;

    g_f = f;
    g_trap_mode = MODE_ABT;
    ST->guest_pc = pc;
    ST->guest_cpsr = f->spsr;
    if (st == 0x02u && g_wp_on)         // debug event: the diagnostic watchpoint
        return wp_hit(f, pc);
    if (st == 0x01u) {      // alignment: ARMv5 rules (the guest's A bit decides whether it faults)
        ST->traps[N70T_ALIGN]++;
        return emulate(pc, thumb);
    }
    // translation faults, permission faults when an entry installed for one mode is used from another, and
    // domain faults (the real DACR is the guest's: forwarded, as shadow_fill's walk gives the guest's FSR)
    if (st != 0x05u && st != 0x07u && st != 0x0Du && st != 0x0Fu && st != 0x09u && st != 0x0Bu)
        gfatal(N70_FK_DABT, dfsr, dfar);
    if (in_window(dfar) || in_window(pc))
        window_fault("dabt", dfsr, dfar, pc, f->spsr);
    g_st_ft[st == 0x05u ? 0 : st == 0x07u ? 1 : (st == 0x0Du || st == 0x0Fu) ? 2 : 3]++;
    uint32_t ts = pf_t0(), sf = shadow_fill(dfar, write, user, 0, &fsr, &pa);
    if (sf == F_IO)
        sub_add(PS_IO_WALK, ts);
    switch (sf) {
    case F_OK:
        if (st == 0x09u || st == 0x0Bu)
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
        MCR15(0, 7, 11, 1, a);              // DCCMVAU
    dsb();
}

#define FN_BKPT_A   0xE12FFF7Du         // N70CMD_FNPROBE (below)
#define FN_BKPT_T   0xBEFDu
static uint32_t g_fn_on, g_fn_va;
static uint32_t fn_hit(struct frame *f);
#define JAVA_CLOCK_BKPT 0xBEDEu

// On RM-84 v5.1003 the OMAP keypad driver's deferred handler calls its scan
// function after all four columns have been read. Drain the second keyboard
// there, in the same guest kernel context as the physical key transitions.
#define KBD_DRAIN_VA     0x50008800u
#define KBD_DRAIN_BKPT   0xE12FFF7Bu
#define KBD_WS_RAW       0x505D1FA4u
#define KBD_WS_KEY       0x505D21FCu
#define KBD_WS_BKPT      0xBEDFu
#define KBD_TEXT_TAG     0x004E0000u
#define KBD_EXTENDED     0x00200000u  // EModifierKeyboardExtend
#define KBD_MAILBOX      ((volatile struct n70_keyboard *)MON_VA_OF(N70_KEYBOARD_PA))
static int g_kbd_installed;
static unsigned g_kbd_drained;

int guest_keyboard_pending(void)
{
    return g_kbd_installed && KBD_MAILBOX->write != KBD_MAILBOX->read;
}

static uint32_t keyboard_pop(void)
{
    // Leave room in the Symbian raw event queue for the physical keypad.
    if (g_kbd_drained == 8 || !guest_keyboard_pending()) {
        g_kbd_drained = 0;
        return 0;
    }
    uint32_t read = KBD_MAILBOX->read;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint32_t character = KBD_MAILBOX->characters[read % N70_KEYBOARD_SLOTS];
    __atomic_thread_fence(__ATOMIC_RELEASE);
    KBD_MAILBOX->read = read + 1u;
    g_kbd_drained++;
    return KBD_TEXT_TAG | (character & 0xFFFFu);
}

static uint32_t keyboard_branch(uint32_t pc, uint32_t target, int link)
{
    return (link ? 0xEB000000u : 0xEA000000u) | ((target - pc - 8u) >> 2 & 0xFFFFFFu);
}

static void keyboard_install(uint8_t *rom)
{
    const uint32_t call = 0x50085E28u, scan = 0x50085E7Cu;
    uint32_t *site = (uint32_t *)(rom + (call - NF_ROM_VA));
    uint32_t *out = (uint32_t *)(rom + (KBD_DRAIN_VA - NF_ROM_VA));
    uint16_t *ws = (uint16_t *)(rom + (KBD_WS_RAW - NF_ROM_VA));
    const uint16_t *key = (const uint16_t *)(rom + (KBD_WS_KEY - NF_ROM_VA));
    const uint32_t code[] = {
        0xE92D4013u, // push {r0,r1,r4,lr}
        0xE24DD010u, // sub sp, sp, #16 (TRawEvent)
        KBD_DRAIN_BKPT,
        0xE3500000u, // cmp r0, #0
        0x0A000006u, // beq done
        0xE3A01003u, // mov r1, #3 (EKeyDown)
        0xE1A02000u, // mov r2, r0 (tagged scan code)
        0xE1A0000Du, // mov r0, sp
        keyboard_branch(KBD_DRAIN_VA + 0x20u, 0x50086DE0u, 1), // TRawEvent::Set
        0xE1A0000Du, // mov r0, sp
        keyboard_branch(KBD_DRAIN_VA + 0x28u, 0x50086D20u, 1), // Kern::AddEvent
        keyboard_branch(KBD_DRAIN_VA + 0x2Cu, KBD_DRAIN_VA + 8u, 0),
        0xE28DD010u, // done: add sp, sp, #16
        0xE8BD4013u, // pop {r0,r1,r4,lr}
        keyboard_branch(KBD_DRAIN_VA + 0x38u, scan, 0),
    };
    if (site[-1] != 0xE1A00004u || site[0] != keyboard_branch(call, scan, 1) ||
        site[1] != 0xE5943050u || ws[0] != 0xB5F0u || ws[1] != 0xB087u ||
        key[0] != 0xB510u || key[1] != 0xB085u)
        return;
    for (unsigned i = 0; i < sizeof code / sizeof code[0]; i++)
        if (out[i] != 0xFFFFFFFFu)
            return;
    for (unsigned i = 0; i < sizeof code / sizeof code[0]; i++)
        out[i] = code[i];
    *site = keyboard_branch(call, KBD_DRAIN_VA, 1);
    *ws = KBD_WS_BKPT;
    g_kbd_installed = 1;
    KBD_MAILBOX->read = 0;
    KBD_MAILBOX->write = 0;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    KBD_MAILBOX->ready = N70_KEYBOARD_READY;
    logf("keyboard: installed native event path");
}

static uint32_t keyboard_ws(struct frame *f)
{
    uint32_t va = f->r[0], host[4], value;
    int ok = 1;

    if (gva_rd32(va, &ok) == 3u && ok) {
        value = gva_rd32(va + 8u, &ok);
        if (ok && (value & 0xFFFF0000u) == KBD_TEXT_TAG) {
            // Convert the private event into a TKeyEvent. Use the same Window
            // Server entry as SimulateKeyEvent, after handset scan translation.
            for (unsigned i = 0; i < 4; i++) {
                struct gw walk;
                if (gwalk(va + 4u * i, 1, 1, &walk) ||
                    (host[i] = gpa_host(walk.pa)) == G_NONE)
                    return emulate_insn(KBD_WS_RAW, 1, 0xB5F0u, 0);
            }
            *(volatile uint32_t *)MON_VA_OF(host[0]) = value & 0xFFFFu;
            *(volatile uint32_t *)MON_VA_OF(host[1]) = 0;  // no handset scan code
            // Tell the phone's FEP that these are full keyboard characters.
            // In particular, the row of digits must bypass multi-tap.
            *(volatile uint32_t *)MON_VA_OF(host[2]) = KBD_EXTENDED;
            *(volatile uint32_t *)MON_VA_OF(host[3]) = 0;  // no firmware repeat
            f->lr = KBD_WS_KEY;
            return 0;
        }
    }
    return emulate_insn(KBD_WS_RAW, 1, 0xB5F0u, 0);
}
static int javaclock_hit(struct frame *f, uint32_t pc);
static int jaud_hit(struct frame *f, uint32_t pc, uint32_t k);
static int midi_source_hit(struct frame *f, uint32_t pc);
static int midi_register_hit(struct frame *f, uint32_t pc);
static int media_format_hit(struct frame *f, uint32_t pc, uint32_t insn);
#define MEDIA_FORMAT_CALL 0xBEEEu
#define MEDIA_FORMAT_RESULT 0xBEEFu
static int midi_extra_hit(struct frame *f, uint32_t pc, uint32_t word);

static uint32_t pabt(struct frame *f)
{
    uint32_t ifsr = MRC15(0, 5, 0, 1), ifar = MRC15(0, 6, 0, 2), st = (ifsr & 0xFu) | (ifsr >> 6 & 0x10u);
    uint32_t pc = f->lr - 4u, gm = f->spsr & 0x1Fu, fsr = 0, pa, word;
    int thumb = (f->spsr & 0x20u) != 0, ok;

    g_f = f;
    g_trap_mode = MODE_ABT;
    ST->guest_pc = pc;
    ST->guest_cpsr = f->spsr;
    if (st == 0x02u) {      // debug event: BKPT
        uint32_t tf = pf_t0();
        word = guest_fetch(pc, thumb, &ok);
        sub_add(PS_CP15_FETCH, tf);
        if (ok && !thumb && word == KBD_DRAIN_BKPT && pc == KBD_DRAIN_VA + 8u &&
            g_kbd_installed) {
            f->r[0] = keyboard_pop();
            f->lr = pc + 4u;
            return 0;
        }
        if (ok && thumb && word == KBD_WS_BKPT && pc == KBD_WS_RAW && g_kbd_installed)
            return keyboard_ws(f);
        if (ok && thumb && word == JAVA_CLOCK_BKPT && javaclock_hit(f, pc))
            return 0;
        if (ok && thumb && word == 0xBEE8u && midi_source_hit(f, pc))
            return 0;
        if (ok && thumb && (word == MEDIA_FORMAT_CALL || word == MEDIA_FORMAT_RESULT) &&
            media_format_hit(f, pc, word))
            return 0;
        if (ok && thumb && word == 0xBEE9u && midi_register_hit(f, pc))
            return 0;
        if (ok && thumb && word >= 0xBEEAu && word <= 0xBEEDu && midi_extra_hit(f, pc, word))
            return 0;
        if (ok && thumb && (word & 0xFFF8u) == 0xBED0u && jaud_hit(f, pc, word & 7u))
            return 0;
        if (g_fn_on && pc == (g_fn_va & ~1u) && ok && word == (thumb ? FN_BKPT_T : FN_BKPT_A))
            return fn_hit(f);
        if (g_nf_ok && pc == g_nf_pc && ok && word == NF_BKPT) {
            f->lr = nand_fast(pc);
            return 0;
        }
        if (ok && !thumb && (pa = cp15_trap(pc, word)) != G_NONE) {
            f->lr = pa;
            return 0;
        }
        return forward_abort(0x02u, 0, 1);
    }
    if (st != 0x05u && st != 0x07u && st != 0x0Du && st != 0x0Fu && st != 0x09u && st != 0x0Bu)
        gfatal(N70_FK_PABT, ifsr, ifar);
    if (in_window(ifar))
        window_fault("pabt", ifsr, ifar, pc, f->spsr);
    switch (shadow_fill(ifar, 0, gm == MODE_USR, 1, &fsr, &pa)) {
    case F_OK:
        if (st == 0x09u || st == 0x0Bu)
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

static uint32_t g_und_n;

// executive-call log (N70CMD_SVCLOG): calls whose caller is RAM-loaded code
// (0xF0000000 up: midp2.exe, DLLs from ROFS) directly or one level up (the user lr past an EUSER stub)
void guest_svc_log(uint32_t n)
{
    if (n & 0x40000000u) {
        g_svc_armed = n & 0x3FFFFFFFu;
        logf("svc log: armed for the next wallet list reply");
        return;
    }
    g_svc_all = n >> 31;            // bit 31: every caller, not only RAM-loaded code (instruction-memory barriers
    g_svc_left = n & 0x7FFFFFFFu;   // still only from RAM code: the JIT makes thousands)
    g_svc_quiet = 0;
    if (g_svc_all && (n & 0x10000000u)) {  // bit 28 (with 31): also skip 0x80, 0x81, 0x4D, ~75% of all calls
        g_svc_quiet = 1;
        g_svc_left = n & 0x0FFFFFFFu;
    }
    if (n & 0x20000000u) {          // bit 29: only Send/SendReceive (any process) with a path or file name argument
        g_svc_all = 3u;
        g_svc_left = n & 0x1FFFFFFFu;
    }
    n = g_svc_left;
    svc_vec = n ? (uint32_t)svc_stub : fwd_svc;
    dsb();
    logf("svc log: next %u calls from RAM code", n);
}

// a guest VA word through the guest's tables (0 and !*ok if unmapped)
static uint32_t gva_rd32(uint32_t va, int *ok)
{
    struct gw w;

    if (gwalk(va & ~3u, 0, 0, &w) || gpa_host(w.pa) == G_NONE) {
        *ok = 0;
        return 0;
    }
    return gpa_rd32(w.pa, ok);
}

// RDebug::Print's text (an EKA1 TDesC16: word 0 = length | type << 28)
static void log_desc(uint32_t va)
{
    char out[161];
    uint32_t w0, n, kind, data, i, w;
    int ok = 1;

    w0 = gva_rd32(va, &ok);
    n = w0 & 0x0FFFFFFFu;
    kind = w0 >> 28;
    data = kind == 0u ? va + 4u : kind == 1u ? gva_rd32(va + 4u, &ok) : kind == 2u ? gva_rd32(va + 8u, &ok) :
           kind == 3u ? va + 8u : kind == 4u ? gva_rd32(va + 8u, &ok) + 4u : 0u;
    if (!ok || !data) {
        logf("rdebug: <desc %08x at %08x>", w0, va);
        return;
    }
    if (n > 160u)
        n = 160u;
    for (i = 0; i < n && ok; i++) {
        w = gva_rd32((data + 2u * i) & ~3u, &ok) >> (((data + 2u * i) & 2u) * 8u) & 0xFFFFu;
        out[i] = w >= 0x20u && w < 0x7Fu ? (char)w : '?';
    }
    out[i] = 0;
    logf("rdebug: %s", out);
}

// a client-server message's four argument words; those that look like descriptors are shown as text, 8 and 16 bit
static void log_msg_args(uint32_t pa)
{
    uint32_t a[4], k, w0, n, kind, data, i, b;
    char t8[65], t16[65];
    int ok = 1;

    for (k = 0; k < 4u; k++)
        a[k] = gva_rd32(pa + 4u * k, &ok);
    if (!ok)
        return;
    logf("  args %08x %08x %08x %08x", a[0], a[1], a[2], a[3]);
    for (k = 0; k < 4u; k++) {
        if ((a[k] & 3u) || a[k] < 0x00400000u)
            continue;
        ok = 1;
        w0 = gva_rd32(a[k], &ok);
        n = w0 & 0x0FFFFFFFu;
        kind = w0 >> 28;
        if (!ok || kind > 4u || !n || n > 0x10000u)
            continue;
        data = kind == 0u ? a[k] + 4u : kind == 1u ? gva_rd32(a[k] + 4u, &ok) : kind == 2u ? gva_rd32(a[k] + 8u, &ok) :
               kind == 3u ? a[k] + 8u : gva_rd32(a[k] + 8u, &ok) + 4u;
        if (!ok || !data)
            continue;
        for (i = 0; i < n && i < 64u && ok; i++) {
            b = gva_rd32((data + i) & ~3u, &ok) >> (((data + i) & 3u) * 8u) & 0xFFu;
            t8[i] = b >= 0x20u && b < 0x7Fu ? (char)b : '.';
        }
        t8[i] = 0;
        for (i = 0; i < n && i < 64u && ok; i++) {
            b = gva_rd32((data + 2u * i) & ~3u, &ok) >> (((data + 2u * i) & 2u) * 8u) & 0xFFFFu;
            t16[i] = b >= 0x20u && b < 0x7Fu ? (char)b : '.';
        }
        t16[i] = 0;
        logf("  arg%u len %u: \"%s\" / \"%s\"", k, n, t8, t16);
        if (n <= 64u) {
            uint32_t v[12];

            for (i = 0; i < 12u; i++)
                v[i] = gva_rd32(((data + 3u) & ~3u) + 4u * i, &ok);
            logf("  arg%u words: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", k, v[0], v[1], v[2],
                 v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11]);
        }
    }
}

// a message argument block holds a descriptor whose 8 or 16 bit text looks like a path or file name ('\' or '/',
// or a '.' followed by a letter)
static int msg_has_path(uint32_t pa)
{
    uint32_t a, k, w0, n, kind, data, i, b, wide;
    int ok = 1;

    for (k = 0; k < 4u; k++) {
        a = gva_rd32(pa + 4u * k, &ok);
        if (!ok)
            return 0;
        if ((a & 3u) || a < 0x00400000u)
            continue;
        w0 = gva_rd32(a, &ok);
        n = w0 & 0x0FFFFFFFu;
        kind = w0 >> 28;
        if (!ok || kind > 4u || n < 3u || n > 0x400u) {
            ok = 1;
            continue;
        }
        data = kind == 0u ? a + 4u : kind == 1u ? gva_rd32(a + 4u, &ok) : kind == 2u ? gva_rd32(a + 8u, &ok) :
               kind == 3u ? a + 8u : gva_rd32(a + 8u, &ok) + 4u;
        if (!ok || !data) {
            ok = 1;
            continue;
        }
        for (wide = 0; wide < 2u; wide++) {
            uint32_t prev = 0;
            for (i = 0; i < n && i < 128u && ok; i++) {
                uint32_t at = data + (wide ? 2u * i : i);
                b = gva_rd32(at & ~3u, &ok) >> ((at & 3u) * 8u) & (wide ? 0xFFFFu : 0xFFu);
                if (b == '\\' || b == '/' || (prev == '.' && ((b | 0x20u) >= 'a' && (b | 0x20u) <= 'z') && i > 1u))
                    return 1;
                prev = b;
            }
            ok = 1;
        }
    }
    return 0;
}

uint32_t trap_svc_c(struct frame *f)
{
    int thumb = (f->spsr & 0x20u) != 0, ok;
    uint32_t ret = f->lr, num, ulr, usp, gm = f->spsr & 0x1Fu;

    g_f = f;
    num = guest_fetch(ret - (thumb ? 2u : 4u), thumb, &ok) & (thumb ? 0xFFu : 0xFFFFFFu);
    ulr = gr_get(MODE_USR, 14);
    usp = gr_get(MODE_USR, 13);
    if (num == 0xC00097u)
        log_desc(f->r[1]);          // RDebug::Print, from anyone, while the log is on
    if (g_svc_all == 3u) {
        if (g_svc_left && (num == 0xC000BFu || num == 0xC00031u) && msg_has_path(f->r[2])) {
            g_svc_left--;
            logf("svc %06x r0 %08x r1 %08x ret %08x ulr %08x usp %08x", num, f->r[0], f->r[1], ret, ulr, usp);
            log_msg_args(f->r[2]);
            if (!g_svc_left) {
                svc_vec = fwd_svc;
                logf("svc log: done");
            }
        }
        return 1;
    }
    // all mode: calls from moving processes (EKA1 runs them at low addresses: apps, midp2; the fixed servers
    // live at 0x8xxxxxxx), without the busiest trivial ones
    if (g_svc_left && (ret >= 0xF0000000u || ulr >= 0xF0000000u ||
                       (g_svc_all && (g_svc_all == 2u || usp < 0x40000000u) && num != 0x8000CCu && num != 0x6Cu && num != 0x8Du &&
                        num != 0x8Eu && num != 0x72u && num != 0x73u &&
                        num != 0x80006Eu &&     // the time read: Java's idle loop makes one every few us
                        (!g_svc_quiet || (num != 0x80u && num != 0x81u && num != 0x4Du))))) {
        int pok = 1;
        // pt: the guest L1 entry for usp's megabyte. Moving processes all run at the same low VAs; this tells
        // them apart (each has its own coarse table there)
        uint32_t pt = gpa_rd32((g_cp.ttbr & 0xFFFFC000u) + (usp >> 20) * 4u, &pok);

        g_svc_left--;
        logf("svc %06x r0 %08x r1 %08x r2 %08x r3 %08x ret %08x ulr %08x usp %08x m %x pt %08x", num, f->r[0],
             f->r[1], f->r[2], f->r[3], ret, ulr, usp, gm, pok ? pt : 0u);
        if (g_svc_all && (num == 0xC000BFu || num == 0xC00031u))
            log_msg_args(f->r[2]);      // SendReceive / Send: r1 function, r2 the argument block
        if (!g_svc_left) {
            svc_vec = fwd_svc;
            logf("svc log: done");
        }
    }
    return 1;
}

static int und_cond(uint32_t cond, uint32_t psr)
{
    uint32_t n = psr >> 31 & 1u, z = psr >> 30 & 1u, c = psr >> 29 & 1u, v = psr >> 28 & 1u;

    switch (cond) {
    case 0: return z;
    case 1: return !z;
    case 2: return c;
    case 3: return !c;
    case 4: return n;
    case 5: return !n;
    case 6: return v;
    case 7: return !v;
    case 8: return c && !z;
    case 9: return !c || z;
    case 10: return n == v;
    case 11: return n != v;
    case 12: return !z && n == v;
    case 13: return z || n != v;
    default: return 1;
    }
}

// The A9 takes an ARM LDM with writeback and the base in its list (S=0, base not pc) as UNDEFINED; the ARM926
// runs it. Compiled S60 code pops that way ('ldmia sp!, {r4-r12, sp, lr}'). Emulate it: the base ends at its
// writeback value, the sp the matching push started from. 1 if it was one.
//
// Native code can run such a pop tens of thousands of times a second around a call ('push {r4-r12, sp, lr};
// ...; bl; pop {r4-r12, sp, lr}'). The sp slot the push stores is never what the pop leaves in sp (the
// writeback value is), so when the matching push sits a few words before, with only arithmetic and calls in
// between, both words in guest RAM lose sp from their lists: a 40-byte frame instead of 44, the same registers
// restored, and the A9 runs both natively. Anything else stays trapped and emulated.
static uint32_t g_uldm_n, g_uldm_patched;

static uint32_t code_host(uint32_t pc)
{
    struct gw w;

    if (gwalk(pc, 0, 0, &w))
        return G_NONE;
    return gpa_host(w.pa);
}

static void code_write(uint32_t host, uint32_t insn)
{
    uint32_t va = MON_VA_OF(host);

    *(volatile uint32_t *)va = insn;
    dsb();
    MCR15(0, 7, 11, 1, va);     // DCCMVAU
    dsb();
}

#include "guest_probe.inc"

#include "guest_java.inc"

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

static void uldm_patch(uint32_t pc, uint32_t insn)
{
    uint32_t ppc = uldm_push(pc, insn), hpush, hpop;

    if (!ppc)
        return;
    hpush = code_host(ppc);
    hpop = code_host(pc);
    if (hpush == G_NONE || hpop == G_NONE)
        return;
    code_write(hpush, (0xE92D0000u | (insn & 0xFFFFu)) & ~(1u << 13));
    code_write(hpop, insn & ~(1u << 13));
    MCR15(0, 7, 5, 0, 0);       // ICIALLU
    MCR15(0, 7, 5, 6, 0);       // BPIALL
    dsb();
    isb();
    g_uldm_patched++;
    if (g_uldm_patched <= 16u || !(g_uldm_patched & (g_uldm_patched - 1u)))
        logf("und ldm at %08x: it and its push at %08x patched without sp (#%u)", pc, ppc, g_uldm_patched);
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
        logf("und ldm #%u at %08x: %08x run as on the ARM926", g_uldm_n, pc, insn);
    if (!und_cond(insn >> 28, f->spsr)) {
        f->lr = pc + 4u;
        *ret = 0;
        return 1;
    }
    g_epc = pc;
    ldst_uldm(insn, pc, f->spsr, &ops, &res);
    switch (res.status) {
    case LDST_DONE:
        // this pop ran on the 44-byte frame its push made; the next ones run on the 40-byte one
        uldm_patch(pc, insn);
        f->spsr = (f->spsr & ~0x20u) | (res.thumb ? 0x20u : 0u);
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
    logf("und   page before %08x: %08x %08x %08x %08x .. %08x %08x %08x %08x%s; fsr %x l2 %08x shadow %08x %08x", va,
         v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], ok ? "" : " (unmapped)", fsr, w.l2, e, sh);
}

static uint32_t trap_und(struct frame *f)
{
    int thumb = (f->spsr & 0x20u) != 0, ok;
    uint32_t pc = f->lr - (thumb ? 2u : 4u), w, r;

    g_f = f;
    g_trap_mode = MODE_UND;
    if (!thumb) {
        w = guest_fetch(pc, 0, &ok);
        if (ok && und_ldm(f, pc, w, &r))
            return r;
        if (ok && (w & 0x0FFFFFF0u) == 0x01600070u && smc_slot(smc_pa(pc)) < SMC_N &&
            g_smc_pc[smc_slot(smc_pa(pc))] == smc_pa(pc)) {
            smc_unpatch(pc);        // an SMC site run in User mode
            f->lr = pc;
            return 0;
        }
    }

    // the guest's own undefined instruction handler; the first ones and then every 4096th are logged
    g_und_n++;
    if (g_und_n <= 32u || !(g_und_n & 0xFFFu)) {
        w = guest_fetch(pc, thumb, &ok);
        logf("und #%u at %08x %s %08x%s cpsr %08x", g_und_n, pc, thumb ? "T" : "A", w, ok ? "" : " (no fetch)",
             f->spsr);
        if (w == 0xFFFFFFFFu || !ok) {  // ran into unfilled memory: the registers show where the jump came from
            und_page_before(pc);
            logf("und   r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x r7 %08x r12 %08x sp %08x lr %08x",
                 f->r[0], f->r[1], f->r[2], f->r[3], f->r[4], f->r[5], f->r[6], f->r[7], f->r[12],
                 gr_get(f->spsr & 0x1Fu, 13),
                 (f->spsr & 0x1Fu) == MODE_UND ? 0u : gr_get(f->spsr & 0x1Fu, 14));  // lr_und: this trap's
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

void trap_fiq_c(uint32_t lr, uint32_t spsr)
{
    gfatal(N70_FK_FIQ, lr, spsr);
}

// ---------------------------------------------------------------- boot

uint32_t guest_patch_count(void)
{
    return *(volatile uint32_t *)MON_VA_OF(PL_PATCH_BASE);
}

// 'mov<c> pc, lr' needs the mov-pc rewrite only where lr can be odd. An ARMv5 function called with BL returns
// with an even lr (a Thumb caller would have crashed the ARM926), so the rewrite matters only where the code
// itself changes lr: EUSER's floating-point helpers set bit 0 as a flag ('orrne lr, lr, #1'). 'bic pc, lr, #3'
// is a data-processing write of pc, which the A9 does not predict as a return: every one costs a pipeline
// refill. Kept: 'mov pc, Rm' with Rm not lr, and lr returns with a data-processing write of lr in the 256
// words before.
static int movpc_needed(const volatile uint32_t *w, uint32_t off)
{
    uint32_t x = *w, j, y;

    if ((x & 0xFu) != 14u)
        return 1;
    for (j = 1; j <= 256u && j <= off / 4u; j++) {
        y = w[-(int32_t)j];
        if (y >> 28 == 0xFu || (y & 0x0C000000u) || (y >> 12 & 0xFu) != 14u)
            continue;
        if ((y >> 21 & 0xCu) == 0x8u && (y & 0x00100000u))
            continue;                               // tst teq cmp cmn
        if ((y & 0x0E000090u) == 0x00000090u)
            continue;                               // multiplies, extra loads and stores
        if ((y & 0x0FFFFFFFu) == 0x01A0E00Fu)
            continue;                               // mov lr, pc
        return 1;
    }
    return 0;
}

void __attribute__((noreturn)) guest_boot(void)
{
    uint8_t *rom = (uint8_t *)MON_VA_OF(PL_SDRAM_BASE + (PL_ROM_GPA - PL_SDRAM_GPA));
    volatile uint32_t *w;
    uint32_t i, n = guest_patch_count(), bad = 0, ncp15 = 0, off, orig, ndrain = 0, nnative = 0;

    wp_set(0);          // a watchpoint armed by an earlier monitor stays in core 1's debug registers
    g_patch = (const struct patch_entry *)MON_VA_OF(PL_PATCH_BASE + 4u);
    if (!n || n > (PL_PATCH_SIZE - 4u) / 8u)
        gfatal(N70_FK_PATCH, n, 0);
    for (i = 0; i < n; i++) {
        off = g_patch[i].off & ~PATCH_MOVPC;
        orig = g_patch[i].orig;
        w = (volatile uint32_t *)(rom + off);
        if (*w != orig) {
            if (!bad)
                logf("patch %u at rom+%x: %08x, list says %08x", i, off, *w, orig);
            bad++;
            continue;
        }
        if (g_patch[i].off & PATCH_MOVPC) {
            // mov<c> pc, Rm -> bic<c> pc, Rm, #3: ARMv5's 'no interworking' on the A9 too (tools/mkpatch.py)
            if (!movpc_needed(w, off)) {
                nnative++;
                continue;
            }
            *w = (orig & 0xF0000000u) | 0x03C0F003u | (orig & 0xFu) << 16;
            continue;
        }
        if (ncp15 != i)
            gfatal(N70_FK_PATCH, i, ncp15);     // CP15 entries come first: their index is the BKPT's
        ncp15++;
        // 'mcr p15, 0, Rd, c7, c10, 4' (drain write buffer) is CP15DSB on the A9 at PL1: it runs natively
        if ((orig & 0x0FFF0FFFu) == 0x0E070F9Au) {
            ndrain++;
            continue;
        }
        *w = 0xE1200070u | (i >> 4 & 0xFFFu) << 8 | (i & 0xFu);
    }
    if (bad)
        gfatal(N70_FK_PATCH, bad, n);
    nand_fast_install(rom, PL_SDRAM_SIZE - (PL_ROM_GPA - PL_SDRAM_GPA) < 0x01000000u ?
                      PL_SDRAM_SIZE - (PL_ROM_GPA - PL_SDRAM_GPA) : 0x01000000u);
    loader_prio_install(rom, PL_SDRAM_SIZE - (PL_ROM_GPA - PL_SDRAM_GPA) < 0x01000000u ?
                        PL_SDRAM_SIZE - (PL_ROM_GPA - PL_SDRAM_GPA) : 0x01000000u);
    sysap_light_install(rom, PL_SDRAM_SIZE - (PL_ROM_GPA - PL_SDRAM_GPA) < 0x01000000u ?
                             PL_SDRAM_SIZE - (PL_ROM_GPA - PL_SDRAM_GPA) : 0x01000000u);
    keyboard_install(rom);
    g_npatch = ncp15;
    ST->patches = ncp15;
    logf("patched %u CP15 sites (%u drains left native) and %u mov-pc sites (%u lr returns left native); guest starts "
         "at %08x", ncp15 - ndrain, ndrain, n - ncp15 - nnative, nnative, PL_ROM_GPA);
    if (g_nf_ok)
        logf("fast flash reads: mednand read loop at %08x", g_nf_pc - 4u);
    else
        logf("fast flash reads: mednand read loop not found (off)");
    io_reset();
    dev_reset();
    if (ST->fpga && dev_fpga(1))
        logf(dev_fpga_page(0xFFFBC000u) ? "N70 core: keypad and NAND on the FPGA" : "N70 core: keypad on the FPGA");
    cp15_reset(&g_cp, MON_DOMAIN);
    g_gdacr_old = g_cp.dacr;
    real_dacr();
    set_vectors(0);
    for (i = 0; i < 4096u / 32u; i++)
        g_touched[i] = 0;
    g_pool_used = 0;
    g_nfree = 0;
    for (i = 0; i < (PL_SDRAM_SIZE >> 10); i++)
        g_gmap[i] = GMAP_NONE;
    for (i = 0; i < PL_L2POOL_N; i++) {
        g_pool_key[i] = 0;
        g_pool_ref[i] = 0;
    }
    for (i = 0; i < PT_PAGES / 32u; i++)
        g_ptpg[i] = g_ptdirty[i] = g_ptmgr[i] = g_ptevict[i] = 0;
    for (i = 0; i < sizeof g_pt_any / sizeof g_pt_any[0]; i++)
        g_pt_any[i] = 0;
    for (i = 0; i < PT_PAGES; i++)
        g_pb_head[i] = 0;
    for (i = 0; i < PL_L2POOL_N; i++)
        g_pb_in[i] = 0;
    for (i = 0; i < (PL_SDRAM_SIZE >> 20); i++)
        g_pt_mb[i] = 0;
    g_ptp_n = 0;
    g_pt_new = 0;
    publish_mmu();
    dcache_clean_inv_all();
    MCR15(0, 7, 5, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    tlb_all();
    gic_tick_start();
    guest_enter(PL_ROM_GPA, 0xD3u);
}
