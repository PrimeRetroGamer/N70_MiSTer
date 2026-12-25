// SPDX-License-Identifier: GPL-3.0-or-later
// The shadow page tables: the guest's translation, walked and copied into the tables the A9 uses.
#include "guest.h"
#include "dev.h"

static uint32_t g_pool_used;
// the guest descriptor behind each shadow entry: page entries by pool table, then MBs by L1 index
static volatile uint32_t *const g_gl2 = (volatile uint32_t *)MON_VA_OF(PL_GDESC_BASE);
static volatile uint32_t *const g_gl1 = (volatile uint32_t *)MON_VA_OF(PL_GDESC_BASE + PL_L2POOL_N * 0x400u);
static uint16_t g_pool_free[PL_L2POOL_N];   // pool tables given back by shadow_revalidate
static uint32_t g_nfree;
static uint32_t g_touched[4096 / 32];       // guest L1 indices with a real entry

// a whole guest MB that is RAM, contiguous and section aligned on the host
static int gsec_ram(uint32_t pa)
{
    uint32_t h;

    pa &= 0xFFF00000u;
    h = gpa_host(pa);
    return pa != 0 && h != G_NONE && !(h & 0xFFFFFu) && gpa_host(pa + 0xFFFFFu) == h + 0xFFFFFu;
}

// 0 = ok, else an ARMv5 FSR (domain << 4 | status)
uint32_t gwalk(uint32_t va, int write, int user, struct gw *w)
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
void real_dacr(void)
{
    g_hdacr = (g_cp.control & 1u) ? (g_cp.dacr & ~(3u << (2u * MON_DOMAIN))) | (1u << (2u * MON_DOMAIN))
                                  : DACR_IDENT;
}

static void tt_sync(volatile uint32_t *p)
{
    dsb();
    line_clean((uint32_t)p);    // the table walker reads the L2 and DDR
    dsb();
}

int in_window(uint32_t va)
{
    return va - MON_WIN_VA < MON_WIN_END - MON_WIN_VA;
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
static uint32_t g_st_relink, g_st_new, g_st_reval, g_st_zero;
uint32_t g_st_ft[4], g_st_flskip, g_st_range, g_st_nf, g_st_nf_slow;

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
// does not (the walker reads the L2 and DDR).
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
                line_clean((uint32_t)&t[b]);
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
        line_clean((uint32_t)&t[b]);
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
    g_tt[i] = (PL_L2POOL_BASE + k * 0x400u) | P_TABLE | dom;
    tt_sync(&g_tt[i]);
    g_pool_ref[k]++;
}

// Guest page-table pages (the L1 table and every coarse table a fill walked) are watched: their shadow mappings
// are read-only, a guest write marks the page dirty and maps it writable, and a guest TLB flush checks only the
// entries made from dirty pages, then protects them again. A page that becomes a page-table page while it may
// still be mapped writable makes the next flush a whole drop.
#define PT_PAGES (PL_SDRAM_SIZE >> 12)
#define PT_WORDS (PT_PAGES / 32u)
#define PT_LIST 128u
static uint32_t g_ptpg[PT_WORDS], g_ptdirty[PT_WORDS], g_pt_new;
// pages also mapped in a guest Manager domain, where the A9 ignores AP: checked at every flush while such a
// window is open, and at the flush after it closed. Pages whose shadow entry was evicted from the
// watch list may stay writable: those are checked at every flush (g_ptevict)
static uint32_t g_ptmgr[PT_WORDS], g_ptevict[PT_WORDS];
// a bit per word of the three maps above that may be non-zero: a flush looks only at those words
static uint32_t g_pt_any[(PT_WORDS + 31u) / 32u];
int g_sw_open;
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

int pt_page(uint32_t pa)
{
    uint32_t o = pa - PL_SDRAM_GPA;

    return o < PL_SDRAM_SIZE && (g_ptpg[o >> 17] >> (o >> 12 & 31u) & 1u);
}

// the monitor writes guest RAM at pa: like a guest write there
void shadow_written(uint32_t pa)
{
    if (pt_page(pa))
        pt_flag(g_ptdirty, pa - PL_SDRAM_GPA);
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

// why a page may stay writable behind the protection
enum { WHY_FILL, WHY_EVICTED, WHY_DACR, WHY_N };
static uint32_t g_mgr_why[WHY_N];

static void pt_check_always(uint32_t gpa, uint32_t why)
{
    uint32_t o = gpa - PL_SDRAM_GPA;
    uint32_t *b = why == WHY_EVICTED ? g_ptevict : g_ptmgr;

    if (!(b[o >> 17] >> (o >> 12 & 31u) & 1u))
        g_mgr_why[why]++;
    pt_flag(b, o);
}

static void pt_note(volatile uint32_t *pte, uint32_t page, uint32_t gpa, uint32_t dom)
{
    uint32_t k;

    if ((g_cp.dacr >> (2u * dom) & 3u) == 3u && !g_sw_open)
        pt_check_always(gpa, WHY_FILL);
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
        pt_check_always(g_ptp[k].gpa, WHY_EVICTED);
    }
    g_ptp[k].pte = pte;
    g_ptp[k].page = page;
    g_ptp[k].gpa = gpa;
    g_ptp[k].dom = dom;
}

// diagnostics: guest pcs of DACR writes that put a watched page in a Manager domain (outside the switch)
static uint32_t g_dw_pc[8], g_dw_n[8], g_dw_dacr[8];

// ---- EKA1's process switch opens a Manager window for domain 2 at SW_OPEN and closes it at 0x50013EA0. Inside, it
// stores only to the L1 entries of moving chunks (the guest L1 table), to an array 0x80000 above them (by the same VA),
// to chunk objects, its stack and kernel globals; never to a coarse table. An IRQ in the window leaves it through
// SW_IRQ_OUT (kernel DACR, no Manager domain) and comes back through SW_IRQ_BACK1 or 2 (the process DACR, the window's
// value). So for this window only the L1 table's pages and the array's pages can have been written behind the write
// protection; anything else in a Manager domain is checked at every flush.
#define SW_IRQ_BACK1 0x50011224u
#define SW_IRQ_BACK2 0x50011240u
#define SW_IRQ_OUT   0x50011268u
#define SW_DOMAIN    (3u << (2u * 2u))      // its bits in the DACR
static const uint32_t g_sw_code[][2] = {   // the stores of the helpers that run in the window, the IRQ entry
    { 0x50013F2Cu, 0xE78A300Bu }, { 0x50013F30u, 0xE789200Bu }, { 0x50013F40u, 0xE48A3004u },
    { 0x50013F44u, 0xE4891004u }, { 0x50013F8Cu, 0xE489B004u }, { 0x50013FF8u, 0xE787300Bu },
    { 0x50013FFCu, 0xE78A200Bu }, { 0x5001400Cu, 0xE4873004u }, { 0x50014010u, 0xE48A1004u },
    { 0x5001405Cu, 0xE48B7004u }, { 0x50011264u, 0xE59FC2A0u },
};
static int g_sw_state;          // 0 not checked yet, 1 this ROM, -1 another ROM (no window handling)
static uint32_t g_sw_ttb, g_sw_pg[16], g_sw_npg;   // pages the window can write, for the L1 table at g_sw_ttb

// guest va -> pa by the guest's tables, no permission check; ~0 if not mapped (fine tables: not handled)
uint32_t gtrans(uint32_t va)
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
    mlog("shadow: process switch window %s", g_sw_state > 0 ? "known (L1 table pages only)" : "not this ROM");
    return g_sw_state > 0;
}

// the pages the window may have written are checked at the next flush
static void sw_mark(void)
{
    static uint32_t n;
    uint32_t k, o;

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
        dacr &= ~SW_DOMAIN;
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
            pt_check_always(g_ptp[k].gpa, WHY_DACR);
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

void pt_dacr(uint32_t dacr)
{
    uint32_t pc = ST->guest_pc;

    if (pc == SW_OPEN && sw_check()) {
        g_sw_open = 1;
        g_sw_dacr = dacr;
        sw_mark();
        if (g_sw_state > 0) {
            pt_dacr_general(dacr & ~SW_DOMAIN);     // domain 2 is the window's; other Manager domains as usual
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
        if ((pc == SW_IRQ_BACK1 || pc == SW_IRQ_BACK2) && dacr == g_sw_dacr) {
            pt_dacr_general(dacr & ~SW_DOMAIN);     // back into the window from an IRQ
            return;
        }
        if (pc != SW_IRQ_OUT)                   // out to an IRQ with the kernel DACR: the window waits
            g_sw_open = 0;
    }
    pt_dacr_general(dacr);
}

void shadow_drop_all(void)
{
    uint32_t t0 = pf_t0(), i, b;

    // only the cleared entries' cache lines leave the L1 for the walker
    for (i = 0; i < 4096u / 32u; i++) {
        while (g_touched[i]) {
            b = (uint32_t)__builtin_ctz(g_touched[i]);
            g_touched[i] &= ~(1u << b);
            g_tt[i * 32u + b] = 0;
            dsb();
            line_clean((uint32_t)&g_tt[i * 32u + b]);
        }
    }
    for (i = 0; i < g_pool_used; i++) {
        pool_unkey(i);
        pb_remove(i);
        g_pool_ref[i] = 0;
    }
    // by words: memset goes byte by byte, and this runs often
    for (i = 0; i < PT_WORDS; i++)
        g_ptdirty[i] = g_ptmgr[i] = g_ptevict[i] = 0;
    for (i = 0; i < sizeof g_pt_any / sizeof g_pt_any[0]; i++)
        g_pt_any[i] = 0;
    g_sw_open = 0;
    g_ptp_n = 0;
    g_pt_new = 0;
    g_pool_used = 0;
    g_nfree = 0;
    tlb_flush();
    ST->traps[N70T_DROP]++;
    pf_add(PF_DROP, t0);
}

// a zeroed pool table, its lines out of the L1 for the walker (a reused one still holds old entries there)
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
        line_clean((uint32_t)t + n);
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
    line_clean((uint32_t)&g_tt[j]);
    g_touched[j / 32u] &= ~(1u << (j % 32u));
    return 1;
}

// what a check of page tables did
enum { ENTRY_GONE = 1, PROTECTED = 2 };

// watch-list entry k read-only again, if it still maps its page writable
static uint32_t pt_entry_protect(uint32_t k)
{
    uint32_t e = *g_ptp[k].pte;

    if ((e & 0xFFFFF003u) != (g_ptp[k].page & 0xFFFFF003u) || (e & P_RO))
        return 0;
    *g_ptp[k].pte = e | P_RO;
    dsb();
    line_clean((uint32_t)g_ptp[k].pte);
    return PROTECTED;
}

// all watch-list entries of one page
static uint32_t pt_protect(uint32_t gpa)
{
    uint32_t k, changed = 0;

    for (k = 0; k < g_ptp_n; k++) {
        if (g_ptp[k].gpa != gpa)
            continue;
        changed |= pt_entry_protect(k);
    }
    return changed;
}

// One watched page after a flush: its L1 entries and the coarse tables in it checked, its watch-list entries read-only
// again. protect 0: the caller protects the page's watch-list entries itself (one pass for all checked pages)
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
    mlog("pt audit %s (%u missed changes so far)", on ? "on" : "off", g_pt_audit_hits);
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
                    mlog("pt audit: %s in %08x (pc %08x dacr %08x ttb %08x sw %d)",
                         r & ENTRY_GONE ? "missed change" : "writable, not dirty", gpa,
                         ST->guest_pc, g_cp.dacr, ttb, g_sw_open);
                }
            }
        }
    return changed;
}

// A guest TLB flush (EKA1: every switch to a moving process, which rewrites the L1 entries of the run area).
// Dropping the whole shadow would make the guest refault its working set after each switch, so only entries made from
// page-table pages the guest wrote since are checked: kept when their guest descriptors are unchanged, relinked to the
// table kept for a new coarse table, or dropped.
void shadow_revalidate(void)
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
            uint32_t i;
            for (i = 0; i < npg && i < 32u && pg[i] != g_ptp[k].gpa; i++)
                ;
            if (i == npg || i == 32u)
                continue;
            changed |= pt_entry_protect(k);
        }
    sub_add(PS_FL_PROTECT, ts);
    ts = pf_t0();
    if (changed)
        tlb_flush();
    sub_add(PS_FL_TLB, ts);
}

static void watched_page_stats(void)
{
    uint32_t ttb = g_cp.ttbr & 0xFFFFC000u, w, k, c, m, n = 0, nl = 0, shown = 0;

    for (w = 0; w < PT_WORDS; w++) {
        n += (uint32_t)__builtin_popcount(g_ptmgr[w]);
        nl += (uint32_t)__builtin_popcount(g_ptpg[w]);
    }
    mlog("shadow: %u of %u pt pages always checked; new since: at fill %u, evicted %u, dacr %u; watch list %u",
         n, nl, g_mgr_why[WHY_FILL], g_mgr_why[WHY_EVICTED], g_mgr_why[WHY_DACR], g_ptp_n);
    for (w = 0; w < PT_WORDS && shown < 24u; w++)
        for (m = g_ptmgr[w]; m && shown < 24u; m &= m - 1u) {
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
            mlog("shadow:   mgr page %08x%s, %u tables, domains %04x, pte %08x", gpa,
                 gpa - ttb < 0x4000u ? " (L1 table)" : "", c, dm, va);
            shown++;
        }
    for (k = 0; k < 8u && g_dw_n[k]; k++)
        mlog("shadow:   manager dacr write at %08x: %u (last %08x)", g_dw_pc[k], g_dw_n[k], g_dw_dacr[k]);
    memset(g_dw_n, 0, sizeof g_dw_n);
    memset(g_mgr_why, 0, sizeof g_mgr_why);
}

void guest_shadow_stats(void)
{
    watched_page_stats();
    mlog("shadow: %u pt pages checked, %u paired flushes skipped; %u cache range loops in one trap; %u relinks "
         "unchecked (clean page)", g_st_ptw, g_st_flskip, g_st_range, g_st_relink_skip);
    g_st_ptw = g_st_flskip = g_st_range = g_st_relink_skip = 0;
    if (g_st_nf || g_st_nf_slow)
        mlog("nand: %u blocks read fast, %u by the phone's loop", g_st_nf, g_st_nf_slow);
    g_st_nf = g_st_nf_slow = 0;
    mlog("shadow: %u flushes, %u tables relinked, %u new, %u in use, %u free; %u entries zeroed; faults sect-tr %u "
         "page-tr %u perm %u dom %u", g_st_reval, g_st_relink, g_st_new, g_pool_used, g_nfree, g_st_zero, g_st_ft[0],
         g_st_ft[1], g_st_ft[2], g_st_ft[3]);
    g_st_reval = g_st_relink = g_st_new = g_st_zero = g_st_ft[0] = g_st_ft[1] = g_st_ft[2] = g_st_ft[3] = 0;
}

void shadow_drop_mva(uint32_t va)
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
        tlb_flush();      // the entry also served another MB
        return;
    }
    dsb();
    tlb_drop(va & 0xFFFFF000u);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
}

// Guest pages that are not write-back (C and B both set) there: the ARM926 kernel writes code into them (SecPdd's
// trampoline) and runs it without cleaning, as its writes go to memory. Here every page is write-back and the A9's
// instruction fetch does not see L1 D, so such pages are W^X: a data fill maps them execute-never; an instruction
// fetch cleans the page, invalidates the I-cache and maps it read-only and executable; a write maps it back.
static uint32_t g_wx_n;

int shadow_fill(uint32_t va, int write, int user, int exec, uint32_t *fsr, uint32_t *pa)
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
    if (host == G_NONE && !core_page(w.pa))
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
            mlog("wx: page %08x (pa %08x, cb %u) is in Manager domain %u", va, w.pa, w.cb, w.dom);
    }
    if (g_cp.control & 1u) {
        pt_mark((g_cp.ttbr & 0xFFFFC000u) + (va >> 20) * 4u);
        if ((w.l1 & 3u) == 1u)
            pt_mark(w.l1 & 0xFFFFFC00u);
    }
    if (wx && exec) {
        dsb();
        range_clean(MON_VA_OF(host & ~0xFFFu), 0x1000u);
        icache_drop();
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
        tlb_flush();
    }
    g_gl1[i] = w.l1;
    if (host != G_NONE && w.sect && !wx && gsec_ram(w.pa) && (!e || (e & 3u) == 2u) &&
        !((w.pa & 0xFFF00000u) - PL_SDRAM_GPA < PL_SDRAM_SIZE &&
          g_pt_mb[((w.pa & 0xFFF00000u) - PL_SDRAM_GPA) >> 20])) {
        g_tt[i] = (host & 0xFFF00000u) | S_WB_OWB | S_SECT | dom | (ap & 3u) << 10 | (ap >> 2) << 15;
        tt_sync(&g_tt[i]);
    } else {
        if ((e & 3u) != 1u) {
            if (e) {
                // a section from MMU-off identity or a guest section over non-RAM pages: split it
                g_tt[i] = 0;
                tt_sync(&g_tt[i]);
                tlb_flush();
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
            page = (PL_FPGA_PA + (w.pa & 0x000FF000u)) | P_DEV | P_XN;
        else
            page = (gpa_host(w.pa & ~0xFFFu) & 0xFFFFF000u) | P_WB_OWB | (wx && !exec ? P_XN : 0u);
        page |= (ap & 3u) << 4 | (ap >> 2) << 9;
        if (host != G_NONE && pt_page(w.pa)) {
            uint32_t o = (w.pa & ~0xFFFu) - PL_SDRAM_GPA;
            if (write)
                pt_flag(g_ptdirty, o);
            else
                page |= P_RO;
            pt_note(&t[va >> 12 & 0xFFu], page, w.pa & ~0xFFFu, w.dom);
        }
        t[va >> 12 & 0xFFu] = page;
        tt_sync(&t[va >> 12 & 0xFFu]);
        g_gl2[((e & 0xFFFFFC00u) - PL_L2POOL_BASE) / 4u + (va >> 12 & 0xFFu)] = w.l2;
    }
    g_touched[i / 32u] |= 1u << (i % 32u);
    if (wx && exec) {
        tlb_flush();      // made read-only: no other MB sharing the table may keep it writable in the TLB
        ST->traps[N70T_FILL]++;
        return F_OK;
    }
    // a new entry where the A9 had none (faults are not cached): no branch predictor flush; every removal does one
    dsb();
    tlb_drop(va & 0xFFFFF000u);
    dsb();
    isb();
    ST->traps[N70T_FILL]++;
    return F_OK;
}

// the whole address space into the shadow tables, for the guest's abort handler (guest.c); nth: how many times now
void shadow_fill_space(uint32_t nth)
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
    if (nth <= 8u || !(nth & (nth - 1u)))
        mlog("abort #%u: %u pages put in the shadow tables in %u us%s", nth, nf, (gt_lo() - t0) / GT_PER_US,
             full ? " (shadow pool full: stopped)" : "");
}

void shadow_init(void)
{
    uint32_t i;

    memset(g_touched, 0, sizeof g_touched);
    g_pool_used = 0;
    g_nfree = 0;
    for (i = 0; i < (PL_SDRAM_SIZE >> 10); i++)
        g_gmap[i] = GMAP_NONE;
    memset(g_pool_key, 0, sizeof g_pool_key);
    memset(g_pool_ref, 0, sizeof g_pool_ref);
    memset(g_ptpg, 0, sizeof g_ptpg);
    memset(g_ptdirty, 0, sizeof g_ptdirty);
    memset(g_ptmgr, 0, sizeof g_ptmgr);
    memset(g_ptevict, 0, sizeof g_ptevict);
    memset(g_pt_any, 0, sizeof g_pt_any);
    memset(g_pb_head, 0, sizeof g_pb_head);
    memset(g_pb_in, 0, sizeof g_pb_in);
    memset(g_pt_mb, 0, sizeof g_pt_mb);
    g_ptp_n = 0;
    g_pt_new = 0;
}
