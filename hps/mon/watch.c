// SPDX-License-Identifier: GPL-3.0-or-later
// The data watchpoint (N70CMD_WATCH), for diagnostics: the A9's two watchpoints on the 8 bytes at a guest VA,
// stores only, any mode. A hit is a debug-event data abort: logged (instruction, registers, old words), both
// watchpoints off until the next monitor tick (the store then completes), where the new words are logged too.
#include "guest.h"

#define MRC14(op1, crn, crm, op2) ({ uint32_t _v; \
    __asm__ volatile("mrc p14, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : "=r"(_v)); _v; })
#define MCR14(op1, crn, crm, op2, v) \
    __asm__ volatile("mcr p14, " #op1 ", %0, c" #crn ", c" #crm ", " #op2 : : "r"((uint32_t)(v)) : "memory")
uint32_t g_wp_on;
static uint32_t g_wp_va, g_wp_hits, g_wp_rearm, g_wp_log;
#define WP_WCR  (1u | 3u << 1 | 2u << 3 | 0xFu << 5)    // enabled, PL0 and PL1, stores, 4 bytes

void wp_set(int on)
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

    mlog("watch: didr %08x dscr %08x auth %08x", didr, dscr, auth);
    if (!va) {
        g_wp_on = 0;
        wp_set(0);
        mlog("watch off (%u hits)", g_wp_hits);
        return;
    }
    if ((auth & 3u) != 3u) {
        mlog("watch: invasive debug not allowed (DBGEN low), not armed");
        return;
    }
    MCR14(0, 1, 0, 4, 0);                   // DBGOSLAR: OS lock off
    isb();
    MCR14(0, 0, 2, 2, dscr | 1u << 15);     // DBGDSCRext: monitor debug mode
    isb();
    dscr = MRC14(0, 0, 1, 0);
    if (!(dscr & 1u << 15)) {
        mlog("watch: monitor debug mode did not stick (dscr %08x), not armed", dscr);
        return;
    }
    g_wp_va = va & ~3u;
    g_wp_hits = g_wp_rearm = 0;
    g_wp_log = nlog ? nlog : 16u;
    g_wp_on = 1;
    wp_set(1);
    mlog("watch: stores to %08x..%08x armed (dscr %08x)", g_wp_va, g_wp_va + 7u, dscr);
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
        mlog("watch:   now %08x %08x", v[0], v[1]);
    }
    wp_set(1);
}

uint32_t wp_hit(struct frame *f, uint32_t pc)
{
    uint32_t v[2], insn = 0, *r = f->r;

    g_wp_hits++;
    if (g_wp_hits <= g_wp_log) {
        wp_words(v);
        guest_insn(pc & ~3u, &insn);        // Thumb: the word holding the halfword
        mlog("watch: hit #%u pc %08x insn %08x cpsr %08x wfar %08x old %08x %08x", g_wp_hits, pc, insn, f->spsr,
             MRC14(0, 0, 6, 0), v[0], v[1]);
        mlog("  r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x r7 %08x", r[0], r[1], r[2], r[3], r[4],
             r[5], r[6], r[7]);
        mlog("  r8 %08x r9 %08x r10 %08x r11 %08x r12 %08x usp %08x ulr %08x ttb %08x", r[8], r[9], r[10], r[11],
             r[12], gr_get(MODE_USR, 13), gr_get(MODE_USR, 14), g_cp.ttbr);
        uint32_t sp = gr_get(MODE_USR, 13), k, j, st[8];
        for (j = 0; j < 4u; j++) {
            for (k = 0; k < 8u; k++) {
                int ok = 1;
                st[k] = gva_rd32(sp + 32u * j + 4u * k, &ok);
            }
            mlog("  [sp+%02x] %08x %08x %08x %08x %08x %08x %08x %08x", 32u * j, st[0], st[1], st[2], st[3], st[4],
                 st[5], st[6], st[7]);
        }
    }
    wp_set(0);
    g_wp_rearm = 1;
    f->lr = pc;             // the store runs again, unwatched
    return 0;
}
