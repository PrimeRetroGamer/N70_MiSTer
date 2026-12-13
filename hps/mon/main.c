// SPDX-License-Identifier: GPL-3.0-or-later
// N70 monitor: runs on Cortex-A9 core 1 (taken from Linux by n70ctl), maps its window, boots the guest,
// keeps a heartbeat and a log ring, answers the debug mailbox and parks on request.
// Boot path in start.S, trap entry in vectors.S.
#include "../common/n70_midi_bus.h"
#include "mon.h"
#include "dev.h"
#include "ssi.h"
#include "dsp.h"

#ifndef MON_VERSION
#define MON_VERSION "dev"
#endif

// short-descriptor section attributes (AP=01: PL1 only, domain 0)
#define S_SECT      0x2u
#define S_DOMM      (MON_DOMAIN << 5)   // the window's domain: no access for the guest (vectors.S DACR_*)
#define DACR_MON    0xC0000001u         // domain 15 Manager, domain 0 Client (vectors.S)
#define P_TABLE     0x1u
#define P_WB_OWB    (0x140u | 0x4u | 0x2u)  // small page, as S_WB_OWB
#define P_PL1_RO    0x210u              // APX=1, AP=01
#define S_XN        0x10u
#define S_WB_ONC    (0x4000u | 0x4u)    // normal, inner write-back WA, outer non-cacheable
#define S_WB_OWB    (0x5000u | 0x4u)    // normal, inner and outer write-back WA (the L2)
#define S_NC        0x1000u             // normal, non-cacheable
#define S_DEV       0x4u                // shareable device

// A9 private timer and GIC (PERIPHBASE 0xFFFEC000): the monitor's 100 Hz tick on PPI 29, banked per core
#define PERIPH(pa)      (MON_PERIPH_VA + ((pa) & 0xFFFFFu))
#define PTIMER          PERIPH(0xFFFEC600u)
#define GICC            PERIPH(PL_GICC_BASE)
#define GICD            PERIPH(PL_GICD_BASE)
#define TICK_ID         29u
#define GIRQ_SGI        15u                 // self-targeted SGI: "the guest's IRQ line is up"
_Static_assert((N70_KEYBOARD_PA & ~0xFFFFFu) == PL_NET_BASE, "the keyboard mailbox must stay uncached");
#define HB_GT           2000000u            // heartbeat every 10 ms

// the N70 core's timer interrupt: FPGA-to-HPS interrupt bit 3
#define TIMER_SPI       75u
#define TIMER_SPI_BIT   (1u << (TIMER_SPI % 32u))
#define TIMER_SPI_BANK  (4u * (TIMER_SPI / 32u))
#define TIMER_PRIO      (0x400u + TIMER_SPI)
#define TIMER_TARGET    (0x800u + TIMER_SPI)
// the guest's IRQ from the core's interrupt handlers (rtl/n70_ih.sv): FPGA-to-HPS interrupt bit 2, a level
#define IH_SPI          74u
#define IH_SPI_BIT      (1u << (IH_SPI % 32u))
#define IH_SPI_BANK     (4u * (IH_SPI / 32u))
#define IH_PRIO         (0x400u + IH_SPI)
#define IH_TARGET       (0x800u + IH_SPI)
#define IH_CFG          (0xC00u + 4u * (IH_SPI / 16u))
#define IH_CFG_EDGE     (2u << (2u * (IH_SPI % 16u)))
// start.S c1rst writes these {PA, value, byte_access} triples after an unclean stop.
uint32_t g_gic_c1rst[33];
uint32_t g_gic_c1rst_n;
static uint32_t g_gicc_ctlr, g_gicc_pmr, g_prio;
static int g_tick_on, g_timer_spi, g_ih_spi;

int gic_timer_available(void)
{
    return !(rd32(GICD + 0x100 + TIMER_SPI_BANK) & TIMER_SPI_BIT);
}

int gic_ih_available(void)
{
    return !(rd32(GICD + 0x100 + IH_SPI_BANK) & IH_SPI_BIT);
}
static uint64_t g_last_hb;
static uint64_t g_next_battery_menu;
static uint32_t g_fiq_seen;


void *memcpy(void *d, const void *s, size_t n)
{
    uint8_t *a = d;
    const uint8_t *b = s;
    while (n--)
        *a++ = *b++;
    return d;
}

void *memset(void *d, int c, size_t n)
{
    uint8_t *a = d;
    while (n--)
        *a++ = (uint8_t)c;
    return d;
}

// breadcrumb at PA 0x38080000 + 4n, cleaned to DDR at once: readable with n70ctl peek even before the log works
void crumb(uint32_t n, uint32_t v)
{
    uint32_t a = MON_VA + 0x80000u + n * 4u;

    wr32(a, v);
    dsb();
    MCR15(0, 7, 10, 1, a);
    dsb();
}

static void tlb_flush(void)
{
    dsb();
    MCR15(0, 8, 7, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
}

// the monitor image's pages: code and rodata PL1 read-only for the guest too (an instruction fetch right after
// the DACR switch can still see the guest's DACR), data AP no-access
static uint32_t g_img_l2[256] __attribute__((aligned(1024)));
extern char __rw_start[];

// The window is domain 15 (MON_DOMAIN) with AP no-access everywhere: the monitor (DACR_MON, Manager) is not
// checked, the guest (g_hdacr: domain 15 Client) faults on it, so a wild guest pointer into 0xB0000000.. cannot
// overwrite the monitor image, status page or log.
static int outer_wb(uint32_t pa)
{
    return (pa >= PL_OWB0_LO && pa < PL_OWB0_HI) || (pa >= PL_OWB1_LO && pa < PL_OWB1_HI) ||
           (pa >= PL_OWB2_LO && pa < PL_OWB2_HI) || (pa >= PL_OWB3_LO && pa < PL_OWB3_HI) ||
           (pa >= PL_OWB4_LO && pa < PL_OWB4_HI);
}

// one PL310 operation by PA (offset 0x770 invalidate, 0x7B0 clean, 0x7F0 clean+invalidate) over [lo, hi)
void l2_range(uint32_t op, uint32_t lo, uint32_t hi)
{
    volatile uint32_t *r = (volatile uint32_t *)(MON_PERIPH_VA + (PL_L2C_PA & 0xFFFFFu) + op);

    dsb();
    for (; lo < hi; lo += 32u)
        *r = lo;
    *(volatile uint32_t *)(MON_PERIPH_VA + (PL_L2C_PA & 0xFFFFFu) + 0x730u) = 0;
    dsb();
}

static void l2_owb(uint32_t op)
{
    l2_range(op, PL_OWB0_LO, PL_OWB0_HI);
    l2_range(op, PL_OWB1_LO, PL_OWB1_HI);
    l2_range(op, PL_OWB2_LO, PL_OWB2_HI);
    l2_range(op, PL_OWB3_LO, PL_OWB3_HI);
    l2_range(op, PL_OWB4_LO, PL_OWB4_HI);
}

static void map_window(void)
{
    volatile uint32_t *tt = (volatile uint32_t *)MON_VA_OF(PL_TT_BASE);
    uint32_t i, pa, a, ro = ((uint32_t)__rw_start - MON_VA) >> 12;

    MCR15(0, 3, 0, 0, DACR_MON);
    isb();
    // the L2 may still hold lines of these ranges from an earlier run (stale: n70ctl loaded them anew in
    // DDR): drop them before anything is mapped outer write-back
    tt[MON_PERIPH_VA >> 20] = 0xFFF00000u | S_DEV | S_XN | S_DOMM | S_SECT;
    dcache_clean_all();
    tlb_flush();
    l2_owb(0x770u);
    for (i = 0; i < 256u; i++)
        g_img_l2[i] = (PL_MON_BASE + (i << 12)) | P_WB_OWB | (i < ro ? P_PL1_RO : 0u);
    for (i = 0; i < PL_WIN_SIZE >> 20; i++) {
        pa = PL_WIN_PA + (i << 20);
        if (pa == PL_MON_BASE) {
            tt[(MON_WIN_VA >> 20) + i] = ((uint32_t)g_img_l2 - MON_VA + PL_MON_BASE) | S_DOMM | P_TABLE;
            continue;
        }
        // PL_NET_BASE: the packet queues and, in the same MB, the keyboard mailbox (N70_KEYBOARD_PA)
        if ((pa >= PL_NC_LO && pa < PL_NC_HI) || pa == N70_MIDI_BUS_PA || pa == PL_NET_BASE)
            a = S_NC | S_XN;
        else if (outer_wb(pa))
            a = S_WB_OWB | S_XN;
        else
            a = S_WB_ONC | S_XN;
        tt[(MON_WIN_VA >> 20) + i] = pa | a | S_DOMM | S_SECT;
    }
    tt[MON_PERIPH_VA >> 20] = 0xFFF00000u | S_DEV | S_XN | S_DOMM | S_SECT;
    // the N70 core's bridge: only touched once n70ctl says the core is there (dev_fpga)
    tt[MON_HPS_GP_VA >> 20] = (PL_FPGAMGR_GPI & ~0xFFFFFu) | S_DEV | S_XN | S_DOMM | S_SECT;
    tt[MON_FPGA_VA >> 20] = PL_FPGA_PA | S_DEV | S_XN | S_DOMM | S_SECT;
    tt[MON_FPGA_REGS_VA >> 20] = PL_FPGA_REGS_PA | S_DEV | S_XN | S_DOMM | S_SECT;
    dcache_clean_all();
    // g_img_l2 is in the image, now outer write-back, and the table walker reads DDR
    l2_range(0x7B0u, (uint32_t)g_img_l2 - MON_VA + PL_MON_BASE, (uint32_t)g_img_l2 - MON_VA + PL_MON_BASE + 1024u);
    tlb_flush();
    // from here the walker reads the tables through the L2 as well (PL_OWB4): RGN outer write-back WA (bits 4:3
    // = 01) besides IRGN inner write-back WA. Every table write is cleaned from L1 (tt_sync and the like), which
    // is where the L2 then has it
    MCR15(0, 2, 0, 0, PL_TT_BASE | 0x48u);
    isb();
    tlb_flush();
}

static void unmap_identity(void)
{
    volatile uint32_t *tt = (volatile uint32_t *)MON_VA_OF(PL_TT_BASE);

    tt[PL_MON_BASE >> 20] = 0;
    dcache_clean_all();
    tlb_flush();
}

static void st_init(void)
{
    static const char v[] = MON_VERSION;
    uint32_t i;

    for (i = 0; i < sizeof ST->version; i++)
        ST->version[i] = i < sizeof v ? v[i] : 0;
    ST->layout = N70ST_LAYOUT;
    ST->park_reason = 0;
    ST->fatal = 0;
    ST->restart_req = 0;
    ST->cmd_ack = ST->cmd;
    for (i = 0; i < N70T_N; i++)
        ST->traps[i] = 0;
    dsb();
    ST->magic = N70ST_MAGIC;
}

void gic_tick_start(void)
{
    g_gicc_ctlr = rd32(GICC + 0x0);
    g_gicc_pmr = rd32(GICC + 0x4);
    g_prio = *(volatile uint8_t *)(GICD + 0x400 + TICK_ID);
    g_gic_c1rst[0] = PL_GICD_BASE + 0x180;    // ICENABLER0: tick off
    g_gic_c1rst[1] = 1u << TICK_ID;
    g_gic_c1rst[3] = PL_GICC_BASE + 0x4;
    g_gic_c1rst[4] = g_gicc_pmr;
    g_gic_c1rst[6] = PL_GICC_BASE + 0x0;
    g_gic_c1rst[7] = g_gicc_ctlr;
    g_gic_c1rst_n = 3;
    g_timer_spi = dev_fpga_page(0xFFFB1000u);
    if (g_timer_spi) {
        g_gic_c1rst[9] = PL_GICD_BASE + TIMER_PRIO;
        g_gic_c1rst[10] = *(volatile uint8_t *)(GICD + TIMER_PRIO);
        g_gic_c1rst[11] = 1;      // byte restoration, other SPIs share the word
        g_gic_c1rst[12] = PL_GICD_BASE + TIMER_TARGET;
        g_gic_c1rst[13] = *(volatile uint8_t *)(GICD + TIMER_TARGET);
        g_gic_c1rst[14] = 1;
        g_gic_c1rst[15] = PL_GICD_BASE + 0x280 + TIMER_SPI_BANK;
        g_gic_c1rst[16] = TIMER_SPI_BIT;
        g_gic_c1rst[18] = PL_GICD_BASE + 0x180 + TIMER_SPI_BANK;
        g_gic_c1rst[19] = TIMER_SPI_BIT;
        g_gic_c1rst_n = 7;
    }
    g_ih_spi = g_timer_spi && dev_ih_native();
    if (g_ih_spi) {
        uint32_t *e = &g_gic_c1rst[3u * g_gic_c1rst_n];
        e[0] = PL_GICD_BASE + IH_PRIO;
        e[1] = *(volatile uint8_t *)(GICD + IH_PRIO);
        e[2] = 1;
        e[3] = PL_GICD_BASE + IH_TARGET;
        e[4] = *(volatile uint8_t *)(GICD + IH_TARGET);
        e[5] = 1;
        e[6] = PL_GICD_BASE + 0x180 + IH_SPI_BANK;
        e[7] = IH_SPI_BIT;
        e[8] = 0;
        g_gic_c1rst_n += 3;
    }
    dcache_clean_all();
    wr32(PTIMER + 0x8, 0);
    wr32(PTIMER + 0xC, 1);
    wr32(PTIMER + 0x0, HB_GT);              // PERIPHCLK 200 MHz; re-armed one-shot by timer_arm
    *(volatile uint8_t *)(GICD + 0x400 + TICK_ID) = 0xA0;
    *(volatile uint8_t *)(GICD + 0x400 + GIRQ_SGI) = 0xA0;
    wr32(GICD + 0x100, 1u << TICK_ID | 1u << GIRQ_SGI);
    if (g_timer_spi) {
        *(volatile uint8_t *)(GICD + TIMER_PRIO) = 0xA0;
        *(volatile uint8_t *)(GICD + TIMER_TARGET) = 2u;
        dev_timer_wake();
        wr32(GICD + 0x280 + TIMER_SPI_BANK, TIMER_SPI_BIT);
        wr32(GICD + 0x100 + TIMER_SPI_BANK, TIMER_SPI_BIT);
        logf("N70 core: DMT1/2 on the FPGA");
    }
    if (g_ih_spi) {
        if (rd32(GICD + IH_CFG) & IH_CFG_EDGE)
            wr32(GICD + IH_CFG, rd32(GICD + IH_CFG) & ~IH_CFG_EDGE);
        *(volatile uint8_t *)(GICD + IH_PRIO) = 0xA0;
        *(volatile uint8_t *)(GICD + IH_TARGET) = 2u;
        wr32(GICD + 0x100 + IH_SPI_BANK, IH_SPI_BIT);
        logf("N70 core: interrupt handlers and pin configuration on the FPGA");
    }
    wr32(GICC + 0x4, 0xF0);
    wr32(GICC + 0x0, g_gicc_ctlr | 1u);
    wr32(PTIMER + 0x8, 0x5);                // enable, interrupt, one-shot
    g_last_hb = gtime();
    g_tick_on = 1;
    logf("tick on: gicc ctlr %08x pmr %08x, prio %x", g_gicc_ctlr, g_gicc_pmr, g_prio);
}

static void gic_tick_stop(void)
{
    if (!g_tick_on)
        return;
    uint32_t iar, i;

    wr32(PTIMER + 0x8, 0);
    wr32(PTIMER + 0xC, 1);
    if (g_timer_spi) {
        wr32(GICD + 0x180 + TIMER_SPI_BANK, TIMER_SPI_BIT);
        wr32(GICD + 0x280 + TIMER_SPI_BANK, TIMER_SPI_BIT);
        *(volatile uint8_t *)(GICD + TIMER_PRIO) = (uint8_t)g_gic_c1rst[10];
        *(volatile uint8_t *)(GICD + TIMER_TARGET) = (uint8_t)g_gic_c1rst[13];
    }
    if (g_ih_spi) {
        wr32(GICD + 0x180 + IH_SPI_BANK, IH_SPI_BIT);
        *(volatile uint8_t *)(GICD + IH_PRIO) = (uint8_t)g_gic_c1rst[3u * (g_gic_c1rst_n - 3u) + 1u];
        *(volatile uint8_t *)(GICD + IH_TARGET) = (uint8_t)g_gic_c1rst[3u * (g_gic_c1rst_n - 3u) + 4u];
        g_ih_spi = 0;
    }
    // take whatever is still pending (our SGI, a last tick) so Linux never sees it
    for (i = 0; i < 64; i++) {
        iar = rd32(GICC + 0xC);
        if ((iar & 0x3FFu) >= 1020u)
            break;
        wr32(GICC + 0x10, iar);
    }
    wr32(GICD + 0x180, 1u << TICK_ID);
    *(volatile uint8_t *)(GICD + 0x400 + TICK_ID) = (uint8_t)g_prio;
    wr32(GICC + 0x4, g_gicc_pmr);
    wr32(GICC + 0x0, g_gicc_ctlr);
    g_gic_c1rst_n = 0;
    g_tick_on = 0;
}

void __attribute__((noreturn)) park(uint32_t reason)
{
    gic_tick_stop();
    ST->park_reason = reason;
    dcache_clean_inv_all();
    dsb();
    l2_owb(0x7F0u);
    ST->state = N70ST_STATE_PARKED;
    dsb();
    for (;;)
        __asm__ volatile("wfe");
}

static void prof_set(uint32_t on);

// CPU speed limit (OSD "CPU speed", N70CMD_CPUSPEED), an instruction budget: the guest earns
// g_lim_ipm instructions per ms of wall time and pays for what it executes (A9 PMU counter 0, event 0x68, less
// the monitor's own trap handlers: g_mon_ins). Event 0x68 counts instructions as the A9 renames them, so it also
// counts the wrong path after every mispredicted branch (the A9 has no event for executed instructions): the
// guest's mispredicts (counter 5, event 0x10, less the monitor's: g_mon_misp) are refunded at g_lim_wp16 / 16
// instructions each (exact-count loops on the A9 rename 5.5-6 wrong-path instructions per mispredict in ARM
// code, 6-7 in Thumb, 8 with long straight paths). The balance banks at most LIM_CREDIT_MS of credit, so a phone
// that idled (WFI) never runs a burst faster than an N70, and at most LIM_DEBT_MS of debt. A monitor tick that
// finds the guest behind sleeps core 1 (WFI), but every interrupt the guest can take ends the sleep at once: its
// drivers and timers are served when a real CPU would serve them, and a re-check LIM_RCK later sleeps again if
// it is still behind. Sleeps start only while the guest has IRQs on, never inside a sequence it runs with
// interrupts off (the check comes back LIM_RCK later), and last at most LIM_HOLD (a driver that starts a timer
// and then clears and unmasks its interrupt, the keypad scan of ~2 ms, would lose the expiry). Ticks come every
// LIM_TICK while the limit is on. The limit starts LIM_ARM_S after the monitor (the phone boots at full speed).
// The N70 budget gives a real N70's native 3D benchmark score (99500 per ms: 982, a real N70
// 972-988).
#define LIM_ARM_S       60u
#define LIM_CREDIT_MS   1
#define LIM_DEBT_MS     16
#define LIM_RCK         10000u              // 50 us
#define LIM_POLL        20000u              // 100 us: the longest sleep step (keypad and mailbox polls)
#define LIM_HOLD        200000u             // 1 ms: the longest sleep (half the keypad scan timer)
#define LIM_TICK        20000u              // 100 us: monitor ticks while the limit is on
uint32_t g_guest_idle;                      // 1 while the guest waits in WFI: its budget then is not lost
uint32_t g_thr_k16 = 16u;                   // the slowdown in 1/16 (sound queue margin, dsp.c)
#define LIM_N70         99500u              // instructions per ms of a real N70 (the OSD's Original)
#define LIM_UNLIMITED   0xFFFFu
// OSD CPU speed: percent above LIM_N70 per selector value (6 unlimited, 7 unused: Original)
static const uint16_t g_lim_pct[8] = { 0u, 25u, 50u, 100u, 150u, 200u, LIM_UNLIMITED, 0u };
static uint32_t g_lim_ipm, g_lim_cmd, g_lim_t, g_lim_g, g_lim_m, g_lim_armed, g_lim_wp16 = 104u;
static uint64_t g_lim_rck, g_lim_arm_t;
static int64_t g_lim_bal;
// statistics for n70ctl cmd cpuspeed 1: guest instructions charged, refunded mispredicts, sleep time (5 ns), sleeps, sleeps
// ended by a guest interrupt
static uint32_t g_lim_sn, g_lim_si;
static uint64_t g_lim_sg, g_lim_sm, g_lim_ss, g_lim_st;       // 32 bits wrap after ~40 s at the N70 budget
// budget lost while the guest had work (credit over the cap outside WFI): in all, in the current 100 ms, worst 100 ms
static uint64_t g_lim_lost;
static uint32_t g_lim_lw, g_lim_lwt, g_lim_lmax;

static void lim_account(void)
{
    uint32_t t = gt_lo(), g = guest_ins(), m = guest_misp(), us = (t - g_lim_t) / 200u;
    uint32_t dg = g - g_lim_g, dm = m - g_lim_m, wp = (uint32_t)((uint64_t)dm * g_lim_wp16 / 16u);
    int64_t credit = (int64_t)LIM_CREDIT_MS * g_lim_ipm, debt = (int64_t)LIM_DEBT_MS * g_lim_ipm;

    g_lim_t += us * 200u;
    if (us > 1000u * LIM_DEBT_MS)
        us = 1000u * LIM_DEBT_MS;
    g_lim_bal += (int64_t)((uint64_t)us * g_lim_ipm / 1000u);
    if (g_lim_bal > credit) {
        if (!g_guest_idle) {
            g_lim_lost += (uint64_t)(g_lim_bal - credit);
            g_lim_lw += (uint32_t)(g_lim_bal - credit);
        }
        g_lim_bal = credit;
    }
    if (t - g_lim_lwt >= 20000000u) {
        if (g_lim_lw > g_lim_lmax)
            g_lim_lmax = g_lim_lw;
        g_lim_lw = 0;
        g_lim_lwt = t;
    }
    dg = dg > wp ? dg - wp : 0u;
    g_lim_bal -= dg;
    if (g_lim_bal < -debt)
        g_lim_bal = -debt;
    g_lim_sg += dg;
    g_lim_sm += dm;
    g_lim_g = g;
    g_lim_m = m;
}

// sleep until the budget is back, an interrupt the guest can take is pending, or LIM_HOLD
static void lim_stall(void)
{
    uint32_t t0 = gt_lo(), now, d, id;

    g_lim_sn++;
    for (;;) {
        dev_poll();
        dev_advance();
        if (dev_irq()) {
            g_lim_si++;
            g_lim_rck = gtime() + LIM_RCK;
            break;
        }
        lim_account();
        now = gt_lo();
        if (g_lim_bal >= 0 || now - t0 >= LIM_HOLD || ST->park_req || ST->cmd != ST->cmd_ack ||
            dev_fpga_detaching())
            break;
        id = rd32(GICC + 0x18) & 0x3FFu;    // highest pending: another source than the tick goes its own way
        if (id < 1020u && id != TICK_ID)
            break;
        d = (uint32_t)((uint64_t)-g_lim_bal * 200000u / g_lim_ipm) + 200u;
        if (d > LIM_POLL)
            d = LIM_POLL;
        {
            uint64_t next = dev_next_gt(), g = gtime();
            if (next > g && next - g < d)
                d = (uint32_t)(next - g) + 1u;
        }
        wr32(PTIMER + 0x8, 0);
        wr32(PTIMER + 0xC, 1);
        wr32(PTIMER + 0x0, d);
        wr32(PTIMER + 0x8, 0x5);
        dsb();
        __asm__ volatile("wfi" ::: "memory");
        wr32(PTIMER + 0xC, 1);
        wr32(GICD + 0x280, 1u << TICK_ID);
    }
    g_lim_ss += gt_lo() - t0;
}

static void lim_restart(uint32_t ipm)
{
    g_lim_ipm = ipm;
    g_lim_bal = 0;
    g_lim_t = gt_lo();
    g_lim_g = guest_ins();
    g_lim_m = guest_misp();
    g_lim_sg = g_lim_sm = g_lim_ss = g_lim_lost = 0;
    g_lim_sn = g_lim_si = g_lim_lw = g_lim_lmax = 0;
    g_lim_lwt = g_lim_t;
    g_lim_st = gtime();
}

static void lim_tick(uint32_t cpsr)
{
    uint32_t pct = g_lim_pct[dev_osd() >> N70C_OPT_CPU_SHIFT & 7u];
    uint32_t ipm = g_lim_cmd ? g_lim_cmd : pct == LIM_UNLIMITED ? 0u : LIM_N70 + LIM_N70 * pct / 100u;

    if (!g_lim_arm_t)
        g_lim_arm_t = gtime() + (uint64_t)LIM_ARM_S * 200000000u;
    if (!g_lim_armed && gtime() >= g_lim_arm_t) {
        g_lim_armed = 1;
        logf("cpu speed: limit armed");
    }
    if (!g_lim_armed)
        ipm = 0;
    if (ipm != g_lim_ipm) {
        logf("cpu speed: %u instructions per ms%s", ipm, ipm ? "" : " (no limit)");
        lim_restart(ipm);
        g_thr_k16 = ipm ? 16u * 825000u / ipm : 16u;
        if (g_thr_k16 < 16u)
            g_thr_k16 = 16u;
    }
    if (!ipm)
        return;
    if (g_lim_rck && gtime() >= g_lim_rck)
        g_lim_rck = 0;
    lim_account();
    if (g_lim_bal < 0) {
        if (cpsr & 0x80u)
            g_lim_rck = gtime() + LIM_RCK;
        else
            lim_stall();
    }
}

static void lim_stats(void)
{
    uint64_t span = gtime() - g_lim_st;
    uint32_t ms = (uint32_t)(span / 200000u);

    logf("cpu speed: %u per ms budget; guest ran %u per ms (%u mispredicts per ms refunded x%u/16), slept %u per "
         "mille in %u sleeps (%u ended by its IRQ)", g_lim_ipm, ms ? (uint32_t)(g_lim_sg / ms) : 0u,
         ms ? (uint32_t)(g_lim_sm / ms) : 0u, g_lim_wp16, ms ? (uint32_t)(g_lim_ss / 200u / ms) : 0u,
         g_lim_sn, g_lim_si);
    logf("cpu speed: lost while busy %u per ms; worst 100 ms lost %u", ms ? (uint32_t)(g_lim_lost / ms) : 0u,
         g_lim_lw > g_lim_lmax ? g_lim_lw : g_lim_lmax);
    lim_restart(g_lim_ipm);
}

static void do_cmd(uint32_t c)
{
    switch (c) {
    case N70CMD_NONE:
        break;
    case N70CMD_PING:
        ST->res[0] = ST->arg[0] + 1u;
        logf("ping %08x", ST->arg[0]);
        break;
    case N70CMD_IOTOP:
        io_top();
        break;
    case N70CMD_FPGA:
        ST->res[0] = dev_fpga(0);      // no-op when guest boot already handed the core everything
        logf(!ST->res[0] ? "N70 core: no magic, keypad stays emulated" :
             dev_fpga_page(0xFFFBC000u) ? "N70 core: keypad and NAND on the FPGA (since guest boot)" :
             "N70 core: keypad on the FPGA, NAND emulated");
        break;
    case N70CMD_CLEAN:
        dcache_clean_all();
        ST->res[0] = 1;
        break;
    case N70CMD_PROF:
        prof_set(ST->arg[0]);
        ST->res[0] = 1;
        break;
    case N70CMD_SVCLOG:
        guest_svc_log(ST->arg[0]);
        ST->res[0] = 1;
        break;
    case N70CMD_WATCH:
        guest_watch(ST->arg[0], 24u);
        ST->res[0] = 1;
        break;
    case N70CMD_IMBLOG:
        guest_imb_log(ST->arg[0]);
        ST->res[0] = 1;
        break;
    case N70CMD_POKEVA:
        ST->res[0] = guest_poke(ST->arg[0], ST->arg[1], ST->arg[2]);
        break;
    case N70CMD_RDVA:
        guest_rdva(ST->arg[0], ST->arg[1], (uint32_t *)ST->res);
        break;
    case N70CMD_FNPROBE:
        guest_fn_probe(ST->arg[0], ST->arg[1], ST->arg[2], ST->arg[3]);
        ST->res[0] = 1;
        break;
    case N70CMD_MMCPROF:
        mmc_profile(ST->arg[0] != 0u);
        ST->res[0] = 1;
        break;
    case N70CMD_LCDPROF:
        dev_lcd_profile(ST->arg[0]);
        ST->res[0] = 1;
        break;
    case N70CMD_SIGNAL:
        ssi_set_signal(ST->arg[0]);
        break;
    case N70CMD_BATTERY:
        ssi_set_battery(ST->arg[0]);
        break;
    case N70CMD_INTERNET_SETUP:
        ST->res[0] = ssi_internet_setup();
        break;
    case N70CMD_AUDKEEP:
        ST->res[0] = dsp_aud_keep(ST->arg[0]);
        break;
    case N70CMD_JAUDIO:
        guest_jaudio(ST->arg[0]);
        ST->res[0] = 1;
        break;
    case N70CMD_JAVACLOCK: {
        uint32_t result[4];
        guest_javaclock(ST->arg[0], result);
        for (unsigned i = 0; i < 4; ++i)
            ST->res[i] = result[i];
        break;
    }
    case N70CMD_SWTRACE:
        guest_swtrace(ST->arg[0]);
        ST->res[0] = 1;
        break;
    case N70CMD_PTAUDIT:
        guest_pt_audit(ST->arg[0]);
        ST->res[0] = 1;
        break;
    case N70CMD_EVLOG:
        g_logt = ST->arg[0] != 0u;
        logf("event log %s", g_logt ? "on" : "off");
        ST->res[0] = 1;
        break;
    case N70CMD_CPUSPEED:
        if (ST->arg[0] == 1u)
            lim_stats();
        else if (ST->arg[0] == 3u)
            g_lim_wp16 = ST->arg[1];
        else
            g_lim_cmd = ST->arg[0];
        ST->res[0] = g_lim_ipm;
        break;
    case N70CMD_KEYS:
        dev_keys(ST->arg[0] & 0x0FFFFFFFu);    // the tick's dev_irq() then raises the keypad line
        ST->res[0] = ST->arg[0];
        break;
    case N70CMD_UART: {
        char b[12];
        uint32_t k, n = ST->arg[0] > 12u ? 12u : ST->arg[0];
        for (k = 0; k < n; k++)
            b[k] = (char)(ST->arg[1u + k / 4u] >> (8u * (k % 4u)));
        dev_uart_input(0, b, n);
        ST->res[0] = n;
        break;
    }
    default:
        logf("cmd %u not known", c);
        ST->res[0] = 0xFFFFFFFFu;
    }
    dsb();
    ST->cmd_ack = c;
}

// tripwire: if the first words of the monitor image, status page or log ring are ever overwritten, say when,
// with the guest pc, and repair what the debug tools need
static uint32_t g_img0, g_trips;

static void tripwire(uint32_t pc)
{
    uint32_t img = *(volatile uint32_t *)MON_VA, st = ST->magic, lg = log_check();

    if (!g_img0)
        g_img0 = img;
    if (img == g_img0 && st == N70ST_MAGIC && !lg)
        return;
    if (g_trips++ < 16u)
        logf("tripwire: image %08x status %08x log %s, guest pc %08x", img, st, lg ? "wiped" : "ok", pc);
    if (st != N70ST_MAGIC) {
        ST->layout = N70ST_LAYOUT;
        ST->magic = N70ST_MAGIC;
    }
    *(volatile uint32_t *)MON_VA = g_img0;
}

static void heartbeat(void)
{
    uint64_t now = gtime();

    ST->gt_lo = (uint32_t)now;
    ST->gt_hi = (uint32_t)(now >> 32);
    ST->heartbeat++;
}

// profile 5: guest pc samples at their own jittered 1-3 ms times, not at device events (which would favour the
// code just after I/O traps)
static uint64_t g_samp_next;

static uint32_t g_samp_rnd = 0x2545F491u;

// the private timer fires at the next device event, at least every 10 ms
void timer_arm(void)
{
    uint64_t now, next, cap, d;

    // already fired: leave it pending for the guest's next IRQ window. Re-arming here (on every trap) would
    // clear it, and a guest polling I/O in a loop would never see the tick: no heartbeat, no park
    if (rd32(PTIMER + 0xC) & 1u)
        return;
    now = gtime();
    next = dev_next_gt();
    cap = g_last_hb + HB_GT;
    if (next > cap)
        next = cap;
    if (g_samp_next && next > g_samp_next)
        next = g_samp_next;
    if (g_lim_ipm && next > now + LIM_TICK)
        next = now + LIM_TICK;          // speed limit: a budget check every 100 us
    if (g_lim_rck && next > g_lim_rck)
        next = g_lim_rck;
    d = next > now + 200u ? next - now : 200u;
    if (d > 0xFFFFFFFFull)
        d = 0xFFFFFFFFull;
    wr32(PTIMER + 0x8, 0);
    wr32(PTIMER + 0xC, 1);
    wr32(PTIMER + 0x0, (uint32_t)d);
    wr32(PTIMER + 0x8, 0x5);
}

// end of every monitor entry from the guest: raise the guest's IRQ line if a model asserts it
static void mon_tick(uint32_t pc, uint32_t cpsr);
static void mon_irq_serve(uint32_t pc, uint32_t cpsr);

// The interrupt state can only change through an I/O access, emulated time moving on (dev_advance: timers and
// the queued events of the modem, DSP and card models) or the monitor tick (keys, commands). Most traps are
// CP15 patches and shadow fills that do none of these: skip the check then (it walks every source of all five
// interrupt controller banks).
static uint64_t g_is_ticks;
static uint32_t g_is_io, g_is_any;

void irq_sync(uint32_t pc, uint32_t cpsr)
{
    int tick = 0;

    // the guest may keep IRQs masked for long (EKA1's crash debugger polls with I set): take a due monitor tick
    // here too, so heartbeat, park and the mailbox keep working
    if (rd32(PTIMER + 0xC) & 1u) {
        wr32(PTIMER + 0xC, 1);
        wr32(GICD + 0x280, 1u << TICK_ID);  // and its GIC pending state
        mon_tick(pc, cpsr);
        tick = 1;
    }
    if (!tick && g_is_any && ST->traps[N70T_IO] == g_is_io && dev_ticks() == g_is_ticks)
        return;
    g_is_any = 1;
    g_is_io = ST->traps[N70T_IO];
    g_is_ticks = dev_ticks();
    uint32_t ts = pf_t0();
    if (dev_ih_native()) {
        dev_ih_push();          // the core raises the guest's IRQ on IH_SPI itself
    } else {
        uint32_t s = dev_irq_fiq();
        if (s & 1u)
            wr32(GICD + 0xF00, 2u << 24 | GIRQ_SGI);
        if ((s & 2u) && !g_fiq_seen++)
            logf("guest FIQ requested (not delivered yet)");
    }
    sub_add(PS_IRQ, ts);
    ts = pf_t0();
    timer_arm();
    sub_add(PS_ARM, ts);
}

// every 5 s: where core 1's time went (mon.h PF_*), as per mille of the interval, with counts
static uint32_t g_pf_last;
uint32_t g_prof, g_psub[PS_N], g_logt;

// A9 PMU over the same 5 s: cycles (/64), instructions (0x68), I-TLB refills (0x02), D-TLB refills (0x05),
// I-cache misses (0x01), D-cache refills (0x03), mispredicts (0x10)
static const uint8_t g_pmu_ev[6] = { 0x68, 0x02, 0x05, 0x01, 0x03, 0x10 };
static uint32_t g_pmu_last[7], g_pres_last;

static void pmu_read(uint32_t *v)
{
    uint32_t k;

    for (k = 0; k < 6u; k++) {
        MCR15(0, 9, 12, 5, k);
        __asm__ volatile("isb");
        v[k] = MRC15(0, 9, 13, 2);
    }
    v[6] = MRC15(0, 9, 13, 0);
}

static void pmu_start(void)
{
    uint32_t k;

    for (k = 0; k < 6u; k++) {
        MCR15(0, 9, 12, 5, k);
        __asm__ volatile("isb");
        MCR15(0, 9, 13, 1, g_pmu_ev[k]);
    }
    MCR15(0, 9, 12, 0, 0x8u | 0x1u);        // D (cycles / 64), E
    MCR15(0, 9, 12, 1, 0x8000003Fu);
    __asm__ volatile("isb");
    pmu_read(g_pmu_last);
}

// Read the same PMU counters as the periodic profile. Wall time is from the
// global timer, which keeps advancing while the A9 waits for a guest interrupt.
struct frame_profile {
    uint32_t wall, monitor, idle, cyc, ins, imiss, dtlb, syncs, sync_bytes;
};

uint32_t g_frame_idle, g_frame_syncs, g_frame_sync_bytes;
static struct frame_profile g_frame_last;
static uint32_t g_frame_publish, g_frame_write_us;
static int g_frame_have_last, g_frame_pending;

uint32_t g_mon_ins, g_mon_traps, g_trap_i0, g_mon_misp, g_trap_m0, g_tick_ins, g_tick_time;

// Frame profile event: time (5 ns), guest instructions, monitor traps so far, and the guest
// instruction count and time at the last OS tick dispatch.
void frame_mark(const char *what)
{
    if (g_prof == N70_PROF_FRAME)
        logf("fm %s %u %u %u %u %u", what, gt_lo(), guest_ins(), g_mon_traps, g_tick_ins, g_tick_time);
}

void frame_profile_publish(uint64_t first_write)
{
    frame_mark("P");
    uint64_t now = gtime();
    g_frame_publish = gt_lo();
    g_frame_write_us = first_write <= now ? (uint32_t)((now - first_write) / 200u) : 0;
    g_frame_pending = 1;
}

// Called after the containing C trap handler has been charged to the
// existing counters, so LCD work and the rest of the IRQ are included once.
void frame_profile_finish(void)
{
    if (!g_frame_pending)
        return;

    g_frame_pending = 0;
    struct frame_profile now;
    struct frame_profile *prev = &g_frame_last;
    uint32_t pmu[7];
    pmu_read(pmu);
    now.wall = gt_lo();
    now.monitor = g_pf_c[PF_DFILL] + g_pf_c[PF_DIO] + g_pf_c[PF_DOTHER] +
                  g_pf_c[PF_PCP15] + g_pf_c[PF_PFILL] + g_pf_c[PF_IRQ] + g_pf_c[PF_UND];
    now.idle = g_frame_idle;
    now.cyc = pmu[6];
    now.ins = pmu[0];
    now.imiss = pmu[3];
    now.dtlb = pmu[2];
    now.syncs = g_frame_syncs;
    now.sync_bytes = g_frame_sync_bytes;
    if (g_frame_have_last) {
        uint32_t wall = now.wall - prev->wall, handled = now.monitor - prev->monitor;
        uint32_t idle = now.idle - prev->idle;
        uint32_t active = handled > idle ? handled - idle : 0;
        uint32_t guest = wall > handled ? wall - handled : 0;
        logf("frame work pub %u wall %u guest %u mon %u idle %u draw_to_pub %u",
             g_frame_publish, wall / 200u, guest / 200u, active / 200u, idle / 200u, g_frame_write_us);
        logf("frame pmu cycles64 %u ins %u imiss %u dtlb %u isync %u bytes %u",
             now.cyc - prev->cyc, now.ins - prev->ins, now.imiss - prev->imiss, now.dtlb - prev->dtlb,
             now.syncs - prev->syncs, now.sync_bytes - prev->sync_bytes);
    }
    *prev = now;
    g_frame_have_last = 1;
}

static void prof_set(uint32_t on)
{
    uint32_t k;

    for (k = 0; k < PF_N; k++)
        g_pf_t[k] = g_pf_n[k] = 0;
    g_pf_last = gt_lo();
    g_prof = on;
    g_frame_have_last = g_frame_pending = 0;
    g_mon_traps = 0;
    g_samp_next = on == 5u ? gtime() : 0;
    g_trn = 0;
    if (g_prof)
        pmu_start();
    logf("profile %s", g_prof ? "on (every 5 s)" : "off");
}

static void prof_tick(void)
{
    uint32_t now, span;
    uint32_t k, mon = 0, pm[PF_N], n[PF_N];

    if (!g_prof)
        return;
    now = gt_lo();
    span = now - g_pf_last;

    if (span < 5u * 200000000u)
        return;
    g_pf_last = now;
    for (k = 0; k < PF_N; k++) {
        if (k != PF_DROP && k != PF_LCD)
            mon += g_pf_t[k];
        pm[k] = (uint32_t)((uint64_t)g_pf_t[k] * 1000u / span);
        n[k] = g_pf_n[k];
        g_pf_t[k] = g_pf_n[k] = 0;
    }
    logf("prof %u/1000 in handlers: dfill %u/%u dio %u/%u dother %u/%u cp15 %u/%u pfill %u/%u irq %u/%u",
         (uint32_t)((uint64_t)mon * 1000u / span), pm[0], n[0], pm[1], n[1], pm[2], n[2], pm[3], n[3], pm[4], n[4],
         pm[5], n[5]);
    logf("prof   of which lcd %u/%u drop %u/%u; und %u", pm[6], n[6], pm[7], n[7], n[8]);
    // ns per emulated I/O access: the guest walk of the fill that found I/O, the instruction fetch, its
    // emulation (the device model included), the device model alone, irq_sync after it; then, summed over every
    // trap and still per I/O access, the interrupt state checks and the timer re-arms
    if (n[1])
        logf("prof   per io (ns): walk %u fetch %u emulate %u (device %u) sync %u total %u; all traps: irq %u arm %u",
             g_psub[PS_IO_WALK] * 5u / n[1], g_psub[PS_IO_FETCH] * 5u / n[1], g_psub[PS_IO_EMULATE] * 5u / n[1], g_psub[PS_IO_DEVICE] * 5u / n[1],
             g_psub[PS_IO_SYNC] * 5u / n[1], (uint32_t)((uint64_t)pm[1] * span / 1000u) * 5u / n[1],
             g_psub[PS_IRQ] * 5u / n[1], g_psub[PS_ARM] * 5u / n[1]);
    // ns per guest TLB flush check: L1 entries, coarse tables, page-table pages made read-only again, TLB
    if (n[7])
        logf("prof   per flush (ns): l1 %u tables %u (compares %u, %u tables) protect %u tlb %u", g_psub[PS_FL_L1] * 5u / n[7],
             g_psub[PS_FL_TABLES] * 5u / n[7], g_psub[PS_FL_COMPARE] * 5u / n[7], g_psub[PS_FL_TABLE_N] / n[7], g_psub[PS_FL_PROTECT] * 5u / n[7], g_psub[PS_FL_TLB] * 5u / n[7]);
    // us per 5 s cleaning frames the CPU wrote to DDR for the FPGA; frames presented
    logf("prof   lcd (us/5 s): clean %u; presents %u", g_psub[PS_LCD_CLEAN] / 200u, g_psub[PS_PRESENTS]);
    if (n[1])
        logf("prof   per io (ns): advance %u, data walk %u", g_psub[PS_IO_ADVANCE] * 5u / n[1], g_psub[PS_IO_DATA_WALK] * 5u / n[1]);
    logf("prof   fpga register accesses done in the SMC trap: %u", g_smc_fast);
    g_smc_fast = 0;
    guest_jaudio_log();
    // ns per CP15 BKPT trap: the instruction fetch, the MMU-off check's walk, the action, the loop checks, irq_sync
    if (n[3])
        logf("prof   per cp15 trap (ns): fetch %u walk %u apply %u loops %u", g_psub[PS_CP15_FETCH] * 5u / n[3],
             g_psub[PS_CP15_WALK] * 5u / n[3], g_psub[PS_CP15_APPLY] * 5u / n[3], g_psub[PS_CP15_LOOPS] * 5u / n[3]);
    for (k = 0; k < PS_N; k++)
        g_psub[k] = 0;
    {
        uint32_t v[7], d[7];
        pmu_read(v);
        for (k = 0; k < 7u; k++) {
            d[k] = v[k] - g_pmu_last[k];
            g_pmu_last[k] = v[k];
        }
        // per second: Mcycles, Minstr, then thousands of each event
        logf("pmu/s: cyc %uM ins %uM itlb %uk dtlb %uk imiss %uk drefill %uk mispred %uk; lcd frames %u in 5 s",
             (uint32_t)((uint64_t)d[6] * 64u / 5000000u), d[0] / 5000000u, d[1] / 5000u, d[2] / 5000u, d[3] / 5000u,
             d[4] / 5000u, d[5] / 5000u, dev_presents() - g_pres_last);
        g_pres_last = dev_presents();
        guest_shadow_stats();
        guest_cp15_stats();
    }
}

static void mon_tick(uint32_t pc, uint32_t cpsr)
{
    uint64_t now;
    uint32_t c;

    lim_tick(cpsr);
    now = gtime();
    if (dev_fpga_detaching())
        park(N70ST_PARK_CORE_EXIT);
    if (ST->park_req) {
        logf("park requested, guest at %08x cpsr %08x", pc, cpsr);
        park(N70ST_PARK_REQUEST);
    }
    ST->guest_pc = pc;
    ST->guest_cpsr = cpsr;
    ST->traps[N70T_TICK]++;
    mmc_media_tick();
    guest_watch_tick();
    guest_fix_tick();
    if (g_prof && g_prof < 5u) {       // profile 5 has its own timed samples, 6 uses frame boundaries
        // guest pc samples for n70ctl (profile on): count, then 4096 x 16 words {pc, cpsr, lr_usr, sp_usr, 12
        // words of the user stack} at PL_TRACE_BASE (non-cacheable)
        volatile uint32_t *r = (volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE);
        uint32_t k = r[0] & 4095u, u[14], j;
        guest_user_sample(u, 12u);
        r[16u + 16u * k] = pc;
        r[17u + 16u * k] = cpsr;
        // {pc, cpsr, lr_usr, sp_usr, 2 stack words, running totals in 5 ns of IRQ handling, UND, other data
        // aborts, CP15 traps; then of all monitor handlers, flush checks, I/O traps, fills; I/O trap count; time in
        // 0.1 ms (the tr clock)}
        for (j = 0; j < 4u; j++)
            r[18u + 16u * k + j] = u[j];
        r[22u + 16u * k] = g_pf_c[PF_IRQ];
        r[23u + 16u * k] = g_pf_c[PF_UND];
        r[24u + 16u * k] = g_pf_c[PF_DOTHER];
        r[25u + 16u * k] = g_pf_c[PF_PCP15];
        r[26u + 16u * k] = g_pf_c[PF_DFILL] + g_pf_c[PF_DIO] + g_pf_c[PF_DOTHER] + g_pf_c[PF_PCP15] + g_pf_c[PF_PFILL] +
                           g_pf_c[PF_IRQ] + g_pf_c[PF_UND];
        r[27u + 16u * k] = g_pf_c[PF_DROP];
        r[28u + 16u * k] = g_pf_c[PF_DIO];
        r[29u + 16u * k] = g_pf_c[PF_DFILL] + g_pf_c[PF_PFILL];
        r[30u + 16u * k] = ST->traps[N70T_IO];
        r[31u + 16u * k] = dev_tr_t();
        r[0] = r[0] + 1u;
    }
    if (g_prof == 5u && now >= g_samp_next) {
        // {pc, cpsr, lr_usr, sp_usr, PMU: cycles / 64, instructions, branch mispredicts, D-TLB refills, I-cache misses,
        // D-cache refills; running totals in 5 ns of all monitor handlers, of IRQ handling, of shadow flush checks
        // (within the CP15 and data-abort handlers) and of I/O traps, I/O trap count, time in 0.1 ms}
        volatile uint32_t *r = (volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE);
        uint32_t k = r[0] & 4095u, u[2], v[7];
        guest_user_sample(u, 0);
        pmu_read(v);
        r[16u + 16u * k] = pc;
        r[17u + 16u * k] = cpsr;
        r[18u + 16u * k] = u[0];
        r[19u + 16u * k] = u[1];
        r[20u + 16u * k] = v[6];
        r[21u + 16u * k] = v[0];
        r[22u + 16u * k] = v[5];
        r[23u + 16u * k] = v[2];
        r[24u + 16u * k] = v[3];
        r[25u + 16u * k] = v[4];
        r[26u + 16u * k] = g_pf_c[PF_DFILL] + g_pf_c[PF_DIO] + g_pf_c[PF_DOTHER] + g_pf_c[PF_PCP15] + g_pf_c[PF_PFILL] +
                           g_pf_c[PF_IRQ] + g_pf_c[PF_UND];
        r[27u + 16u * k] = g_pf_c[PF_IRQ];
        r[28u + 16u * k] = g_pf_c[PF_DROP];
        r[29u + 16u * k] = g_pf_c[PF_DIO];
        r[30u + 16u * k] = ST->traps[N70T_IO];
        r[31u + 16u * k] = dev_tr_t();
        r[0] = r[0] + 1u;
        g_samp_rnd ^= g_samp_rnd << 13;
        g_samp_rnd ^= g_samp_rnd >> 17;
        g_samp_rnd ^= g_samp_rnd << 5;
        g_samp_next = now + 200000u + g_samp_rnd % 400000u;
    }
    dev_poll();
    prof_tick();
    if (now - g_last_hb >= HB_GT) {
        dev_keyboard_poll();
        uint32_t t0 = pf_t0();
        // The monitor parks on FPGA reset. Share the selection with Linux so
        // its watcher can keep sampling while stock Main changes bitstreams.
        if ((ST->boot_opts & N70BOOT_BATTERY_MENU) && now >= g_next_battery_menu) {
            ST->battery_menu = dev_osd() >> N70C_OPT_BATTERY_SHIFT & 15u;
            g_next_battery_menu = now + 200000000u;
        }
        dev_lcd_tick();     // pixels the CPU wrote to the panel (frames the LCD DMA sends show at once)
        pf_add(PF_LCD, t0);
        g_last_hb = now;
        heartbeat();
        tripwire(pc);
    }
    c = ST->cmd;
    if (c != ST->cmd_ack)
        do_cmd(c);
}

// IRQ from the guest (only the guest runs with IRQs enabled): the monitor's timer or the guest-IRQ SGI.
// Return 1 to enter the guest's IRQ vector with the native lr_irq / spsr_irq.
static uint32_t trap_irq_c_(struct frame *f);

uint32_t trap_irq_c(struct frame *f)
{
    uint32_t i0 = pf_i0(), t0 = pf_t0(), r = trap_irq_c_(f);

    pf_add(PF_IRQ, t0);
    if (g_prof == N70_PROF_FRAME)
        frame_profile_finish();
    pf_iadd(i0);
    return r;
}

// One interrupt of core 1's own (the monitor tick, the core's wake line): acknowledge and serve it. A guest
// WFI (guest.c) sleeps on through these until the guest itself has an interrupt; 1: it has one now.
static void mon_irq_serve(uint32_t pc, uint32_t cpsr)
{
    uint32_t iar = rd32(GICC + 0xC), id = iar & 0x3FFu;

    if (g_timer_spi && id == TIMER_SPI && dev_fpga_detaching()) {
        wr32(GICC + 0x10, iar);
        park(N70ST_PARK_CORE_EXIT);
    }
    if (g_timer_spi && id == TIMER_SPI) {
        ST->timer_wakes++;
        dev_timer_wake();
    }
    // EOI before mon_tick may park (no return), and an interrupt left active on core 1's GIC interface keeps
    // its running priority at 0xA0 when Linux gets the core back, masking every IPI and the local timer there:
    // Linux would then hang in bringup_cpu
    if (id < 1020u)
        wr32(GICC + 0x10, iar);
    if (id == TICK_ID) {
        wr32(PTIMER + 0xC, 1);
        mon_tick(pc, cpsr);
    }
    dev_advance();
    timer_arm();
}

int mon_wfi_wake(uint32_t pc, uint32_t cpsr)
{
    mon_irq_serve(pc, cpsr);
    return dev_irq();
}

static uint32_t trap_irq_c_(struct frame *f)
{
    mon_irq_serve(f->lr - 4u, f->spsr);
    if (dev_irq()) {
        ST->traps[N70T_GIRQ]++;
        return 1;
    }
    f->lr -= 4u;
    return 0;
}

void mon_main(void)
{
    uint64_t last, now;
    uint32_t c;

    crumb(0, 0xC0DE0001u);
    map_window();
    crumb(0, 0xC0DE0002u);
    unmap_identity();
    crumb(0, 0xC0DE0003u);
    log_init();
    crumb(0, 0xC0DE0004u);
    st_init();
    crumb(0, 0xC0DE0005u);
    logf("n70mon %s on core %u: midr %08x sctlr %08x actlr %08x", MON_VERSION, MRC15(0, 0, 0, 5) & 3u,
         MRC15(0, 0, 0, 0), MRC15(0, 1, 0, 0), MRC15(0, 1, 0, 1));
    ST->state = N70ST_STATE_RUN;
    pmu_start();                            // counter 0 counts instructions for the CPU speed limit
    if (guest_patch_count())
        guest_boot();
    last = gtime();
    for (;;) {
        now = gtime();
        if (now - last >= HB_GT) {
            last = now;
            heartbeat();
        }
        if (ST->park_req) {
            logf("park requested");
            park(N70ST_PARK_REQUEST);
        }
        c = ST->cmd;
        if (c != ST->cmd_ack)
            do_cmd(c);
    }
}
