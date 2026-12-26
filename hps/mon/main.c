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

// A9 private timer and GIC (PERIPHBASE 0xFFFEC000): the monitor's 100 Hz tick on PPI 29, banked per core
#define PTIMER          PERIPH(PL_PTIMER_BASE)
#define GICC            PERIPH(PL_GICC_BASE)
#define GICD            PERIPH(PL_GICD_BASE)
enum { PT_LOAD = 0x0, PT_CONTROL = 0x8, PT_STATUS = 0xC };
enum { PT_ONE_SHOT = 0x5 };                 // PT_CONTROL: enable, interrupt, one-shot
enum { GICC_CTLR = 0x0, GICC_PMR = 0x4, GICC_IAR = 0xC, GICC_EOIR = 0x10, GICC_HPPIR = 0x18 };
enum { GICD_ENABLE = 0x100, GICD_DISABLE = 0x180, GICD_UNPEND = 0x280, GICD_PRIORITY = 0x400, GICD_TARGET = 0x800,
       GICD_CONFIG = 0xC00 };
#define TICK_ID         29u
_Static_assert((PL_KEYBOARD_BASE & ~0xFFFFFu) == PL_NET_BASE, "the keyboard mailbox must stay uncached");
#define HB_GT           (10u * GT_PER_MS)   // heartbeat every 10 ms
#define IRQ_PRIO        0xA0u               // the monitor's interrupts, below PMR_OPEN
#define PMR_OPEN        0xF0u
#define CORE1           2u                  // its bit in the GIC's target registers
#define IRQ_ID          0x3FFu              // GICC_IAR and HPPIR: the interrupt; IRQ_NONE and up: none
#define IRQ_NONE        1020u

// the N70 core's timer interrupt: FPGA-to-HPS interrupt bit 3
#define TIMER_SPI       75u
#define TIMER_SPI_BIT   (1u << (TIMER_SPI % 32u))
#define TIMER_SPI_BANK  (4u * (TIMER_SPI / 32u))
#define TIMER_PRIO      (GICD_PRIORITY + TIMER_SPI)
#define TIMER_TARGET    (GICD_TARGET + TIMER_SPI)
// the guest's IRQ from the core's interrupt handlers (rtl/n70_ih.sv): FPGA-to-HPS interrupt bit 2, a level
#define IH_SPI          74u
#define IH_SPI_BIT      (1u << (IH_SPI % 32u))
#define IH_SPI_BANK     (4u * (IH_SPI / 32u))
#define IH_PRIO         (GICD_PRIORITY + IH_SPI)
#define IH_TARGET       (GICD_TARGET + IH_SPI)
#define IH_CFG          (GICD_CONFIG + 4u * (IH_SPI / 16u))
#define IH_CFG_EDGE     (2u << (2u * (IH_SPI % 16u)))

static uint32_t g_gicc_ctlr, g_gicc_pmr, g_prio;
static int g_tick_on;
static uint64_t g_last_hb;
static uint64_t g_next_battery_menu;
uint32_t g_logt;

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

// the monitor image's pages: code and rodata PL1 read-only for the guest too (an instruction fetch right after
// the DACR switch can still see the guest's DACR), data AP no-access
static uint32_t g_img_l2[256] __attribute__((aligned(1024)));
extern char __rw_start[];

static int outer_wb(uint32_t pa)
{
    return (pa >= PL_OWB0_LO && pa < PL_OWB0_HI) || (pa >= PL_OWB1_LO && pa < PL_OWB1_HI) ||
           (pa >= PL_OWB2_LO && pa < PL_OWB2_HI) || (pa >= PL_OWB3_LO && pa < PL_OWB3_HI) ||
           (pa >= PL_OWB4_LO && pa < PL_OWB4_HI);
}

// one L2 operation by physical address over [lo, hi)
void l2_range(uint32_t op, uint32_t lo, uint32_t hi)
{
    volatile uint32_t *r = (volatile uint32_t *)(PERIPH(PL_L2C_PA) + op);

    dsb();
    for (lo &= ~31u; lo < hi; lo += 32u)    // from the line holding lo: an unaligned start misses the last line
        *r = lo;
    wr32(PERIPH(PL_L2C_PA) + L2_SYNC, 0);
    dsb();
}

// ... over what the L2 holds of the phone
static void l2_phone(uint32_t op)
{
    l2_range(op, PL_OWB0_LO, PL_MON_BASE);
    l2_range(op, PL_OWB1_LO, PL_OWB1_HI);
    l2_range(op, PL_OWB2_LO, PL_OWB2_HI);
    l2_range(op, PL_OWB3_LO, PL_OWB3_HI);
}

// The window is domain 15 (MON_DOMAIN) with AP no-access everywhere: the monitor (DACR_MON, Manager) is not
// checked, the guest (g_hdacr: domain 15 Client) faults on it, so a wild guest pointer into 0xB0000000.. cannot
// overwrite the monitor image, status page or log.
static void map_window(void)
{
    volatile uint32_t *tt = (volatile uint32_t *)MON_VA_OF(PL_TT_BASE);
    uint32_t i, pa, a, ro = ((uint32_t)__rw_start - MON_VA) >> 12;

    MCR15(0, 3, 0, 0, DACR_MON);
    isb();
    // the L2 may still hold lines of these ranges from an earlier run (stale: n70ctl loaded them anew in DDR): drop
    // them before anything is mapped outer write-back. The image and the tables are in use: start.S did theirs
    tt[MON_PERIPH_VA >> 20] = 0xFFF00000u | S_DEV | S_XN | S_DOMM | S_SECT;
    dcache_clean_all();
    tlb_flush();
    l2_phone(L2_INVALIDATE);
    for (i = 0; i < 256u; i++)
        g_img_l2[i] = (PL_MON_BASE + (i << 12)) | P_WB_OWB | (i < ro ? P_PL1_RO : 0u);
    for (i = 0; i < PL_WIN_SIZE >> 20; i++) {
        pa = PL_WIN_PA + (i << 20);
        if (pa == PL_MON_BASE) {
            tt[(MON_WIN_VA >> 20) + i] = ((uint32_t)g_img_l2 - MON_VA + PL_MON_BASE) | S_DOMM | P_TABLE;
            continue;
        }
        // PL_NET_BASE: the packet queues and, in the same MB, the keyboard mailbox (PL_KEYBOARD_BASE)
        if ((pa >= PL_NC_LO && pa < PL_NC_HI) || pa == PL_MIDI_BUS_BASE || pa == PL_NET_BASE)
            a = S_NC | S_XN;
        else if (outer_wb(pa))
            a = S_WB_OWB | S_XN;
        else
            a = S_WB_ONC | S_XN;
        tt[(MON_WIN_VA >> 20) + i] = pa | a | S_DOMM | S_SECT;
    }
    tt[MON_PERIPH_VA >> 20] = 0xFFF00000u | S_DEV | S_XN | S_DOMM | S_SECT;
    tt[MON_HPS_GP_VA >> 20] = (PL_FPGAMGR_GPI & ~0xFFFFFu) | S_DEV | S_XN | S_DOMM | S_SECT;
    tt[MON_FPGA_VA >> 20] = PL_FPGA_PA | S_DEV | S_XN | S_DOMM | S_SECT;
    tt[MON_FPGA_REGS_VA >> 20] = PL_FPGA_REGS_PA | S_DEV | S_XN | S_DOMM | S_SECT;
    dcache_clean_all();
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
    g_gicc_ctlr = rd32(GICC + GICC_CTLR);
    g_gicc_pmr = rd32(GICC + GICC_PMR);
    g_prio = *(volatile uint8_t *)(GICD + GICD_PRIORITY + TICK_ID);
    wr32(PTIMER + PT_CONTROL, 0);
    wr32(PTIMER + PT_STATUS, 1);
    wr32(PTIMER + PT_LOAD, HB_GT);              // PERIPHCLK 200 MHz; re-armed one-shot by timer_arm
    *(volatile uint8_t *)(GICD + GICD_PRIORITY + TICK_ID) = IRQ_PRIO;
    wr32(GICD + GICD_ENABLE, 1u << TICK_ID);
    // the core's two interrupts: Linux has no use for them
    *(volatile uint8_t *)(GICD + TIMER_PRIO) = IRQ_PRIO;
    *(volatile uint8_t *)(GICD + TIMER_TARGET) = CORE1;
    ic_timer_wake();
    wr32(GICD + GICD_UNPEND + TIMER_SPI_BANK, TIMER_SPI_BIT);
    wr32(GICD + GICD_ENABLE + TIMER_SPI_BANK, TIMER_SPI_BIT);
    wr32(GICD + IH_CFG, rd32(GICD + IH_CFG) & ~IH_CFG_EDGE);
    *(volatile uint8_t *)(GICD + IH_PRIO) = IRQ_PRIO;
    *(volatile uint8_t *)(GICD + IH_TARGET) = CORE1;
    wr32(GICD + GICD_ENABLE + IH_SPI_BANK, IH_SPI_BIT);
    wr32(GICC + GICC_PMR, PMR_OPEN);
    wr32(GICC + GICC_CTLR, g_gicc_ctlr | 1u);
    wr32(PTIMER + PT_CONTROL, PT_ONE_SHOT);
    g_last_hb = gtime();
    g_tick_on = 1;
    mlog("tick on: gicc ctlr %08x pmr %08x, prio %x", g_gicc_ctlr, g_gicc_pmr, g_prio);
}

static void gic_tick_stop(void)
{
    uint32_t iar, i;

    if (!g_tick_on)
        return;
    wr32(PTIMER + PT_CONTROL, 0);
    wr32(PTIMER + PT_STATUS, 1);
    wr32(GICD + GICD_DISABLE + TIMER_SPI_BANK, TIMER_SPI_BIT);
    wr32(GICD + GICD_UNPEND + TIMER_SPI_BANK, TIMER_SPI_BIT);
    wr32(GICD + GICD_DISABLE + IH_SPI_BANK, IH_SPI_BIT);
    // take whatever is still pending (a last tick) so Linux never sees it
    for (i = 0; i < 64; i++) {
        iar = rd32(GICC + GICC_IAR);
        if ((iar & IRQ_ID) >= IRQ_NONE)
            break;
        wr32(GICC + GICC_EOIR, iar);
    }
    wr32(GICD + GICD_DISABLE, 1u << TICK_ID);
    *(volatile uint8_t *)(GICD + GICD_PRIORITY + TICK_ID) = (uint8_t)g_prio;
    wr32(GICC + GICC_PMR, g_gicc_pmr);
    wr32(GICC + GICC_CTLR, g_gicc_ctlr);
    g_tick_on = 0;
}

void __attribute__((noreturn)) park(uint32_t reason)
{
    uint64_t t0;

    gic_tick_stop();
    ST->park_reason = reason;
    t0 = gtime();
    dcache_clean_inv_all();
    dsb();
    l2_range(L2_CLEAN_INVALIDATE, PL_MON_BASE, PL_OWB4_HI);
    l2_phone(L2_CLEAN_INVALIDATE);
    mlog("parked: caches written out in %u ms", (uint32_t)((gtime() - t0) / GT_PER_MS));
    ST->state = N70ST_STATE_PARKED;
    dsb();
    for (;;)
        __asm__ volatile("wfe");
}

static void do_cmd(uint32_t c)
{
    switch (c) {
    case N70CMD_NONE:
        break;
    case N70CMD_CLEAN:
        dcache_clean_all();
        break;
    case N70CMD_SIGNAL:
        modem_set_signal(ST->arg[0]);
        break;
    case N70CMD_BATTERY:
        modem_set_battery(ST->arg[0]);
        break;
    case N70CMD_INTERNET_SETUP:
        ST->res[0] = provision_send();
        break;
    case N70CMD_EVLOG:
        g_logt = ST->arg[0] != 0u;
        mlog("event log %s", g_logt ? "on" : "off");
        break;
    case N70CMD_CPUSPEED:
        limit_cmd(ST->arg[0]);
        break;
    case N70CMD_STATS:
        limit_stats();
        break;
    case N70CMD_POWER:
        ST->res[0] = (uint32_t)guest_power_key(ST->arg[0] != 0u);
        break;
    default:
        mlog("cmd %u not known", c);
    }
    dsb();
    ST->cmd_ack = c;
}

static void heartbeat(void)
{
    uint64_t now = gtime();

    ST->gt_lo = (uint32_t)now;
    ST->gt_hi = (uint32_t)(now >> 32);
    ST->heartbeat++;
}

// the private timer fires at the next device event, at least every 10 ms
void timer_arm(void)
{
    uint64_t now, next, cap, d;

    // already fired: leave it pending for the guest's next IRQ window. Re-arming here (on every trap) would
    // clear it, and a guest polling I/O in a loop would never see the tick: no heartbeat, no park
    if (rd32(PTIMER + PT_STATUS) & 1u)
        return;
    now = gtime();
    next = dev_next_gt();
    cap = g_last_hb + HB_GT;
    if (next > cap)
        next = cap;
    if (next > limit_next(now))
        next = limit_next(now);
    d = next > now + GT_PER_US ? next - now : GT_PER_US;
    if (d > 0xFFFFFFFFull)
        d = 0xFFFFFFFFull;
    wr32(PTIMER + PT_CONTROL, 0);
    wr32(PTIMER + PT_STATUS, 1);
    wr32(PTIMER + PT_LOAD, (uint32_t)d);
    wr32(PTIMER + PT_CONTROL, PT_ONE_SHOT);
}

// The guest stands still for its speed limit (limit.c): the core sleeps for `d` global timer ticks, or until an
// interrupt
void nap(uint32_t d)
{
    wr32(PTIMER + PT_CONTROL, 0);
    wr32(PTIMER + PT_STATUS, 1);
    wr32(PTIMER + PT_LOAD, d);
    wr32(PTIMER + PT_CONTROL, PT_ONE_SHOT);
    dsb();
    __asm__ volatile("wfi" ::: "memory");
    wr32(PTIMER + PT_STATUS, 1);
    wr32(GICD + GICD_UNPEND, 1u << TICK_ID);
}

// an interrupt other than the tick is waiting
int other_irq_pending(void)
{
    uint32_t id = rd32(GICC + GICC_HPPIR) & IRQ_ID;

    return id < IRQ_NONE && id != TICK_ID;
}

static void mon_tick(uint32_t pc, uint32_t cpsr)
{
    uint64_t now;
    uint32_t c;

    limit_tick(cpsr);
    now = gtime();
    if (core_leaving())
        park(N70ST_PARK_CORE_EXIT);
    if (ST->park_req) {
        mlog("park requested, guest at %08x cpsr %08x", pc, cpsr);
        park(N70ST_PARK_REQUEST);
    }
    ST->guest_pc = pc;
    ST->guest_cpsr = cpsr;
    ST->traps[N70T_TICK]++;
    mmc_media_tick();
    guest_fix_tick();
    ic_poll_dsp();
    if (now - g_last_hb >= HB_GT) {
        keypad_keyboard_poll();
        // The monitor parks on FPGA reset. Share the selection with Linux so
        // its watcher can keep sampling while stock Main changes bitstreams.
        if (now >= g_next_battery_menu) {
            ST->battery_menu = core_osd() >> N70C_OPT_BATTERY_SHIFT & 15u;
            g_next_battery_menu = now + PL_GTIMER_HZ;
        }
        lcd_tick();         // pixels the CPU wrote to the panel (frames the LCD DMA sends show at once)
        g_last_hb = now;
        heartbeat();
    }
    c = ST->cmd;
    if (c != ST->cmd_ack)
        do_cmd(c);
}

// End of every monitor entry from the guest: hand the core the models' interrupt lines, and it raises the guest's IRQ.
// They only change through an I/O access, emulated time moving on (dev_advance: timers and the queued events of the
// modem, DSP and card models) or the monitor tick. Most traps are CP15 patches and shadow fills that do none of these:
// skip the walk over all models then.
void irq_sync(uint32_t pc, uint32_t cpsr)
{
    static uint64_t seen_ticks;
    static uint32_t seen_io, seen_any;
    int tick = 0;

    // the guest may keep IRQs masked for long (EKA1's crash debugger polls with I set): take a due monitor tick
    // here too, so heartbeat, park and the mailbox keep working
    if (rd32(PTIMER + PT_STATUS) & 1u) {
        wr32(PTIMER + PT_STATUS, 1);
        wr32(GICD + GICD_UNPEND, 1u << TICK_ID);  // and its GIC pending state
        mon_tick(pc, cpsr);
        tick = 1;
    }
    if (!tick && seen_any && ST->traps[N70T_IO] == seen_io && dev_ticks() == seen_ticks)
        return;
    seen_any = 1;
    seen_io = ST->traps[N70T_IO];
    seen_ticks = dev_ticks();
    ic_push();
    timer_arm();
}

// One interrupt of core 1's own (the monitor tick, the core's wake line): acknowledge and serve it
static void mon_irq_serve(uint32_t pc, uint32_t cpsr)
{
    uint32_t iar = rd32(GICC + GICC_IAR), id = iar & IRQ_ID;

    if (id == TIMER_SPI && core_leaving()) {
        wr32(GICC + GICC_EOIR, iar);
        park(N70ST_PARK_CORE_EXIT);
    }
    if (id == TIMER_SPI) {
        ST->timer_wakes++;
        ic_timer_wake();
    }
    // EOI before mon_tick may park (no return), and an interrupt left active on core 1's GIC interface keeps
    // its running priority at 0xA0 when Linux gets the core back, masking every IPI and the local timer there:
    // Linux would then hang in bringup_cpu
    if (id < IRQ_NONE)
        wr32(GICC + GICC_EOIR, iar);
    if (id == TICK_ID) {
        wr32(PTIMER + PT_STATUS, 1);
        mon_tick(pc, cpsr);
    }
    dev_advance();
    timer_arm();
}

int mon_wfi_wake(uint32_t pc, uint32_t cpsr)
{
    mon_irq_serve(pc, cpsr);
    return ic_irq();
}

// IRQ from the guest (only the guest runs with IRQs enabled): the monitor's timer or one of the core's.
// Return 1 to enter the guest's IRQ vector with the native lr_irq / spsr_irq.
static uint32_t trap_irq(struct frame *f)
{
    mon_irq_serve(f->lr - 4u, f->spsr);
    if (ic_irq()) {
        ST->traps[N70T_GIRQ]++;
        return 1;
    }
    f->lr -= 4u;
    return 0;
}

uint32_t trap_irq_c(struct frame *f)
{
    uint32_t r;

    trap_begin();
    r = trap_irq(f);
    trap_end();
    return r;
}

void mon_main(void)
{
    map_window();
    unmap_identity();
    log_init();
    st_init();
    mlog("n70mon %s on core %u: midr %08x sctlr %08x actlr %08x", MON_VERSION, MRC15(0, 0, 0, 5) & 3u,
         MRC15(0, 0, 0, 0), MRC15(0, 1, 0, 0), MRC15(0, 1, 0, 1));
    ST->state = N70ST_STATE_RUN;
    limit_init();
    guest_boot();
}
