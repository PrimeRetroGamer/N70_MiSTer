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
       GICD_CONFIG = 0xC00, GICD_SGI = 0xF00 };
#define TICK_ID         29u
#define GIRQ_SGI        15u                 // self-targeted SGI: "the guest's IRQ line is up"
_Static_assert((PL_KEYBOARD_BASE & ~0xFFFFFu) == PL_NET_BASE, "the keyboard mailbox must stay uncached");
#define HB_GT           (10u * GT_PER_MS)   // heartbeat every 10 ms
#define IRQ_PRIO        0xA0u               // the monitor's interrupts, below PMR_OPEN
#define PMR_OPEN        0xF0u
#define CORE1           2u                  // its bit in the GIC's target registers
#define SGI_SELF        (2u << 24)          // GICD_SGI: to the core that asks
#define IRQ_ID          0x3FFu              // GICC_IAR and HPPIR: the interrupt; IRQ_NONE and up: none
#define IRQ_NONE        1020u
#define CRUMBS          (MON_VA + 0x80000u)  // PA 0x38080000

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
static int g_tick_on, g_timer_spi, g_ih_spi;
// as Linux had them: gic_tick_stop puts them back
static uint8_t g_timer_prio, g_timer_target, g_ih_prio, g_ih_target;
static uint64_t g_last_hb;
static uint64_t g_next_battery_menu;
static uint32_t g_fiq_seen;
uint32_t g_logt;

int gic_timer_available(void)
{
    return !(rd32(GICD + GICD_ENABLE + TIMER_SPI_BANK) & TIMER_SPI_BIT);
}

int gic_ih_available(void)
{
    return !(rd32(GICD + GICD_ENABLE + IH_SPI_BANK) & IH_SPI_BIT);
}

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

// how far the start got, cleaned to DDR at once: readable with n70ctl peek even before the log works
static void crumb(uint32_t v)
{
    wr32(CRUMBS, v);
    dsb();
    line_clean(CRUMBS);
    dsb();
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
    // the N70 core's bridge: only touched once n70ctl says the core is there (core_take)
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
    g_timer_spi = core_page(TIMER_PAGE);
    g_ih_spi = g_timer_spi && g_core.ih;
    if (g_timer_spi) {
        g_timer_prio = *(volatile uint8_t *)(GICD + TIMER_PRIO);
        g_timer_target = *(volatile uint8_t *)(GICD + TIMER_TARGET);
    }
    if (g_ih_spi) {
        g_ih_prio = *(volatile uint8_t *)(GICD + IH_PRIO);
        g_ih_target = *(volatile uint8_t *)(GICD + IH_TARGET);
    }
    wr32(PTIMER + PT_CONTROL, 0);
    wr32(PTIMER + PT_STATUS, 1);
    wr32(PTIMER + PT_LOAD, HB_GT);              // PERIPHCLK 200 MHz; re-armed one-shot by timer_arm
    *(volatile uint8_t *)(GICD + GICD_PRIORITY + TICK_ID) = IRQ_PRIO;
    *(volatile uint8_t *)(GICD + GICD_PRIORITY + GIRQ_SGI) = IRQ_PRIO;
    wr32(GICD + GICD_ENABLE, 1u << TICK_ID | 1u << GIRQ_SGI);
    if (g_timer_spi) {
        *(volatile uint8_t *)(GICD + TIMER_PRIO) = IRQ_PRIO;
        *(volatile uint8_t *)(GICD + TIMER_TARGET) = CORE1;
        ic_timer_wake();
        wr32(GICD + GICD_UNPEND + TIMER_SPI_BANK, TIMER_SPI_BIT);
        wr32(GICD + GICD_ENABLE + TIMER_SPI_BANK, TIMER_SPI_BIT);
        mlog("N70 core: DMT1/2 on the FPGA");
    }
    if (g_ih_spi) {
        if (rd32(GICD + IH_CFG) & IH_CFG_EDGE)
            wr32(GICD + IH_CFG, rd32(GICD + IH_CFG) & ~IH_CFG_EDGE);
        *(volatile uint8_t *)(GICD + IH_PRIO) = IRQ_PRIO;
        *(volatile uint8_t *)(GICD + IH_TARGET) = CORE1;
        wr32(GICD + GICD_ENABLE + IH_SPI_BANK, IH_SPI_BIT);
        mlog("N70 core: interrupt handlers and pin configuration on the FPGA");
    }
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
    if (g_timer_spi) {
        wr32(GICD + GICD_DISABLE + TIMER_SPI_BANK, TIMER_SPI_BIT);
        wr32(GICD + GICD_UNPEND + TIMER_SPI_BANK, TIMER_SPI_BIT);
        *(volatile uint8_t *)(GICD + TIMER_PRIO) = g_timer_prio;
        *(volatile uint8_t *)(GICD + TIMER_TARGET) = g_timer_target;
    }
    if (g_ih_spi) {
        wr32(GICD + GICD_DISABLE + IH_SPI_BANK, IH_SPI_BIT);
        *(volatile uint8_t *)(GICD + IH_PRIO) = g_ih_prio;
        *(volatile uint8_t *)(GICD + IH_TARGET) = g_ih_target;
        g_ih_spi = 0;
    }
    // take whatever is still pending (our SGI, a last tick) so Linux never sees it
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
    case N70CMD_PING:
        ST->res[0] = ST->arg[0] + 1u;
        mlog("ping %08x", ST->arg[0]);
        break;
    case N70CMD_IOTOP:
        io_top();
        break;
    case N70CMD_FPGA:
        ST->res[0] = core_take(0);      // no-op when guest boot already handed the core everything
        mlog(!ST->res[0] ? "N70 core: no magic, keypad stays emulated" :
             core_page(NANDC_PAGE) ? "N70 core: keypad and NAND on the FPGA (since guest boot)" :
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
        present_profile(ST->arg[0]);
        ST->res[0] = 1;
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
    case N70CMD_AUDKEEP:
        ST->res[0] = aud_keep(ST->arg[0]);
        break;
    case N70CMD_JAUDIO:
        ST->res[0] = 1;
        guest_jaudio(ST->arg[0]);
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
        mlog("event log %s", g_logt ? "on" : "off");
        ST->res[0] = 1;
        break;
    case N70CMD_CPUSPEED:
        ST->res[0] = limit_cmd(ST->arg[0]);
        break;
    case N70CMD_KEYS:
        keypad_keys(ST->arg[0] & 0x0FFFFFFFu);    // the tick's ic_irq() then raises the keypad line
        ST->res[0] = ST->arg[0];
        break;
    case N70CMD_POWER:
        ST->res[0] = (uint32_t)guest_power_key(ST->arg[0] != 0u);
        break;
    case N70CMD_UART: {
        char b[12];
        uint32_t k, n = ST->arg[0] > 12u ? 12u : ST->arg[0];
        for (k = 0; k < n; k++)
            b[k] = (char)(ST->arg[1u + k / 4u] >> (8u * (k % 4u)));
        uart_input(0, b, n);
        ST->res[0] = n;
        break;
    }
    default:
        mlog("cmd %u not known", c);
        ST->res[0] = 0xFFFFFFFFu;
    }
    dsb();
    ST->cmd_ack = c;
}

// tripwire: if the first words of the monitor image, status page or log ring are ever overwritten, say when,
// with the guest pc, and repair what the debug tools need
static void tripwire(uint32_t pc)
{
    static uint32_t first, trips;
    uint32_t img = *(volatile uint32_t *)MON_VA, st = ST->magic, lg = log_check();

    if (!first)
        first = img;
    if (img == first && st == N70ST_MAGIC && !lg)
        return;
    if (trips++ < 16u)
        mlog("tripwire: image %08x status %08x log %s, guest pc %08x", img, st, lg ? "wiped" : "ok", pc);
    if (st != N70ST_MAGIC) {
        ST->magic = N70ST_MAGIC;
    }
    *(volatile uint32_t *)MON_VA = first;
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
    if (next > prof_next())
        next = prof_next();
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
    guest_watch_tick();
    guest_fix_tick();
    prof_sample(pc, cpsr, now);
    ic_poll();
    prof_tick();
    if (now - g_last_hb >= HB_GT) {
        keypad_keyboard_poll();
        uint32_t t0 = pf_t0();
        // The monitor parks on FPGA reset. Share the selection with Linux so
        // its watcher can keep sampling while stock Main changes bitstreams.
        if ((ST->boot_opts & N70BOOT_BATTERY_MENU) && now >= g_next_battery_menu) {
            ST->battery_menu = core_osd() >> N70C_OPT_BATTERY_SHIFT & 15u;
            g_next_battery_menu = now + PL_GTIMER_HZ;
        }
        if (g_core.on)
            lcd_tick();     // pixels the CPU wrote to the panel (frames the LCD DMA sends show at once)
        pf_add(PF_LCD, t0);
        g_last_hb = now;
        heartbeat();
        tripwire(pc);
    }
    c = ST->cmd;
    if (c != ST->cmd_ack)
        do_cmd(c);
}

// End of every monitor entry from the guest: raise the guest's IRQ line if a model asserts it. That can only change
// through an I/O access, emulated time moving on (dev_advance: timers and the queued events of the modem, DSP and card
// models) or the monitor tick (keys, commands). Most traps are CP15 patches and shadow fills that do none of these:
// skip the check then (it walks every source of all five interrupt controller banks).
void irq_sync(uint32_t pc, uint32_t cpsr)
{
    static uint64_t seen_ticks;
    static uint32_t seen_io, seen_any;
    int tick = 0;
    uint32_t ts;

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
    ts = pf_t0();
    if (g_core.ih) {
        ic_push();          // the core raises the guest's IRQ on IH_SPI itself
    } else {
        uint32_t s = ic_irq_fiq();
        if (s & 1u)
            wr32(GICD + GICD_SGI, SGI_SELF | GIRQ_SGI);
        if ((s & 2u) && !g_fiq_seen++)
            mlog("guest FIQ requested (not delivered yet)");
    }
    sub_add(PS_IRQ, ts);
    ts = pf_t0();
    timer_arm();
    sub_add(PS_ARM, ts);
}

// One interrupt of core 1's own (the monitor tick, the core's wake line): acknowledge and serve it
static void mon_irq_serve(uint32_t pc, uint32_t cpsr)
{
    uint32_t iar = rd32(GICC + GICC_IAR), id = iar & IRQ_ID;

    if (g_timer_spi && id == TIMER_SPI && core_leaving()) {
        wr32(GICC + GICC_EOIR, iar);
        park(N70ST_PARK_CORE_EXIT);
    }
    if (g_timer_spi && id == TIMER_SPI) {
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

// IRQ from the guest (only the guest runs with IRQs enabled): the monitor's timer or the guest-IRQ SGI.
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
    uint32_t i0 = pf_i0(), t0 = pf_t0(), r = trap_irq(f);

    pf_add(PF_IRQ, t0);
    if (g_prof == PROF_FRAME)
        frame_profile_finish();
    pf_iadd(i0);
    return r;
}

void mon_main(void)
{
    uint64_t last, now;
    uint32_t c;

    crumb(0xC0DE0001u);
    map_window();
    crumb(0xC0DE0002u);
    unmap_identity();
    crumb(0xC0DE0003u);
    log_init();
    crumb(0xC0DE0004u);
    st_init();
    crumb(0xC0DE0005u);
    mlog("n70mon %s on core %u: midr %08x sctlr %08x actlr %08x", MON_VERSION, MRC15(0, 0, 0, 5) & 3u,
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
            mlog("park requested");
            park(N70ST_PARK_REQUEST);
        }
        c = ST->cmd;
        if (c != ST->cmd_ack)
            do_cmd(c);
    }
}
