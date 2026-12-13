// SPDX-License-Identifier: GPL-3.0-or-later
// OMAP1710 device models for the native guest. Time is the guest's 32 kHz clock, taken from the A9 global
// timer since guest boot. Interrupt numbers: IH1 line 0-31, or 32 + IH2 line (0-127).
#include "mon.h"
#include "dev.h"
#include "dsp.h"

#define IH1_BASE 0xFFFECB00u
#define IH2_BASE 0xFFFE0000u
#define GT_HZ    200000000ull

// ---------------------------------------------------------------- interrupt handlers

struct ih {
    uint32_t itr, mir, ilr[32];
    int gate;
    uint32_t fiqm;          // lines whose ILR selects FIQ (bit 0), kept with ilr
};

static struct ih g_ih[5];                  // 0 = IH1, 1-4 = IH2 banks 0-3

// ---------------------------------------------------------------- 32 kHz GP timers (dmtimer)

struct dmt {
    uint32_t tclr, tisr, tier, tldr, tmar, count, frac;
};

static const uint32_t g_dmt_base[8] = { 0xFFFB1400u, 0xFFFB1C00u, 0xFFFB2400u, 0xFFFB2C00u,
                                        0xFFFB3400u, 0xFFFB3C00u, 0xFFFB4400u, 0xFFFB4C00u };
static const uint32_t g_dmt_line[8] = { 17, 18, 32 + 6, 32 + 7, 32 + 8, 32 + 22, 32 + 23, 32 + 24 };
static struct dmt g_dmt[8];

static uint32_t dmt_div(const struct dmt *t)
{
    return t->tclr & 0x20u ? 1u << ((t->tclr >> 2 & 7u) + 1u) : 1u;
}

static void dmt_tick(struct dmt *t, uint32_t n)
{
    uint64_t c, steps, to_match;
    uint32_t sh = t->tclr & 0x20u ? (t->tclr >> 2 & 7u) + 1u : 0u;   // dmt_div is a power of two

    if (!(t->tclr & 1u) || !n)
        return;
    steps = ((uint64_t)n + t->frac) >> sh;
    t->frac = (uint32_t)(((uint64_t)n + t->frac) & ((1u << sh) - 1u));
    c = t->count;
    if (t->tclr & 0x40u) {
        to_match = (uint32_t)(t->tmar - t->count);
        // once, when the count reaches TMAR (the FPGA timer the same, rtl/n70_timers.sv)
        if (to_match > 0 && to_match <= steps)
            t->tisr |= 1u;
    }
    c += steps;
    if (c > 0xFFFFFFFFull) {
        t->tisr |= 2u;
        if (t->tclr & 2u) {
            c = t->tldr + (c - 0x100000000ull);
        } else {
            c = 0xFFFFFFFFu;
            t->tclr &= ~1u;
        }
    }
    t->count = (uint32_t)c;
}

static uint64_t dmt_next(const struct dmt *t)
{
    uint64_t d = 0x100000000ull - t->count, m;

    if (!(t->tclr & 1u))
        return ~0ull;
    if (t->tclr & 0x40u) {
        m = (uint32_t)(t->tmar - t->count);
        if (!m)
            m = 0x100000000ull;
        if (m < d)
            d = m;
    }
    return d * dmt_div(t) - t->frac;
}

static int dmt_level(const struct dmt *t)
{
    return (t->tisr & t->tier & 7u) != 0;
}

// ---------------------------------------------------------------- MPU timers (12 MHz, 366 clocks per 32k tick)

struct mput {
    uint32_t cntl, load, value, frac;
};

static const uint32_t g_mpu_base[3] = { 0xFFFEC500u, 0xFFFEC600u, 0xFFFEC700u };
static const uint32_t g_mpu_line[3] = { 26, 30, 16 };
static struct mput g_mpu[3];

static void mpu_expire(int i)
{
    g_ih[0].itr |= 1u << g_mpu_line[i];
}

static void mpu_tick(int i, uint32_t n)
{
    struct mput *t = &g_mpu[i];
    uint64_t clk, steps;
    uint32_t sh;

    if (!(t->cntl & 1u) || !n)
        return;
    sh = (t->cntl >> 2 & 7u) + 1u;
    clk = (uint64_t)n * 366u + t->frac;
    steps = clk >> sh;
    t->frac = (uint32_t)(clk & ((1u << sh) - 1u));
    if (steps <= t->value) {
        t->value -= (uint32_t)steps;
    } else if ((t->cntl & 2u) && t->load) {
        t->value = t->load - (uint32_t)((steps - t->value - 1u) % ((uint64_t)t->load + 1u));
        mpu_expire(i);
    } else {
        t->value = 0;
        t->cntl &= ~1u;
        mpu_expire(i);
    }
}

static uint64_t mpu_next(const struct mput *t)
{
    uint64_t clk;

    if (!(t->cntl & 1u))
        return ~0ull;
    clk = ((uint64_t)t->value + 1u) * (1u << ((t->cntl >> 2 & 7u) + 1u)) - t->frac;
    // no divide instruction on the A9: a 64-bit division is a slow library call, and this runs on every re-arm
    if (clk < 0xFFFFFE00ull)
        clk = ((uint32_t)clk + 365u) / 366u;
    else
        clk = (clk + 365u) / 366u;
    return clk ? clk : 1u;
}

// ---------------------------------------------------------------- GPIO banks

struct gpio {
    uint32_t irqst, irqen, wake, dout, dir, edge1, edge2, inputs;
};

static const uint32_t g_gpio_base[4] = { 0xFFFBE400u, 0xFFFBEC00u, 0xFFFBB400u, 0xFFFBBC00u };
static const uint32_t g_gpio_line[4] = { 14, 32 + 40, 32 + 41, 32 + 48 };
static struct gpio g_gpio[4];

// ---------------------------------------------------------------- UARTs, SoSSI, keypad

struct uart {
    uint32_t lcr;
    char line[128];
    uint32_t n;
    char tail[16];          // last characters sent, for the held inputs
    char rx[64];
    uint32_t rx_r, rx_w, gap;
    uint32_t idle;          // LSR polls since the last character sent
};

// UART1 inputs queued once the output ends with a trigger, in order:
// the EKA1 debug monitor's password, then 'f' (fault info) at its prompt
static const char *const g_held[][2] = { { "Password: ", "replacement\r" }, { "\n.", "f\r" } };
static uint32_t g_held_n;

static const uint32_t g_uart_base[3] = { 0xFFFB0000u, 0xFFFB0800u, 0xFFFB9800u };
static struct uart g_uart[3];

#define SOSSI_BASE  0xFFFBAC00u
#define KEYPAD_BASE 0xFFFB5000u
#define KEYPAD_LINE (32u + 1u)
static uint32_t g_kbc = 0x7F, g_kbd_mask = 1, g_keys_down;   // keys: bit row*4+col (n70ctl)
static int g_fpga;              // the keypad lives in the N70 core (dev_fpga)
static int g_fpga_timers, g_fpga_gp;
static int g_fpga_aud;          // audio out (rtl/n70_audio.sv, fed by mon/dsp.c)
static uint32_t g_lcd_backlight;   // N70C_BACKLIGHT level, kept for the next dev_fpga
static uint32_t g_fpga_timer_levels;
#define TIMER_PAGE 0xFFFB1000u
static int g_fpga_nand;         // ... the NAND controller too (handed over at guest boot only)
static int g_fpga_nfast;        // ... with the monitor's port for fast reads
#define NANDC_PAGE  0xFFFBC000u     // NAND controller (0xFFFBCC00); nothing else of the page is used
#define CONF_PAGE   0xFFFE1000u     // configuration module (pin multiplexing): words keep what was written
// Its interrupt level, cached: dev_irq() runs on every exit to the guest, a bridge read takes about a
// microsecond. Read again on the monitor tick and on interrupt controller accesses, and on every check while
// high, so a level the guest masks natively drops at once.
static uint32_t g_kirq;
#define FPGA_REG(o)     (*(volatile uint32_t *)(MON_FPGA_REGS_VA + (o)))
#define FPGA_KBD(o)     (*(volatile uint32_t *)(MON_FPGA_VA + (KEYPAD_BASE & 0xFFFFFu) + (o)))
#define FPGA_DEV(pa, t) (*(volatile t *)(MON_FPGA_VA + ((pa) & 0xFFFFFu)))

// an emulated access to a page the core serves (the guest maps them natively once handed over; this catches
// what still traps, at the guest's access size: NAND data reads are byte reads)
static uint32_t fpga_read(uint32_t pa, unsigned size)
{
    if (size == 1)
        return FPGA_DEV(pa, uint8_t);
    if (size == 2)
        return FPGA_DEV(pa & ~1u, uint16_t);
    return FPGA_DEV(pa & ~3u, uint32_t);
}

static void fpga_write(uint32_t pa, unsigned size, uint32_t v)
{
    if (size == 1)
        FPGA_DEV(pa, uint8_t) = (uint8_t)v;
    else if (size == 2)
        FPGA_DEV(pa & ~1u, uint16_t) = (uint16_t)v;
    else
        FPGA_DEV(pa & ~3u, uint32_t) = v;
}

// The stock scheduler arms DMT2 for 512 counts at a time. Hold at the
// end of the tick if the hardware compare fired but its guest ISR is pending.
int dev_subtick_us(uint32_t *us)
{
    if (!g_fpga_timers)
        return 0;
    uint32_t count = fpga_read(g_dmt_base[1] + 0x28u, 4);
    uint32_t next = fpga_read(g_dmt_base[1] + 0x38u, 4);
    uint32_t phase = count - (next - 512u);
    if (phase >= 1024u)
        return 0;
    if (phase > 511u)
        phase = 511u;
    *us = (phase * 15625u) >> 9;
    return 1;
}

uint32_t dev_fpga_read(uint32_t pa, unsigned size) { return fpga_read(pa, size); }
void dev_fpga_write(uint32_t pa, unsigned size, uint32_t v) { fpga_write(pa, size, v); }
static uint32_t g_present_n;
static uint32_t g_shown;            // the scan-out slot the core shows, 0 before the first frame
static int g_fpga_copy;
// The interrupt handlers in the core (rtl/n70_ih.sv): with them the guest maps the IH1 page (MPU timers, clocks)
// and the IH2 page (ULPD) natively, the core raises the guest's IRQ on GIC SPI 74, and the monitor only writes
// the levels of the sources it still models (g_ih_sw: what the core has). The model below (g_ih) then sits idle.
// The profile hooks in ih_read (OS tick timing, the 'sir' trace lines) only see interrupts the model dispatches.
static int g_fpga_ih;
static uint32_t g_ih_sw[5];
static uint32_t g_dsp_resets;       // the core's count of ARM_RSTCT1 resets last seen
static struct {
    uint64_t ticks;
    uint32_t enabled, copies, peak;
} g_lcd_profile;

void dev_lcd_profile(uint32_t mode)
{
    if (mode) {
        g_lcd_profile = (__typeof__(g_lcd_profile)){0};
        g_lcd_profile.enabled = 1;
        lcd_stats(1);
    } else if (g_lcd_profile.enabled) {
        g_lcd_profile.enabled = 0;
        lcd_stats(0);
        logf("lcd profile: %u frames shown, %u us total copy cost, max %u us", g_lcd_profile.copies,
             (uint32_t)(g_lcd_profile.ticks / 200u), g_lcd_profile.peak / 200u);
    }
}

int dev_can_copy(void)
{
    return g_fpga_copy;
}

void dev_copy(uint32_t src, uint32_t dst, uint32_t bytes)
{
    dev_copy_px(src, dst, bytes, 0);
}

// expand: the source is RGB565 pixels and dst (16-byte aligned) gets them as XRGB, twice the bytes
void dev_copy_px(uint32_t src, uint32_t dst, uint32_t bytes, int expand)
{
    FPGA_REG(N70C_COPY_SOURCE) = src;
    FPGA_REG(N70C_COPY_DEST) = dst;
    FPGA_REG(N70C_COPY) = bytes / 8u | (expand ? N70C_COPY_565 : 0u);
    uint32_t started = gt_lo();
    while (FPGA_REG(N70C_COPY) & 1u) {
        if (gt_lo() - started > 20000000u) {
            logf("fpga copy timeout: %08x -> %08x (%u bytes)", src, dst, bytes);
            park(N70ST_PARK_FATAL);
        }
    }
    dsb();
}

static uint32_t lcd_copy_slot(void)
{
    uint32_t queued = FPGA_REG(N70C_FB_BASE) & ~7u;
    uint32_t reading = FPGA_REG(N70C_FB_READING);
    for (uint32_t slot = 0; slot < PL_PRESENT_SLOTS; slot++) {
        uint32_t pa = PL_PRESENT_BASE + slot * PL_PRESENT_STRIDE;
        // The scan-out can finish or start a read while we choose. It can only start from queued.
        if (pa + 0x20u != queued && pa + 0x20u != reading)
            return pa;
    }
    __builtin_unreachable();
}

// ---------------------------------------------------------------- time

static uint64_t g_t0;           // global timer at guest boot
static uint64_t g_t_next;       // global timer when the next 32 kHz tick is due (0: work it out)
static uint64_t g_ticks;        // 32 kHz ticks done
static uint64_t g_t_cur;        // the tick g_t_next was worked out from

// GT_HZ / 32768 is exactly 390625 / 64: no division
static uint64_t gt_of_ticks(uint64_t t)
{
    return g_t0 + (t * 390625u >> 6);
}

static int dmt_native(uint32_t i)
{
    return g_fpga_timers && i < 2u;
}

// the device lines of every bank in one pass (m[0] IH1, m[1-4] IH2 banks 0-3), without IH2's cascade into
// IH1 line 0. This runs after every trap that touched a device or moved time, so it walks each source once.
static void all_levels(uint32_t *m)
{
    uint32_t i, rows = 0;

    m[0] = m[1] = m[2] = m[3] = m[4] = 0;
    for (i = 0; i < 8; i++)
        if (!dmt_native(i) && dmt_level(&g_dmt[i]))
            m[g_dmt_line[i] >> 5] |= 1u << (g_dmt_line[i] & 31u);
    if (g_fpga_timer_levels && !g_fpga_ih) {
        g_fpga_timer_levels = FPGA_REG(N70C_IRQ) >> 1 & 3u;
        m[0] |= g_fpga_timer_levels << 17;
    }
    for (i = 0; i < 4; i++)
        if (g_gpio[i].irqst & g_gpio[i].irqen)
            m[g_gpio_line[i] >> 5] |= 1u << (g_gpio_line[i] & 31u);
    if (g_fpga_ih) {
        rows = 0;
    } else if (g_fpga) {
        if (g_kirq)
            g_kirq = FPGA_REG(N70C_IRQ) & 1u;
        rows = g_kirq;
    } else {
        for (i = 0; i < 28; i++)
            if ((g_keys_down >> i & 1u) && (~g_kbc >> (i & 3u) & 1u))
                rows = 1;
        rows = rows && !(g_kbd_mask & 1u);
    }
    if (rows)
        m[KEYPAD_LINE >> 5] |= 1u << (KEYPAD_LINE & 31u);
    lcd_levels(m);
    dev_ext_levels(m);
}

// pending lines of every bank (p[0-4]) and IH1's levels as its ITR reads them (p[5]); IH1 line 0 is IH2's IRQ
// output (an ungated bank with an unmasked IRQ line)
static void all_pending(uint32_t *p)
{
    uint32_t k, ih2 = 0;

    all_levels(p);
    for (k = 1; k <= 4; k++) {
        p[k] = (g_ih[k].itr | p[k]) & ~g_ih[k].mir;
        if (!g_ih[k].gate && (p[k] & ~g_ih[k].fiqm))
            ih2 = 1;
    }
    p[5] = p[0] | ih2;
    p[0] = (g_ih[0].itr | p[5]) & ~g_ih[0].mir;
}

// the core's handlers: hand it the levels of the sources the monitor models, where they changed
void dev_ih_push(void)
{
    uint32_t m[5], k;

    all_levels(m);
    for (k = 0; k < 5; k++)
        if (m[k] != g_ih_sw[k]) {
            g_ih_sw[k] = m[k];
            FPGA_REG(N70C_IH_LEVELS + 4u * k) = m[k];
        }
}

int dev_ih_native(void)
{
    return g_fpga_ih;
}

void dev_pending(uint32_t *p)
{
    uint32_t k, base;

    if (!g_fpga_ih) {
        all_pending(p);
        return;
    }
    for (k = 0; k < 5; k++) {
        base = k ? IH2_BASE + 0x100u * (k - 1u) : IH1_BASE;
        p[k] = FPGA_DEV(base, uint32_t) & ~FPGA_DEV(base + 4u, uint32_t);
    }
    p[5] = 0;
}

static uint32_t bank_levels(uint32_t bank)
{
    uint32_t m[5];

    all_levels(m);
    return m[bank];
}

static uint32_t ih1_levels(void)
{
    uint32_t p[6];

    all_pending(p);
    return p[5];
}

static uint32_t ih_pend(int k)
{
    uint32_t p[6];

    all_pending(p);
    return p[k];
}

// bit 0: the guest's IRQ, bit 1: its FIQ
uint32_t dev_irq_fiq(void)
{
    uint32_t p[6];

    if (g_fpga_ih) {
        dev_ih_push();
        dsb();
        return FPGA_REG(N70C_IH_STATE) & 3u;
    }
    all_pending(p);
    return (!g_ih[0].gate && (p[0] & ~g_ih[0].fiqm) ? 1u : 0u) | ((p[0] & g_ih[0].fiqm) ? 2u : 0u);
}

int dev_irq(void)
{
    return dev_irq_fiq() & 1u;
}

static int ih_best(int k, uint32_t p)
{
    int best = -1, n;

    for (n = 0; n < 32; n++)
        if (p >> n & 1u)
            if (best < 0 || (g_ih[k].ilr[n] >> 2 & 0x1Fu) < (g_ih[k].ilr[best] >> 2 & 0x1Fu))
                best = n;
    return best;
}

void dev_poll(void)
{
    if (g_fpga) {
        uint32_t levels = FPGA_REG(N70C_IRQ);
        g_kirq = levels & 1u;
        if (g_fpga_timers)
            g_fpga_timer_levels = levels >> 1 & 3u;
        if (g_fpga_ih) {
            // ARM_RSTCT1 sits in the IH1 page: a reset since the last look, even one already released, restarts
            // the fake DSP as the trapped write did
            uint32_t resets = levels >> N70C_IRQ_DSP_RESETS_SHIFT & 0xFFu;
            if (resets != g_dsp_resets) {
                g_dsp_resets = resets;
                dsp_reset_line(0);
            }
            dsp_reset_line(levels & N70C_IRQ_DSP_RUN ? 4u : 0u);
        }
    }
}

// The RM-84 keypad table maps row 3, column 1 to scan code zero. Its
// interrupt schedules the stock keypad DFC without injecting a phone key.
void dev_keyboard_poll(void)
{
    static int armed;
    int pending = guest_keyboard_pending();
    if (g_fpga && (pending || armed)) {
        const uint32_t wake = 1u << 13;
        uint32_t current = FPGA_REG(N70C_KEYS_SW);
        uint32_t next = (current & ~wake) | (pending ? wake : 0u);
        if (next != current)
            FPGA_REG(N70C_KEYS_SW) = next;
        armed = pending;
    }
}

void dev_timer_wake(void)
{
    FPGA_REG(N70C_TIMER_ACK) = 1;
    dsb();                      // release the FPGA line before EOI
    dev_poll();
}

// profile 3: a short trace of interrupt dispatch, MPU timer programming and LCD presents, in 0.1 ms
uint32_t g_trn;
#define TR(...) do { if (g_prof == 3u && g_trn < 4000u) { g_trn++; logf(__VA_ARGS__); } } while (0)
static uint32_t tr_t(void)
{
    return (uint32_t)((gtime() - g_t0) / (GT_HZ / 10000u));
}

// WFI trace (profile 3): idle start and length, in 0.1 ms; the dispatch after it names the wake source
void dev_tr_wfi(uint32_t t0, uint32_t t1)
{
    TR("tr %u wfi %u", t0, t1 - t0);
}

uint32_t dev_tr_t(void)
{
    return tr_t();
}

static uint64_t g_ostick_last;
static uint32_t g_ostick_dup;

static uint32_t ih_read(int k, uint32_t off, int *hit)
{
    struct ih *h = &g_ih[k];
    int j, last, n;

    dev_poll();
    *hit = 1;
    if (off == 0x00)
        return h->itr | (k == 0 ? ih1_levels() : bank_levels((uint32_t)k));
    if (off == 0x04)
        return h->mir;
    if (off == 0x10 || off == 0x14) {
        // IH2 bank 0's SIR also reports banks 1-3 as 32 * bank + line
        last = k == 1 ? 4 : k;
        for (j = k; j <= last; j++) {
            uint32_t p = ih_pend(j), f = g_ih[j].fiqm;
            n = ih_best(j, off == 0x10 ? p & ~f : p & f);
            if (n >= 0) {
                g_ih[j].itr &= ~(1u << n);
                h->gate = g_ih[j].gate = 1;
                if (j == 0 && n == 18 && g_prof == N70_PROF_FRAME) {
                    extern uint32_t g_tick_ins, g_tick_time;
                    g_tick_ins = guest_ins();
                    g_tick_time = gt_lo();
                }
                if (j == 0 && n == 18 && g_prof) {
                    // the OS tick dispatched again within 1 ms (stats with the frame histogram)
                    uint64_t now = gtime();
                    if (now - g_ostick_last < GT_HZ / 1000u)
                        g_ostick_dup++;
                    g_ostick_last = now;
                }
                TR("tr %u sir %u.%u", tr_t(), j, n);
                return 32u * (uint32_t)(j - k) + (uint32_t)n;
            }
        }
        return 0;
    }
    if (off >= 0x1C && off < 0x9C)
        return h->ilr[(off - 0x1C) >> 2];
    *hit = 0;
    return 0;
}

static void ih_write(int k, uint32_t off, uint32_t v)
{
    struct ih *h = &g_ih[k];
    int j;

    if (off == 0x00)
        h->itr &= v;
    else if (off == 0x04)
        h->mir = v;
    else if (off == 0x18) {
        if (v & 3u) {
            h->gate = 0;
            if (k == 1)
                for (j = 2; j <= 4; j++)
                    g_ih[j].gate = 0;
        }
    } else if (off >= 0x1C && off < 0x9C) {
        h->ilr[(off - 0x1C) >> 2] = v;
        h->fiqm = (h->fiqm & ~(1u << ((off - 0x1C) >> 2))) | (v & 1u) << ((off - 0x1C) >> 2);
    }
    else if (off == 0x9C)
        h->itr |= v;
}

// ---------------------------------------------------------------- time advance

void dev_advance(void)
{
    uint64_t now = gtime(), t;

    // I/O comes in bursts well inside one 30 us tick: no 64-bit division then
    if (now < g_t_next)
        return;
    // usually just one tick on: no division then either
    if (g_t_next && now < gt_of_ticks(g_t_cur + 2u))
        t = g_t_cur + 1u;
    else
        t = (now - g_t0) * 32768u / GT_HZ;
    g_t_cur = t;
    g_t_next = gt_of_ticks(t + 1u);
    uint32_t n, i;

    if (t <= g_ticks)
        return;
    n = t - g_ticks > 0x40000000u ? 0x40000000u : (uint32_t)(t - g_ticks);
    g_ticks = t;
    for (i = 0; i < 8; i++)
        if (!dmt_native(i))
            dmt_tick(&g_dmt[i], n);
    for (i = 0; i < 3; i++)
        mpu_tick((int)i, n);
    dev_ext_tick(n);
}

uint64_t dev_next_gt(void)
{
    uint64_t d = ~0ull, x;
    uint32_t i;

    for (i = 0; i < 8; i++) {
        if (dmt_native(i))
            continue;
        x = dmt_next(&g_dmt[i]);
        if (x < d)
            d = x;
    }
    for (i = 0; i < 3; i++) {
        x = mpu_next(&g_mpu[i]);
        if (x < d)
            d = x;
    }
    x = dev_ext_next();
    if (x < d)
        d = x;
    if (d == ~0ull)
        return ~0ull;
    return gt_of_ticks(g_ticks + (d ? d : 1u));
}

uint64_t dev_ticks(void)
{
    return g_ticks;
}

void dev_reset(void)
{
    uint8_t *p;
    uint32_t i;

    for (p = (uint8_t *)g_ih, i = 0; i < sizeof g_ih; i++)
        p[i] = 0;
    for (i = 0; i < 5; i++)
        g_ih[i].mir = 0xFFFFFFFFu;
    for (p = (uint8_t *)g_dmt, i = 0; i < sizeof g_dmt; i++)
        p[i] = 0;
    for (p = (uint8_t *)g_mpu, i = 0; i < sizeof g_mpu; i++)
        p[i] = 0;
    for (p = (uint8_t *)g_gpio, i = 0; i < sizeof g_gpio; i++)
        p[i] = 0;
    for (i = 0; i < 4; i++)
        g_gpio[i].dir = 0xFFFF;
    for (p = (uint8_t *)g_uart, i = 0; i < sizeof g_uart; i++)
        p[i] = 0;
    g_held_n = 0;
    g_kbc = 0x7F;
    g_kbd_mask = 1;
    g_keys_down = 0;
    g_fpga_timer_levels = 0;
    g_fpga = g_fpga_nand = g_fpga_copy = g_fpga_timers = g_fpga_aud = g_fpga_nfast = g_fpga_gp = 0;   // guest boot hands the pages over again (dev_fpga)
    g_fpga_ih = 0;
    lcd_reset();
    g_shown = 0;
    g_t0 = gtime();
    g_ticks = 0;
    g_t_next = 0;
    dev_ext_reset();
}

// ---------------------------------------------------------------- register access

static int ends_with(const char *tail, const char *s)
{
    uint32_t n = 0, k;

    while (s[n])
        n++;
    for (k = 0; k < n; k++)
        if (tail[16u - n + k] != s[k])
            return 0;
    return 1;
}

void dev_uart_input(uint32_t i, const char *s, uint32_t n)
{
    struct uart *u = &g_uart[i];

    while (n-- && u->rx_w - u->rx_r < sizeof u->rx)
        u->rx[u->rx_w++ % sizeof u->rx] = *s++;
}

static void uart_flush(struct uart *u, uint32_t i)
{
    if (u->n) {
        u->line[u->n] = 0;
        logf("uart%u: %s", i + 1u, u->line);
        u->n = 0;
    }
}

static void uart_tx(int i, uint32_t c)
{
    struct uart *u = &g_uart[i];
    uint32_t k;

    u->idle = 0;
    for (k = 0; k < 15u; k++)
        u->tail[k] = u->tail[k + 1u];
    u->tail[15] = (char)c;
    if (i == 0 && g_held_n < sizeof g_held / sizeof g_held[0] && ends_with(u->tail, g_held[g_held_n][0])) {
        const char *s = g_held[g_held_n++][1];
        for (k = 0; s[k]; k++)
            ;
        dev_uart_input(0, s, k);
    }
    if (c == '\r')
        return;
    if (c != '\n' && u->n < sizeof u->line - 1u)
        u->line[u->n++] = (char)c;
    if (c == '\n' || u->n >= sizeof u->line - 1u) {
        u->line[u->n] = 0;
        logf("uart%u: %s", (uint32_t)i + 1u, u->line);
        u->n = 0;
    }
}

// read: *hit = 1 if a model answers (else the store's last written value is used)
uint32_t dev_read(uint32_t pa, unsigned size, int *hit)
{
    uint32_t i, off;
    (void)size;

    *hit = 1;
    if (pa - IH1_BASE < 0x100u)
        return ih_read(0, pa - IH1_BASE, hit);
    if (pa - IH2_BASE < 0x400u)
        return ih_read(1 + (int)((pa - IH2_BASE) >> 8), (pa - IH2_BASE) & 0xFFu, hit);
    if (g_fpga_timers && (pa & ~0xFFFu) == TIMER_PAGE)
        return fpga_read(pa, size);
    for (i = 0; i < 8; i++)
        if (pa - g_dmt_base[i] < 0x400u) {
            struct dmt *t = &g_dmt[i];
            off = pa - g_dmt_base[i];
            switch (off) {
            case 0x14: return 1;
            case 0x18: return t->tisr;
            case 0x1C: return t->tier;
            case 0x24: return t->tclr;
            case 0x28: return t->count;
            case 0x2C: return t->tldr;
            case 0x34: return 0;
            case 0x38: return t->tmar;
            }
            *hit = 0;
            return 0;
        }
    for (i = 0; i < 3; i++)
        if (pa - g_mpu_base[i] < 0x100u) {
            off = pa - g_mpu_base[i];
            if (off == 0)
                return g_mpu[i].cntl;
            if (off == 4)
                return g_mpu[i].load;
            if (off == 8)
                return g_mpu[i].value;
            *hit = 0;
            return 0;
        }
    for (i = 0; i < 4; i++)
        if (pa - g_gpio_base[i] < 0x100u) {
            struct gpio *g = &g_gpio[i];
            off = pa - g_gpio_base[i];
            switch (off) {
            case 0x14: return 1;
            case 0x18: return g->irqst;
            case 0x1C: return g->irqen;
            case 0x28: return g->wake;
            case 0x2C: return (g->inputs & g->dir) | (g->dout & ~g->dir & 0xFFFFu);
            case 0x30: return g->dout;
            case 0x34: return g->dir;
            case 0x38: return g->edge1;
            case 0x3C: return g->edge2;
            }
            *hit = 0;
            return 0;
        }
    for (i = 0; i < 3; i++)
        if (pa - g_uart_base[i] < 0x400u) {
            off = pa - g_uart_base[i];
            struct uart *u = &g_uart[i];
            if (off == 0x00 && !(u->lcr & 0x80u)) {
                if (u->rx_r != u->rx_w && !u->gap) {
                    u->gap = 64;        // LSR polls before the next byte (pacing)
                    return (uint8_t)u->rx[u->rx_r++ % sizeof u->rx];
                }
                return 0;
            }
            if (off == 0x0C)
                return u->lcr;
            if (off == 0x14) {
                if (++u->idle == 200u)
                    uart_flush(u, i);   // the guest waits (for input): show its prompt
                if (u->gap)
                    u->gap--;
                return 0x60u | (u->rx_r != u->rx_w && !u->gap ? 1u : 0u);
            }
            *hit = 0;
            return 0;
        }
    if (pa - SOSSI_BASE < 0x100u) {
        return lcd_sossi_read(pa - SOSSI_BASE, hit);
    }
    if (pa - 0xFFFEE3C0u < 0x40u)
        return lcd_dma_read(pa - 0xFFFEE3C0u, size, hit);
    if (dev_fpga_page(pa))
        return fpga_read(pa, size);
    if (pa - KEYPAD_BASE < 0x100u) {
        uint32_t rows = 0;
        off = pa - KEYPAD_BASE;
        for (i = 0; i < 28; i++)
            if ((g_keys_down >> i & 1u) && (~g_kbc >> (i & 3u) & 1u))
                rows |= 1u << (i >> 2);
        if (off == 0x10)
            return ~rows & 0xFFu;
        if (off == 0x20)
            return rows ? 1u : 0u;
        *hit = 0;
        return 0;
    }
    return dev_ext_read(pa, size, hit);
}

void dev_write(uint32_t pa, unsigned size, uint32_t v)
{
    uint32_t i, off;

    if (pa - IH1_BASE < 0x100u || pa - IH2_BASE < 0x400u)
        dev_poll();
    if (pa - IH1_BASE < 0x100u) {
        ih_write(0, pa - IH1_BASE, v);
        return;
    }
    if (pa - IH2_BASE < 0x400u) {
        ih_write(1 + (int)((pa - IH2_BASE) >> 8), (pa - IH2_BASE) & 0xFFu, v);
        return;
    }
    if (g_fpga_timers && (pa & ~0xFFFu) == TIMER_PAGE) {
        fpga_write(pa, size, v);
        return;
    }
    for (i = 0; i < 8; i++)
        if (pa - g_dmt_base[i] < 0x400u) {
            struct dmt *t = &g_dmt[i];
            switch (pa - g_dmt_base[i]) {
            case 0x18: t->tisr &= ~v; break;
            case 0x1C: t->tier = v; break;
            case 0x24: t->tclr = v; break;
            case 0x28: t->count = v; break;
            case 0x2C: t->tldr = v; break;
            case 0x30: t->count = t->tldr; break;
            case 0x38: t->tmar = v; break;
            }
            return;
        }
    for (i = 0; i < 3; i++)
        if (pa - g_mpu_base[i] < 0x100u) {
            struct mput *t = &g_mpu[i];
            off = pa - g_mpu_base[i];
            TR("tr %u mpu%u %x %08x", tr_t(), i, off, v);
            if (off == 0) {
                if ((v & 1u) && !(t->cntl & 1u)) {
                    t->value = t->load;
                    t->frac = 0;
                }
                t->cntl = v;
            } else if (off == 4) {
                t->load = v;
                t->value = v;
            }
            return;
        }
    for (i = 0; i < 4; i++)
        if (pa - g_gpio_base[i] < 0x100u) {
            struct gpio *g = &g_gpio[i];
            uint32_t old = g->dout;
            switch (pa - g_gpio_base[i]) {
            case 0x18: g->irqst &= ~v; break;
            case 0x1C: g->irqen = v & 0xFFFFu; break;
            case 0x28: g->wake = v & 0xFFFFu; break;
            case 0x30: g->dout = v & 0xFFFFu; break;
            case 0x34: g->dir = v & 0xFFFFu; break;
            case 0x38: g->edge1 = v & 0xFFFFu; break;
            case 0x3C: g->edge2 = v & 0xFFFFu; break;
            case 0x9C: g->irqen &= ~v; break;
            case 0xDC: g->irqen |= v & 0xFFFFu; break;
            case 0xA8: g->wake &= ~v; break;
            case 0xE8: g->wake |= v & 0xFFFFu; break;
            case 0xB0: g->dout &= ~v; break;
            case 0xF0: g->dout = (g->dout | v) & 0xFFFFu; break;
            }
            if (g->dout != old)
                dev_ext_gpio(i, old, g->dout);
            return;
        }
    for (i = 0; i < 3; i++)
        if (pa - g_uart_base[i] < 0x400u) {
            off = pa - g_uart_base[i];
            if (off == 0x00 && !(g_uart[i].lcr & 0x80u))
                uart_tx((int)i, v & 0xFFu);
            else if (off == 0x0C)
                g_uart[i].lcr = v & 0xFFu;
            return;
        }
    if (pa - SOSSI_BASE < 0x100u) {
        lcd_sossi_write(pa - SOSSI_BASE, size, v);
        return;
    }
    if (pa - 0xFFFEE3C0u < 0x40u) {
        lcd_dma_write(pa - 0xFFFEE3C0u, size, v);
        return;
    }
    if (dev_fpga_page(pa)) {
        fpga_write(pa, size, v);
        return;
    }
    if (pa - KEYPAD_BASE < 0x100u) {
        off = pa - KEYPAD_BASE;
        if (off == 0x14)
            g_kbc = v;
        else if (off == 0x28)
            g_kbd_mask = v;
        return;
    }
    dev_ext_write(pa, size, v);
}

void dev_gpio_input(uint32_t bank, uint32_t pin, int value)
{
    struct gpio *g = &g_gpio[bank];
    uint32_t old = g->inputs >> pin & 1u, edge;

    value = value ? 1 : 0;
    g->inputs = (g->inputs & ~(1u << pin)) | (uint32_t)value << pin;
    if (old == (uint32_t)value || !(g->dir >> pin & 1u))
        return;
    edge = (pin < 8 ? g->edge1 : g->edge2) >> ((pin & 7u) * 2u) & 3u;
    if (edge & (value ? 2u : 1u))
        g->irqst |= 1u << pin;
}

void dev_keys(uint32_t down)
{
    g_keys_down = down;
    if (g_fpga)
        FPGA_REG(N70C_KEYS_SW) = down;
}

// the guest started LCD transfers since the last tick (SoSSI window and data words, then a system DMA
// channel; Symbian's lcd.ldd waits for the interrupt, it does not poll SoSSI): copy video memory, whose newest
// lines may still be in core 1's cache, to the buffer the core does not scan, write it to DDR, and point the
// core at it. Drawing in between transfers is never shown, as on the phone's own LCD.
uint32_t dev_presents(void)
{
    return g_present_n;
}

// the core's OSD option bits (N70C_OPT_*), 0 without the core
uint32_t dev_osd(void)
{
    return g_fpga ? FPGA_REG(N70C_OPTS) : 0;
}

// profile: time between presented frames (from the phone's first LCD transfer write of each, when it made one),
// ms buckets <30 <60 <90 <120 <160 <250 <500 more; the longest
static const uint32_t g_fh_lim[7] = { 30, 60, 90, 120, 160, 250, 500 };
static uint32_t g_fh[8], g_fh_max, g_fi[16], g_fi_n;
static uint64_t g_fh_last, g_fh_log;

static void frame_hist(uint64_t now)
{
    if (now < g_fh_last)
        now = g_fh_last;
    uint32_t ms = (uint32_t)((now - g_fh_last) / (GT_HZ / 1000u)), b;
    uint32_t tenth = (uint32_t)((now - g_fh_last) / (GT_HZ / 10000u));

    g_fh_last = now;
    if (!g_prof)
        return;
    // profile 2: each interval in 0.1 ms, 16 to a line
    if (g_prof == 2u) {
        g_fi[g_fi_n++] = tenth;
        if (g_fi_n == 16u) {
            g_fi_n = 0;
            logf("fi %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u", g_fi[0], g_fi[1], g_fi[2], g_fi[3], g_fi[4],
                 g_fi[5], g_fi[6], g_fi[7], g_fi[8], g_fi[9], g_fi[10], g_fi[11], g_fi[12], g_fi[13], g_fi[14], g_fi[15]);
        }
    }
    for (b = 0; b < 7u && ms >= g_fh_lim[b]; b++)
        ;
    g_fh[b]++;
    if (ms > g_fh_max)
        g_fh_max = ms;
    if (now - g_fh_log >= 5u * GT_HZ) {
        g_fh_log = now;
        logf("frames ms: <30 %u <60 %u <90 %u <120 %u <160 %u <250 %u <500 %u more %u; longest %u; os tick doubled %u",
             g_fh[0], g_fh[1], g_fh[2], g_fh[3], g_fh[4], g_fh[5], g_fh[6], g_fh[7], g_fh_max, g_ostick_dup);
        g_ostick_dup = 0;
        for (b = 0; b < 8u; b++)
            g_fh[b] = 0;
        g_fh_max = 0;
    }
}

static uint32_t g_slot_t;           // when the frame being drawn got its slot (lcd profile)

static void slot_cache(uint32_t pa, int invalidate)
{
    for (uint32_t a = MON_VA_OF(pa); a < MON_VA_OF(pa + PL_FB_SIZE); a += 32u) {
        if (invalidate)
            MCR15(0, 7, 14, 1, a);  // DCCIMVAC: no stale line may mix with what the core copies in
        else
            MCR15(0, 7, 10, 1, a);  // DCCMVAC
    }
    dsb();
}

int dev_lcd_on(void)
{
    return g_fpga;
}

void dev_lcd_backlight(uint32_t level)
{
    g_lcd_backlight = level;
    if (g_fpga)
        FPGA_REG(N70C_BACKLIGHT) = level;
}

uint32_t dev_lcd_slot(int keep)
{
    uint32_t pa = lcd_copy_slot();

    g_slot_t = gt_lo();
    slot_cache(pa, 1);
    if (keep) {
        if (g_shown && g_fpga_copy)
            dev_copy(g_shown, pa, PL_FB_SIZE);
        else {
            volatile uint32_t *d = (volatile uint32_t *)MON_VA_OF(pa);
            const volatile uint32_t *s = (const volatile uint32_t *)MON_VA_OF(g_shown);
            for (uint32_t i = 0; i < PL_FB_SIZE / 4u; i++)
                d[i] = g_shown ? s[i] : 0u;
        }
    }
    return pa;
}

void dev_lcd_show(uint32_t pa, int cpu_wrote)
{
    uint32_t ts = pf_t0();

    if (cpu_wrote)
        slot_cache(pa, 0);
    sub_add(PS_LCD_CLEAN, ts);
    FPGA_REG(N70C_FB_READY) = pa + 0x20u;
    g_shown = pa;
    g_present_n++;
    if (g_prof)
        g_psub[PS_PRESENTS]++;
    frame_hist(gtime());
    // profile 4: presents only (with the timed guest pc samples: what ran between two frames)
    if (g_prof >= 3u && g_prof <= N70_PROF_FRAME && g_trn < 4000u) {
        static uint32_t l_cp, l_io, l_ft, l_fr, l_irq;
        g_trn++;
        logf("tr %u present cp %u io %u fl %u/%u girq %u", tr_t(), ST->traps[N70T_CP15] - l_cp,
             ST->traps[N70T_IO] - l_io, g_fl_real - l_fr, g_fl_total - l_ft, ST->traps[N70T_GIRQ] - l_irq);
        l_cp = ST->traps[N70T_CP15];
        l_io = ST->traps[N70T_IO];
        l_ft = g_fl_total;
        l_fr = g_fl_real;
        l_irq = ST->traps[N70T_GIRQ];
    }
    if (g_prof == N70_PROF_FRAME)
        frame_profile_publish(gtime());
    if (g_lcd_profile.enabled) {
        uint32_t elapsed = gt_lo() - g_slot_t;
        g_lcd_profile.copies++;
        g_lcd_profile.ticks += elapsed;
        if (elapsed > g_lcd_profile.peak)
            g_lcd_profile.peak = elapsed;
    }
}

void dev_lcd_tick(void)
{
    if (g_fpga)
        lcd_tick();
}

// a decoded video frame (dsp.c): the phone's video path writes it to the panel
void dev_video_present(uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const volatile uint32_t *pixels)
{
    if (g_fpga)
        lcd_panel_put(x, y, w, h, pixels);
}

int dev_fpga_detaching(void)
{
    if (!g_fpga_gp)
        return 0;
    volatile uint32_t *gpo = (volatile uint32_t *)(MON_HPS_GP_VA + (PL_FPGAMGR_GPO & 0xFFFFFu));
    uint32_t mode = gpo[0] >> 30, status;
    if (mode == 1u)    // Main asserted its reset before turning off the bridge
        return 1;
    if (mode != 2u)
        return 0;
    status = gpo[1];
    // Main can briefly select the generic core magic with GPO bit 31 clear.
    return (status & PL_N70_GPI_MASK) != PL_N70_GPI_READY &&
           status >> 8 != 0x5CA623u && gpo[0] >> 30 == 2u;
}

uint32_t dev_fpga(int nand)
{
    uint32_t off;

    if (g_fpga)
        return 1;
    if (ST->boot_opts & N70BOOT_FPGA_GPI) {
        g_fpga_gp = 1;
        if (dev_fpga_detaching())
            return 0;
    }
    if (FPGA_REG(0) != N70C_MAGIC)
        return 0;
    // carry the keypad page's state over; from here the guest maps it natively (shadow_fill). Besides the
    // keypad the page is the MPUIO block (GPIO output, direction, edge and mask words, set early in boot): the
    // core keeps every other word as last written, as io.c did. The NAND controller has no state to carry:
    // n70ctl sets ST->fpga before the guest starts, and guest boot calls this before its first access (the
    // reset below also resets the core's controller). A late hand-over (N70CMD_FPGA on a running guest)
    // leaves the NAND emulated.
    FPGA_REG(N70C_CTRL) = 1;
    for (off = 0; off < 0x100u; off += 4u)
        if (off != 0x10u && off != 0x14u && off != 0x20u && off != 0x28u)
            FPGA_KBD(off) = io_value(KEYPAD_BASE + off);
    FPGA_KBD(0x14) = g_kbc;
    FPGA_KBD(0x28) = g_kbd_mask;
    FPGA_REG(N70C_KEYS_SW) = g_keys_down;
    g_fpga_gp = 1;
    g_fpga_copy = nand;
    dsb();
    g_fpga = 1;
    g_fpga_nand = nand;
    g_fpga_timers = nand && gic_timer_available();
    // the core's device pages (IH1, IH2, configuration) hold nothing yet at guest boot; their store clears for
    // ~82 us after the reset above
    if (g_fpga_timers && gic_ih_available()) {
        uint32_t t0 = gt_lo();
        while (FPGA_REG(N70C_IH_STATE) & 0x80000000u)
            if (gt_lo() - t0 > 2000000u) {
                logf("N70 core: device pages did not clear");
                park(N70ST_PARK_FATAL);
            }
        for (off = 0; off < 5u; off++)
            g_ih_sw[off] = 0;
        g_dsp_resets = 0;
        g_fpga_ih = 1;
    }
    g_fpga_aud = 1;
    FPGA_REG(N70C_BACKLIGHT) = g_lcd_backlight;
    g_fpga_nfast = g_fpga_nand;
    if (g_fpga_aud)
        FPGA_REG(N70C_AUD_CTL) = 0;
    return 1;
}

// fast flash reads (guest.c nand_fast): the NAND controller's {readable, page, cursor} word, else 0
uint32_t dev_nand_pos(void)
{
    if (!g_fpga_nfast)
        return 0;
    return FPGA_DEV(NANDC_PAGE + 0xCF0u, uint32_t);
}

// the cursor on by n bytes, as n data reads would
void dev_nand_skip(uint32_t n)
{
    FPGA_DEV(NANDC_PAGE + 0xCF0u, uint32_t) = n;
    dsb();
}

int dev_fpga_page(uint32_t pa)
{
    pa &= ~0xFFFu;
    return g_fpga && (pa == KEYPAD_BASE || (g_fpga_nand && pa == NANDC_PAGE) ||
                      (g_fpga_timers && pa == TIMER_PAGE) ||
                      (g_fpga_ih && (pa == (IH1_BASE & ~0xFFFu) || pa == IH2_BASE || pa == CONF_PAGE)));
}

// the core's audio player: mon/dsp.c writes the ring at PL_AUD_BASE and these registers
int dev_aud(void)
{
    return g_fpga_aud;
}

uint32_t dev_aud_rd(uint32_t off)
{
    return FPGA_REG(off);
}

void dev_aud_wr(uint32_t off, uint32_t v)
{
    FPGA_REG(off) = v;
}
