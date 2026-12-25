// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's time and its timers. Time is the guest's 32 kHz clock, taken from the A9's global timer since guest boot.
// The eight dual-mode timers count it; the first two are in the FPGA when the core is loaded (rtl/n70_timers.sv).
// The three MPU timers count a 12 MHz clock.
#include "mon.h"
#include "dev.h"

static uint64_t g_t0;           // global timer at guest boot
static uint64_t g_t_next;       // global timer when the next 32 kHz tick is due (0: work it out)
static uint64_t g_ticks;        // 32 kHz ticks done
static uint64_t g_t_cur;        // the tick g_t_next was worked out from

// ---- dual-mode timers

enum { DMT_SYSSTATUS = 0x14, DMT_TISR = 0x18, DMT_TIER = 0x1C, DMT_TCLR = 0x24, DMT_TCRR = 0x28, DMT_TLDR = 0x2C,
       DMT_TTGR = 0x30, DMT_TWPS = 0x34, DMT_TMAR = 0x38 };
#define TCLR_START      1u
#define TCLR_RELOAD     2u
#define TCLR_PRESCALE   0x20u           // by 2 << bits 2-4
#define TCLR_COMPARE    0x40u
#define TISR_MATCH      1u
#define TISR_OVERFLOW   2u

struct dmt {
    uint32_t tclr, tisr, tier, tldr, tmar, count, frac;
};

#define DMT_N       8u
#define DMT_BASE(i) (0xFFFB1400u + 0x800u * (i))
static const uint32_t g_dmt_line[DMT_N] = { 17, 18, 32 + 6, 32 + 7, 32 + 8, 32 + 22, 32 + 23, 32 + 24 };
static struct dmt g_dmt[DMT_N];

static int dmt_native(uint32_t i)
{
    return g_core.timers && i < 2u;
}

static uint32_t dmt_shift(const struct dmt *t)
{
    return t->tclr & TCLR_PRESCALE ? (t->tclr >> 2 & 7u) + 1u : 0u;
}

static void dmt_tick(struct dmt *t, uint32_t n)
{
    uint64_t c, steps, to_match;
    uint32_t sh = dmt_shift(t);

    if (!(t->tclr & TCLR_START) || !n)
        return;
    steps = ((uint64_t)n + t->frac) >> sh;
    t->frac = (uint32_t)(((uint64_t)n + t->frac) & ((1u << sh) - 1u));
    c = t->count;
    if (t->tclr & TCLR_COMPARE) {
        to_match = (uint32_t)(t->tmar - t->count);
        // once, when the count reaches TMAR (the FPGA timer the same)
        if (to_match > 0 && to_match <= steps)
            t->tisr |= TISR_MATCH;
    }
    c += steps;
    if (c > 0xFFFFFFFFull) {
        t->tisr |= TISR_OVERFLOW;
        if (t->tclr & TCLR_RELOAD) {
            c = t->tldr + (c - 0x100000000ull);
        } else {
            c = 0xFFFFFFFFu;
            t->tclr &= ~TCLR_START;
        }
    }
    t->count = (uint32_t)c;
}

static uint64_t dmt_next(const struct dmt *t)
{
    uint64_t d = 0x100000000ull - t->count, m;

    if (!(t->tclr & TCLR_START))
        return ~0ull;
    if (t->tclr & TCLR_COMPARE) {
        m = (uint32_t)(t->tmar - t->count);
        if (!m)
            m = 0x100000000ull;
        if (m < d)
            d = m;
    }
    return (d << dmt_shift(t)) - t->frac;
}

static uint32_t dmt_read(const struct dmt *t, uint32_t off, int *hit)
{
    switch (off) {
    case DMT_SYSSTATUS: return 1;           // reset done
    case DMT_TISR: return t->tisr;
    case DMT_TIER: return t->tier;
    case DMT_TCLR: return t->tclr;
    case DMT_TCRR: return t->count;
    case DMT_TLDR: return t->tldr;
    case DMT_TWPS: return 0;                // no write pending
    case DMT_TMAR: return t->tmar;
    }
    *hit = 0;
    return 0;
}

static void dmt_write(struct dmt *t, uint32_t off, uint32_t v)
{
    switch (off) {
    case DMT_TISR: t->tisr &= ~v; break;
    case DMT_TIER: t->tier = v; break;
    case DMT_TCLR: t->tclr = v; break;
    case DMT_TCRR: t->count = v; break;
    case DMT_TLDR: t->tldr = v; break;
    case DMT_TTGR: t->count = t->tldr; break;
    case DMT_TMAR: t->tmar = v; break;
    }
}

// The stock scheduler arms the second timer for 512 counts at a time. Where in that tick time is now; it holds at the
// end if the compare fired but the guest's interrupt handler hasn't run.
int dev_subtick_us(uint32_t *us)
{
    uint32_t count, next, phase;

    if (!g_core.timers)
        return 0;
    count = FPGA_DEV(DMT_BASE(1u) + DMT_TCRR, uint32_t);
    next = FPGA_DEV(DMT_BASE(1u) + DMT_TMAR, uint32_t);
    phase = count - (next - 512u);
    if (phase >= 1024u)
        return 0;
    if (phase > 511u)
        phase = 511u;
    *us = (phase * 15625u) >> 9;
    return 1;
}

// ---- MPU timers: 366 clocks per 32 kHz tick

enum { MPU_CNTL = 0, MPU_LOAD = 4, MPU_VALUE = 8 };
#define CNTL_START      1u
#define CNTL_RELOAD     2u

struct mput {
    uint32_t cntl, load, value, frac;
};

#define MPU_N       3u
#define MPU_BASE    0xFFFEC500u         // 0x100 each
static const uint32_t g_mpu_line[MPU_N] = { 26, 30, 16 };
static struct mput g_mpu[MPU_N];

static uint32_t mpu_shift(const struct mput *t)
{
    return (t->cntl >> 2 & 7u) + 1u;
}

static void mpu_tick(uint32_t i, uint32_t n)
{
    struct mput *t = &g_mpu[i];
    uint64_t clk, steps;
    uint32_t sh = mpu_shift(t);

    if (!(t->cntl & CNTL_START) || !n)
        return;
    clk = (uint64_t)n * 366u + t->frac;
    steps = clk >> sh;
    t->frac = (uint32_t)(clk & ((1u << sh) - 1u));
    if (steps <= t->value) {
        t->value -= (uint32_t)steps;
        return;
    }
    if ((t->cntl & CNTL_RELOAD) && t->load) {
        t->value = t->load - (uint32_t)((steps - t->value - 1u) % ((uint64_t)t->load + 1u));
    } else {
        t->value = 0;
        t->cntl &= ~CNTL_START;
    }
    ic_raise(g_mpu_line[i]);
}

static uint64_t mpu_next(const struct mput *t)
{
    uint64_t clk;

    if (!(t->cntl & CNTL_START))
        return ~0ull;
    clk = (((uint64_t)t->value + 1u) << mpu_shift(t)) - t->frac;
    // no divide instruction on the A9: a 64-bit division is a slow library call, and this runs on every re-arm
    if (clk < 0xFFFFFE00ull)
        clk = ((uint32_t)clk + 365u) / 366u;
    else
        clk = (clk + 365u) / 366u;
    return clk ? clk : 1u;
}

static uint32_t mpu_read(const struct mput *t, uint32_t off, int *hit)
{
    switch (off) {
    case MPU_CNTL: return t->cntl;
    case MPU_LOAD: return t->load;
    case MPU_VALUE: return t->value;
    }
    *hit = 0;
    return 0;
}

static void mpu_write(uint32_t i, uint32_t off, uint32_t v)
{
    struct mput *t = &g_mpu[i];

    TRACE("tr %u mpu%u %x %08x", dev_tr_t(), i, off, v);
    if (off == MPU_CNTL) {
        if ((v & CNTL_START) && !(t->cntl & CNTL_START)) {
            t->value = t->load;
            t->frac = 0;
        }
        t->cntl = v;
    } else if (off == MPU_LOAD) {
        t->load = v;
        t->value = v;
    }
}

// ---- all of them

int timer_owns(uint32_t pa)
{
    uint32_t d = pa - DMT_BASE(0);

    return pa - MPU_BASE < 0x100u * MPU_N || (d < 0x800u * DMT_N && (d & 0x7FFu) < 0x400u);
}

uint32_t timer_read(uint32_t pa, int *hit)
{
    uint32_t d = pa - DMT_BASE(0);

    if (pa - MPU_BASE < 0x100u * MPU_N)
        return mpu_read(&g_mpu[(pa - MPU_BASE) >> 8], (pa - MPU_BASE) & 0xFFu, hit);
    return dmt_read(&g_dmt[d >> 11], d & 0x7FFu, hit);
}

void timer_write(uint32_t pa, uint32_t v)
{
    uint32_t d = pa - DMT_BASE(0);

    if (pa - MPU_BASE < 0x100u * MPU_N)
        mpu_write((pa - MPU_BASE) >> 8, (pa - MPU_BASE) & 0xFFu, v);
    else
        dmt_write(&g_dmt[d >> 11], d & 0x7FFu, v);
}

void timer_levels(uint32_t *m)
{
    uint32_t i;

    for (i = 0; i < DMT_N; i++)
        if (!dmt_native(i) && (g_dmt[i].tisr & g_dmt[i].tier & 7u))
            level_set(m, g_dmt_line[i]);
}

void timer_reset(void)
{
    memset(g_dmt, 0, sizeof g_dmt);
    memset(g_mpu, 0, sizeof g_mpu);
    g_t0 = gtime();
    g_ticks = 0;
    g_t_next = 0;
}

// ---- time

// PL_GTIMER_HZ / 32768 is exactly 390625 / 64: no division
static uint64_t gt_of_ticks(uint64_t t)
{
    return g_t0 + (t * 390625u >> 6);
}

void dev_advance(void)
{
    uint64_t now = gtime(), t;
    uint32_t n, i;

    // I/O comes in bursts well inside one 30 us tick: no 64-bit division then
    if (now < g_t_next)
        return;
    // usually just one tick on: no division then either
    if (g_t_next && now < gt_of_ticks(g_t_cur + 2u))
        t = g_t_cur + 1u;
    else
        t = (now - g_t0) * 32768u / PL_GTIMER_HZ;
    g_t_cur = t;
    g_t_next = gt_of_ticks(t + 1u);
    if (t <= g_ticks)
        return;
    n = t - g_ticks > 0x40000000u ? 0x40000000u : (uint32_t)(t - g_ticks);
    g_ticks = t;
    for (i = 0; i < DMT_N; i++)
        if (!dmt_native(i))
            dmt_tick(&g_dmt[i], n);
    for (i = 0; i < MPU_N; i++)
        mpu_tick(i, n);
    dev_tick(n);
}

uint64_t dev_next_gt(void)
{
    uint64_t d = dev_next(), x;
    uint32_t i;

    for (i = 0; i < DMT_N; i++) {
        if (dmt_native(i))
            continue;
        x = dmt_next(&g_dmt[i]);
        if (x < d)
            d = x;
    }
    for (i = 0; i < MPU_N; i++) {
        x = mpu_next(&g_mpu[i]);
        if (x < d)
            d = x;
    }
    if (d == ~0ull)
        return ~0ull;
    return gt_of_ticks(g_ticks + (d ? d : 1u));
}

uint64_t dev_ticks(void)
{
    return g_ticks;
}

uint32_t dev_tr_t(void)
{
    return (uint32_t)((gtime() - g_t0) / (PL_GTIMER_HZ / 10000u));
}
