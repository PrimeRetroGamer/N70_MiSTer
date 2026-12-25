// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's interrupt handlers: IH1, and IH2's four banks behind its line 0. With the N70 core loaded they are in the
// FPGA (rtl/n70_ih.sv): the core raises the guest's IRQ itself and is only told the levels of the sources the monitor
// models. The model here answers without the core.
// Interrupt numbers: IH1 line 0-31, or 32 + IH2 line (0-127).
#include "mon.h"
#include "dev.h"
#include "dsp.h"

enum { IH_ITR = 0x00, IH_MIR = 0x04, IH_SIR_IRQ = 0x10, IH_SIR_FIQ = 0x14, IH_CTL = 0x18, IH_ILR = 0x1C,
       IH_ISR = 0x9C };
#define OS_TICK_LINE 18

struct ih {
    uint32_t itr, mir, ilr[32];
    int gate;
    uint32_t fiqm;          // lines whose ILR selects FIQ (bit 0), kept with ilr
};

static struct ih g_ih[5];                   // 0 = IH1, 1-4 = IH2 banks 0-3
static uint32_t g_ih_sw[5];                 // the levels the core has
static uint32_t g_dsp_resets;               // the core's count of ARM_RSTCT1 resets last seen
// The core's keypad and timer levels, cached: they are needed on every exit to the guest, and a bridge read takes about
// a microsecond. Read again on the monitor tick and on interrupt handler accesses, and on every check while high, so a
// level the guest masks natively drops at once.
static uint32_t g_core_keypad, g_core_timers;
static uint64_t g_ostick_last;
static uint32_t g_ostick_dup;

// the device lines of every bank in one pass (m[0] IH1, m[1-4] IH2 banks 0-3), without IH2's cascade into
// IH1 line 0. This runs after every trap that touched a device or moved time, so it walks each source once.
static void all_levels(uint32_t *m)
{
    int keys;

    memset(m, 0, 5u * sizeof *m);
    if (!g_core.ih) {
        if (g_core_timers) {
            g_core_timers = FPGA_REG(N70C_IRQ) >> 1 & 3u;
            m[0] |= g_core_timers << 17;
        }
        if (g_core.on) {
            if (g_core_keypad)
                g_core_keypad = FPGA_REG(N70C_IRQ) & 1u;
            keys = g_core_keypad != 0;
        } else {
            keys = keypad_level();
        }
        if (keys)
            level_set(m, KEYPAD_LINE);
    }
    dev_levels(m);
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
void ic_push(void)
{
    uint32_t m[5], k;

    all_levels(m);
    for (k = 0; k < 5; k++)
        if (m[k] != g_ih_sw[k]) {
            g_ih_sw[k] = m[k];
            FPGA_REG(N70C_IH_LEVELS + 4u * k) = m[k];
        }
}

// pending lines: p[0] IH1, p[1-4] IH2 banks, p[5] IH1 levels
void ic_pending(uint32_t *p)
{
    uint32_t k, base;

    if (!g_core.ih) {
        all_pending(p);
        return;
    }
    for (k = 0; k < 5; k++) {
        base = k ? IH2_BASE + 0x100u * (k - 1u) : IH1_BASE;
        p[k] = FPGA_DEV(base + IH_ITR, uint32_t) & ~FPGA_DEV(base + IH_MIR, uint32_t);
    }
    p[5] = 0;
}

// bit 0: the guest's IRQ, bit 1: its FIQ
uint32_t ic_irq_fiq(void)
{
    uint32_t p[6];

    if (g_core.ih) {
        ic_push();
        dsb();
        return FPGA_REG(N70C_IH_STATE) & 3u;
    }
    all_pending(p);
    return (!g_ih[0].gate && (p[0] & ~g_ih[0].fiqm) ? 1u : 0u) | ((p[0] & g_ih[0].fiqm) ? 2u : 0u);
}

int ic_irq(void)
{
    return ic_irq_fiq() & 1u;
}

void ic_raise(uint32_t line)
{
    g_ih[line >> 5].itr |= 1u << (line & 31u);
}

static int ih_best(int k, uint32_t p)
{
    int best = -1, n;

    for (n = 0; n < 32; n++)
        if ((p >> n & 1u) && (best < 0 || (g_ih[k].ilr[n] >> 2 & 0x1Fu) < (g_ih[k].ilr[best] >> 2 & 0x1Fu)))
            best = n;
    return best;
}

// read the core's interrupt levels again
void ic_poll(void)
{
    uint32_t levels, resets;

    if (!g_core.on)
        return;
    levels = FPGA_REG(N70C_IRQ);
    g_core_keypad = levels & 1u;
    if (g_core.timers)
        g_core_timers = levels >> 1 & 3u;
    if (!g_core.ih)
        return;
    // ARM_RSTCT1 sits in the IH1 page: a reset since the last look, even one already released, restarts
    // the fake DSP
    resets = levels >> N70C_IRQ_DSP_RESETS_SHIFT & 0xFFu;
    if (resets != g_dsp_resets) {
        g_dsp_resets = resets;
        dsp_reset_line(0);
    }
    dsp_reset_line(levels & N70C_IRQ_DSP_RUN ? RSTCT1_DSP_RUN : 0u);
}

// the core's timer interrupt woke this core
void ic_timer_wake(void)
{
    FPGA_REG(N70C_TIMER_ACK) = 1;
    dsb();                      // release the FPGA line before EOI
    ic_poll();
}

// profile: how often the OS tick was dispatched again within 1 ms, since the last call
uint32_t ic_ticks_doubled(void)
{
    uint32_t n = g_ostick_dup;

    g_ostick_dup = 0;
    return n;
}

// profile: the model dispatched line n of handler j
static void dispatched(int j, int n)
{
    uint64_t now;

    if (j == 0 && n == OS_TICK_LINE && g_prof) {
        if (g_prof == PROF_FRAME) {
            g_tick_ins = guest_ins();
            g_tick_time = gt_lo();
        }
        now = gtime();
        if (now - g_ostick_last < GT_PER_MS)
            g_ostick_dup++;
        g_ostick_last = now;
    }
    TRACE("tr %u sir %u.%u", dev_tr_t(), j, n);
}

// the source register: the pending line of the highest priority, which is acknowledged by this read
static uint32_t ih_source(int k, int fiq)
{
    int j, n, last = k == 1 ? 4 : k;        // IH2 bank 0's also reports banks 1-3, as 32 * bank + line
    uint32_t p[6];

    all_pending(p);
    for (j = k; j <= last; j++) {
        n = ih_best(j, fiq ? p[j] & g_ih[j].fiqm : p[j] & ~g_ih[j].fiqm);
        if (n < 0)
            continue;
        g_ih[j].itr &= ~(1u << n);
        g_ih[k].gate = g_ih[j].gate = 1;
        dispatched(j, n);
        return 32u * (uint32_t)(j - k) + (uint32_t)n;
    }
    return 0;
}

uint32_t ic_read(int k, uint32_t off, int *hit)
{
    uint32_t p[6];

    ic_poll();
    if (off == IH_ITR) {
        if (k == 0) {
            all_pending(p);
            return g_ih[0].itr | p[5];
        }
        all_levels(p);
        return g_ih[k].itr | p[k];
    }
    if (off == IH_MIR)
        return g_ih[k].mir;
    if (off == IH_SIR_IRQ || off == IH_SIR_FIQ)
        return ih_source(k, off == IH_SIR_FIQ);
    if (off >= IH_ILR && off < IH_ISR)
        return g_ih[k].ilr[(off - IH_ILR) >> 2];
    *hit = 0;
    return 0;
}

void ic_write(int k, uint32_t off, uint32_t v)
{
    struct ih *h = &g_ih[k];
    uint32_t line = (off - IH_ILR) >> 2;
    int j;

    ic_poll();
    if (off == IH_ITR) {
        h->itr &= v;
    } else if (off == IH_MIR) {
        h->mir = v;
    } else if (off == IH_CTL) {
        if (!(v & 3u))
            return;
        h->gate = 0;
        if (k == 1)
            for (j = 2; j <= 4; j++)
                g_ih[j].gate = 0;
    } else if (off >= IH_ILR && off < IH_ISR) {
        h->ilr[line] = v;
        h->fiqm = (h->fiqm & ~(1u << line)) | (v & 1u) << line;
    } else if (off == IH_ISR) {
        h->itr |= v;
    }
}

void ic_reset(void)
{
    uint32_t k;

    memset(g_ih, 0, sizeof g_ih);
    for (k = 0; k < 5; k++)
        g_ih[k].mir = 0xFFFFFFFFu;
    g_core_timers = 0;
}

// the core's handlers take over: they start with every level low
void ic_hand_over(void)
{
    memset(g_ih_sw, 0, sizeof g_ih_sw);
    g_dsp_resets = 0;
}
