// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's interrupt handlers are in the FPGA (rtl/n70_ih.sv). The core raises the guest's IRQ itself and is told
// the levels of the lines the monitor's device models drive.
#include "mon.h"
#include "dev.h"
#include "dsp.h"

static uint32_t g_levels[IH_BANKS];         // as the core has them
static uint32_t g_dsp_resets;               // the core's count of ARM_RSTCT1 resets last seen

// hand the core the levels that changed
void ic_push(void)
{
    uint32_t m[IH_BANKS] = { 0 }, k;

    dev_levels(m);
    for (k = 0; k < IH_BANKS; k++)
        if (m[k] != g_levels[k]) {
            g_levels[k] = m[k];
            FPGA_REG(N70C_IH_LEVELS + 4u * k) = m[k];
        }
}

// the guest has an interrupt to take
int ic_irq(void)
{
    ic_push();
    dsb();
    return FPGA_REG(N70C_IH_STATE) & N70C_IH_IRQ;
}

// The guest resets the DSP in the core's IH1 page: a reset since the last look, even one already released, restarts the
// DSP model
void ic_poll_dsp(void)
{
    uint32_t state = FPGA_REG(N70C_IRQ), resets = state >> N70C_IRQ_DSP_RESETS_SHIFT & 0xFFu;

    if (resets != g_dsp_resets) {
        g_dsp_resets = resets;
        dsp_run(0);
    }
    dsp_run((state & N70C_IRQ_DSP_RUN) != 0);
}

// the core's timer interrupt woke this core
void ic_timer_wake(void)
{
    FPGA_REG(N70C_TIMER_ACK) = 1;
    dsb();                      // release the FPGA line before EOI
    ic_poll_dsp();
}

void ic_reset(void)
{
    memset(g_levels, 0, sizeof g_levels);
    g_dsp_resets = 0;
}
