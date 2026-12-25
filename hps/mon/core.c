// SPDX-License-Identifier: GPL-3.0-or-later
// The N70 core in the FPGA: taking its devices into use, the guest's pages it serves, its copy engine and options.
#include "mon.h"
#include "dev.h"
#include "guest.h"

#define NAND_POSITION   (NANDC_PAGE + 0xCF0u)       // ours: the controller's {readable, page, cursor} word

struct core g_core;

// Main is switching cores: the bridge to the FPGA must not be touched any more
int core_leaving(void)
{
    volatile uint32_t *gpo = (volatile uint32_t *)(MON_HPS_GP_VA + (PL_FPGAMGR_GPO & 0xFFFFFu));
    uint32_t mode, status;

    if (!g_core.watch_main)
        return 0;
    mode = gpo[0] >> 30;
    if (mode == 1u)     // Main asserted its reset before turning off the bridge
        return 1;
    if (mode != 2u)
        return 0;
    status = gpo[1];
    // Main can briefly select the generic core magic with GPO bit 31 clear.
    return (status & PL_N70_GPI_MASK) != PL_N70_GPI_READY &&
           status >> 8 != 0x5CA623u && gpo[0] >> 30 == 2u;
}

// The timers and the interrupt handlers, if core 1 can have their interrupts. The device pages (IH1, IH2,
// configuration) hold nothing yet at guest boot; their store clears for ~82 us after the reset.
static void take_timers(void)
{
    uint32_t t0 = gt_lo();

    g_core.timers = gic_timer_available();
    if (!g_core.timers || !gic_ih_available())
        return;
    while (FPGA_REG(N70C_IH_STATE) & 0x80000000u)
        if (gt_lo() - t0 > 10u * GT_PER_MS) {
            mlog("N70 core: device pages did not clear");
            park(N70ST_PARK_FATAL);
        }
    ic_hand_over();
    g_core.ih = 1;
}

// The N70 core is loaded: move the devices there; 1 if it answered. The NAND controller has no state to carry: n70ctl
// sets ST->fpga before the guest starts, and guest boot calls this before its first access (the reset below also
// resets the core's controller). A late hand-over (N70CMD_FPGA on a running guest) leaves the NAND emulated.
uint32_t core_take(int boot)
{
    if (g_core.on)
        return 1;
    if (ST->boot_opts & N70BOOT_FPGA_GPI) {
        g_core.watch_main = 1;
        if (core_leaving())
            return 0;
    }
    if (FPGA_REG(0) != N70C_MAGIC)
        return 0;
    FPGA_REG(N70C_CTRL) = 1;
    keypad_hand_over();
    dsb();
    g_core.watch_main = 1;
    g_core.on = 1;
    g_core.nand = boot;
    if (boot)
        take_timers();
    present_hand_over();
    FPGA_REG(N70C_AUD_CTL) = 0;
    return 1;
}

// a guest device page the core serves (map it natively)
int core_page(uint32_t pa)
{
    pa &= ~0xFFFu;
    return g_core.on && (pa == KEYPAD_BASE || (g_core.nand && pa == NANDC_PAGE) ||
                         (g_core.timers && pa == TIMER_PAGE) ||
                         (g_core.ih && (pa == (IH1_BASE & ~0xFFFu) || pa == IH2_BASE || pa == CONF_PAGE)));
}

// An emulated access to such a page (the guest maps them natively; this is what still traps), at the guest's access
// size: NAND data reads are byte reads.
uint32_t core_read(uint32_t pa, unsigned size)
{
    if (size == 1)
        return FPGA_DEV(pa, uint8_t);
    if (size == 2)
        return FPGA_DEV(pa & ~1u, uint16_t);
    return FPGA_DEV(pa & ~3u, uint32_t);
}

void core_write(uint32_t pa, unsigned size, uint32_t v)
{
    if (size == 1)
        FPGA_DEV(pa, uint8_t) = (uint8_t)v;
    else if (size == 2)
        FPGA_DEV(pa & ~1u, uint16_t) = (uint16_t)v;
    else
        FPGA_DEV(pa & ~3u, uint32_t) = v;
}

// the OSD's option bits (N70C_OPT_*), 0 without the core
uint32_t core_osd(void)
{
    return g_core.on ? FPGA_REG(N70C_OPTS) : 0;
}

int core_can_copy(void)
{
    return g_core.nand;
}

// the core copies in DDR (host addresses); expand: the source is RGB565 pixels and dst (16-byte aligned) gets them as
// XRGB, twice the bytes
void core_copy(uint32_t src, uint32_t dst, uint32_t bytes, int expand)
{
    uint32_t t0;

    FPGA_REG(N70C_COPY_SOURCE) = src;
    FPGA_REG(N70C_COPY_DEST) = dst;
    FPGA_REG(N70C_COPY) = bytes / 8u | (expand ? N70C_COPY_565 : 0u);
    t0 = gt_lo();
    while (FPGA_REG(N70C_COPY) & 1u) {
        if (gt_lo() - t0 > 100u * GT_PER_MS) {
            mlog("fpga copy timeout: %08x -> %08x (%u bytes)", src, dst, bytes);
            park(N70ST_PARK_FATAL);
        }
    }
    dsb();
}

// fast flash reads (patch.c): NAND {readable << 31, page << 10, cursor}, 0 without the core's controller
uint32_t core_nand_pos(void)
{
    return g_core.nand ? FPGA_DEV(NAND_POSITION, uint32_t) : 0;
}

// the NAND cursor on by n bytes, as n data reads would
void core_nand_skip(uint32_t n)
{
    FPGA_DEV(NAND_POSITION, uint32_t) = n;
    dsb();
}
