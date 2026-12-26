// SPDX-License-Identifier: GPL-3.0-or-later
// The N70 core in the FPGA: starting its devices, the guest's pages it serves, its copy engine and options.
#include "mon.h"
#include "dev.h"
#include "guest.h"

#define NAND_POSITION   (NANDC_PAGE + 0xCF0u)       // ours: the controller's {readable, page, cursor} word

// Main is switching cores: the bridge to the FPGA must not be touched any more
int core_leaving(void)
{
    volatile uint32_t *gpo = (volatile uint32_t *)(MON_HPS_GP_VA + (PL_FPGAMGR_GPO & 0xFFFFFu));
    uint32_t mode, status;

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

// guest boot: the core's devices as after a reset
void core_start(void)
{
    uint32_t t0;

    if (core_leaving())
        park(N70ST_PARK_CORE_EXIT);
    if (FPGA_REG(0) != N70C_MAGIC)
        gfatal(N70_FK_CORE, FPGA_REG(0), 0);
    FPGA_REG(N70C_CTRL) = 1;
    FPGA_REG(N70C_KEYS_SW) = 0;
    FPGA_REG(N70C_BACKLIGHT) = 0;
    FPGA_REG(N70C_AUD_CTL) = 0;
    dsb();
    // the device pages clear for about 82 us
    t0 = gt_lo();
    while (FPGA_REG(N70C_IH_STATE) & N70C_IH_CLEARING)
        if (gt_lo() - t0 > 10u * GT_PER_MS)
            gfatal(N70_FK_CORE, FPGA_REG(0), FPGA_REG(N70C_IH_STATE));
}

// a guest device page the core serves (map it natively)
int core_page(uint32_t pa)
{
    switch (pa & ~0xFFFu) {
    case KEYPAD_PAGE:
    case NANDC_PAGE:
    case TIMER_PAGE:
    case IH1_PAGE:
    case IH2_PAGE:
    case CONF_PAGE:
        return 1;
    }
    return 0;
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

// the OSD's option bits (N70C_OPT_*)
uint32_t core_osd(void)
{
    return FPGA_REG(N70C_OPTS);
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

// fast flash reads (patch.c): NAND {readable << 31, page << 10, cursor}
uint32_t core_nand_pos(void)
{
    return FPGA_DEV(NAND_POSITION, uint32_t);
}

// the NAND cursor on by n bytes, as n data reads would
void core_nand_skip(uint32_t n)
{
    FPGA_DEV(NAND_POSITION, uint32_t) = n;
    dsb();
}
