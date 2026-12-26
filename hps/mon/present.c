// SPDX-License-Identifier: GPL-3.0-or-later
// The picture on its way to the screen: frames are put together in a scan-out slot the N70 core does not show, then
// shown whole. Drawing in between is never seen, as on the phone's own LCD.
// A slot's pixels start at +0x20: 176x208 words of 0x00RRGGBB.
#include "mon.h"
#include "dev.h"

#define SLOT_PIXELS 0x20u

static uint32_t g_shown;            // the slot the core shows, 0 before the first frame

static uint32_t free_slot(void)
{
    uint32_t queued = FPGA_REG(N70C_FB_BASE) & ~7u, reading = FPGA_REG(N70C_FB_READING), slot, pa;

    for (slot = 0; slot < PL_PRESENT_SLOTS; slot++) {
        pa = PL_PRESENT_BASE + slot * PL_PRESENT_STRIDE;
        // The scan-out can finish or start a read while we choose. It can only start from queued.
        if (pa + SLOT_PIXELS != queued && pa + SLOT_PIXELS != reading)
            return pa;
    }
    __builtin_unreachable();
}

// a free slot to draw into (keep: holding the picture shown); its host address
uint32_t present_slot(int keep)
{
    uint32_t pa = free_slot();

    range_clean_drop(MON_VA_OF(pa), PL_FB_SIZE);    // no stale line may mix with what the core copies in
    if (keep && g_shown)
        core_copy(g_shown, pa, PL_FB_SIZE, 0);
    else if (keep)
        memset((void *)MON_VA_OF(pa), 0, PL_FB_SIZE);
    return pa;
}

void present_show(uint32_t pa, int cpu_wrote)
{
    if (cpu_wrote)
        range_clean(MON_VA_OF(pa), PL_FB_SIZE);
    FPGA_REG(N70C_FB_READY) = pa + SLOT_PIXELS;
    g_shown = pa;
}

void present_backlight(uint32_t level)
{
    FPGA_REG(N70C_BACKLIGHT) = level;
}

void present_reset(void)
{
    g_shown = 0;
}
