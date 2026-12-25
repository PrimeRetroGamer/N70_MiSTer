// SPDX-License-Identifier: GPL-3.0-or-later
// The picture on its way to the screen: frames are put together in a scan-out slot the N70 core does not show, then
// shown whole. Drawing in between is never seen, as on the phone's own LCD.
// A slot's pixels start at +0x20: 176x208 words of 0x00RRGGBB.
#include "mon.h"
#include "dev.h"

#define SLOT_PIXELS 0x20u

static uint32_t g_shown;            // the slot the core shows, 0 before the first frame
static uint32_t g_backlight;        // kept for the hand-over
static uint32_t g_frames;
static uint32_t g_slot_t;           // when the frame being drawn got its slot
static struct {
    uint64_t ticks;
    uint32_t enabled, copies, peak;
} g_lcd_profile;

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
    uint32_t pa = free_slot(), i;
    volatile uint32_t *d = (volatile uint32_t *)MON_VA_OF(pa);
    const volatile uint32_t *s = (const volatile uint32_t *)MON_VA_OF(g_shown);

    g_slot_t = gt_lo();
    range_clean_drop(MON_VA_OF(pa), PL_FB_SIZE);    // no stale line may mix with what the core copies in
    if (!keep)
        return pa;
    if (g_shown && core_can_copy()) {
        core_copy(g_shown, pa, PL_FB_SIZE, 0);
        return pa;
    }
    for (i = 0; i < PL_FB_SIZE / 4u; i++)
        d[i] = g_shown ? s[i] : 0u;
    return pa;
}

void present_show(uint32_t pa, int cpu_wrote)
{
    uint32_t t0 = pf_t0(), d;

    if (cpu_wrote)
        range_clean(MON_VA_OF(pa), PL_FB_SIZE);
    sub_add(PS_LCD_CLEAN, t0);
    FPGA_REG(N70C_FB_READY) = pa + SLOT_PIXELS;
    g_shown = pa;
    g_frames++;
    prof_frame_shown();
    if (g_lcd_profile.enabled) {
        d = gt_lo() - g_slot_t;
        g_lcd_profile.copies++;
        g_lcd_profile.ticks += d;
        if (d > g_lcd_profile.peak)
            g_lcd_profile.peak = d;
    }
}

uint32_t present_count(void)
{
    return g_frames;
}

void present_backlight(uint32_t level)
{
    g_backlight = level;
    if (g_core.on)
        FPGA_REG(N70C_BACKLIGHT) = level;
}

void present_hand_over(void)
{
    FPGA_REG(N70C_BACKLIGHT) = g_backlight;
}

void present_reset(void)
{
    g_shown = 0;
}

// N70CMD_LCDPROF: what showing frames costs, from here to the second call
void present_profile(uint32_t on)
{
    if (on) {
        memset(&g_lcd_profile, 0, sizeof g_lcd_profile);
        g_lcd_profile.enabled = 1;
        lcd_stats(1);
    } else if (g_lcd_profile.enabled) {
        g_lcd_profile.enabled = 0;
        lcd_stats(0);
        mlog("lcd profile: %u frames shown, %u us total copy cost, max %u us", g_lcd_profile.copies,
             (uint32_t)(g_lcd_profile.ticks / GT_PER_US), g_lcd_profile.peak / GT_PER_US);
    }
}
