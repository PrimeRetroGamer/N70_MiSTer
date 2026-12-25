// SPDX-License-Identifier: GPL-3.0-or-later
// The keypad's matrix, 7 rows of 4 columns, as OMAP's MPUIO block scans it. With the N70 core loaded it is in the FPGA
// (rtl/n70_keypad.sv) with the player's pads; the model here only has the keys n70ctl presses.
#include "mon.h"
#include "dev.h"

enum { KP_ROWS = 0x10, KP_COLUMNS = 0x14, KP_INT = 0x20, KP_MASK = 0x28 };
#define KEYS 28u

static uint32_t g_columns = 0x7F, g_mask = 1, g_down;   // g_down: bit row * 4 + column

static uint32_t rows(void)
{
    uint32_t i, r = 0;

    for (i = 0; i < KEYS; i++)
        if ((g_down >> i & 1u) && (~g_columns >> (i & 3u) & 1u))
            r |= 1u << (i >> 2);
    return r;
}

int keypad_level(void)
{
    return rows() && !(g_mask & 1u);
}

uint32_t keypad_read(uint32_t off, int *hit)
{
    if (off == KP_ROWS)
        return ~rows() & 0xFFu;
    if (off == KP_INT)
        return rows() ? 1u : 0u;
    *hit = 0;
    return 0;
}

void keypad_write(uint32_t off, uint32_t v)
{
    if (off == KP_COLUMNS)
        g_columns = v;
    else if (off == KP_MASK)
        g_mask = v;
}

void keypad_keys(uint32_t down)
{
    g_down = down;
    if (g_core.on)
        FPGA_REG(N70C_KEYS_SW) = down;
}

// The keypad table maps row 3, column 1 to scan code zero. Its interrupt schedules the stock keypad DFC without
// injecting a phone key.
void keypad_keyboard_poll(void)
{
    static int armed;
    const uint32_t wake = 1u << 13;
    int pending = guest_keyboard_pending();
    uint32_t current, next;

    if (!g_core.on || (!pending && !armed))
        return;
    current = FPGA_REG(N70C_KEYS_SW);
    next = (current & ~wake) | (pending ? wake : 0u);
    if (next != current)
        FPGA_REG(N70C_KEYS_SW) = next;
    armed = pending;
}

// The core takes the page over; the guest maps it natively from here (shadow_fill). Besides the keypad it is the MPUIO
// block (GPIO output, direction, edge and mask words, set early in boot): the core keeps every other word as last
// written.
void keypad_hand_over(void)
{
    uint32_t off;

    for (off = 0; off < 0x100u; off += 4u)
        if (off != KP_ROWS && off != KP_COLUMNS && off != KP_INT && off != KP_MASK)
            FPGA_DEV(KEYPAD_BASE + off, uint32_t) = io_value(KEYPAD_BASE + off);
    FPGA_DEV(KEYPAD_BASE + KP_COLUMNS, uint32_t) = g_columns;
    FPGA_DEV(KEYPAD_BASE + KP_MASK, uint32_t) = g_mask;
    FPGA_REG(N70C_KEYS_SW) = g_down;
}

void keypad_reset(void)
{
    g_columns = 0x7F;
    g_mask = 1;
    g_down = 0;
}
