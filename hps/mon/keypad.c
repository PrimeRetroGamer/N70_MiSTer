// SPDX-License-Identifier: GPL-3.0-or-later
// The keypad is in the FPGA (rtl/n70_keypad.sv); the monitor only wakes the phone's key handler for typed text.
#include "mon.h"
#include "dev.h"

// The keypad table maps row 3, column 1 to scan code zero. Its interrupt schedules the stock keypad DFC without
// injecting a phone key.
void keypad_keyboard_poll(void)
{
    static int armed;
    const uint32_t wake = 1u << 13;
    int pending = guest_keyboard_pending();
    uint32_t current, next;

    if (!pending && !armed)
        return;
    current = FPGA_REG(N70C_KEYS_SW);
    next = (current & ~wake) | (pending ? wake : 0u);
    if (next != current)
        FPGA_REG(N70C_KEYS_SW) = next;
    armed = pending;
}
