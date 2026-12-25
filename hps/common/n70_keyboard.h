// SPDX-License-Identifier: GPL-3.0-or-later
// Characters typed on a USB keyboard, from MiSTer's Main to the monitor (mon/keyboard.c).
#ifndef N70_KEYBOARD_H
#define N70_KEYBOARD_H

#include <stdint.h>
#include "n70_platform.h"

// Monitor writes ready/read, MiSTer Main writes write/characters.
#define N70_KEYBOARD_READY 0x4E37304Bu
#define N70_KEYBOARD_SLOTS 64u

struct n70_keyboard {
    uint32_t ready, read, write;
    uint32_t characters[N70_KEYBOARD_SLOTS];
};

#endif
