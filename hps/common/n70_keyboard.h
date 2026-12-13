// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_KEYBOARD_H
#define N70_KEYBOARD_H

#include <stdint.h>

// Monitor writes ready/read, MiSTer Main writes write/characters.
#define N70_KEYBOARD_PA 0x38A10000u
#define N70_KEYBOARD_READY 0x4E37304Bu
#define N70_KEYBOARD_SLOTS 64u

struct n70_keyboard {
    uint32_t ready, read, write;
    uint32_t characters[N70_KEYBOARD_SLOTS];
};

#endif
