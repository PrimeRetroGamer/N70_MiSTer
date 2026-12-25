// SPDX-License-Identifier: GPL-3.0-or-later
// Checks an ARM condition code (insn bits 31-28) against a PSR's N Z C V. Cond 15 means something different per
// decoder, so the caller picks the result with 'otherwise' (an undefined instruction's path passes 1).
#ifndef ARMCOND_H
#define ARMCOND_H

#include <stdint.h>

static inline int arm_cond(uint32_t cond, uint32_t psr, int otherwise)
{
    uint32_t n = psr >> 31 & 1u, z = psr >> 30 & 1u, c = psr >> 29 & 1u, v = psr >> 28 & 1u;

    switch (cond) {
    case 0: return z;
    case 1: return !z;
    case 2: return c;
    case 3: return !c;
    case 4: return n;
    case 5: return !n;
    case 6: return v;
    case 7: return !v;
    case 8: return c && !z;
    case 9: return !c || z;
    case 10: return n == v;
    case 11: return n != v;
    case 12: return !z && n == v;
    case 13: return z || n != v;
    case 14: return 1;
    default: return otherwise;
    }
}

#endif
