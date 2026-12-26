// SPDX-License-Identifier: GPL-3.0-or-later
// Stands in for the phone's secure ROM, of which there is no dump: answers its calls.
#include "guest.h"
#include "dev.h"

// what a call carries: the argument list and what its words point at
static void log_call(uint32_t args)
{
    uint32_t k, w[8], v[4], j;
    int ok = 1;

    for (k = 0; k < 8u; k++)
        w[k] = gpa_rd32(args + 4u * k, &ok);
    logt("secure   r6 %08x r7 %08x args %08x %08x %08x %08x %08x %08x %08x %08x", g_f->r[6], g_f->r[7], w[0], w[1],
         w[2], w[3], w[4], w[5], w[6], w[7]);
    for (k = 0; k < 8u; k++) {
        if ((w[k] & 3u) || w[k] < 0x10000000u || gpa_host(w[k]) == G_NONE || gpa_host(w[k] + 15u) == G_NONE)
            continue;           // only aligned pointers into SDRAM
        for (j = 0; j < 4u; j++)
            v[j] = gpa_rd32(w[k] + 4u * j, &ok);
        logt("secure   [%u] %08x: %08x %08x %08x %08x", k, w[k], v[0], v[1], v[2], v[3]);
    }
}

void secure_rom_call(void)
{
    static const uint8_t hash[16] = { 0x19, 0x5F, 0x11, 0x1A, 0x95, 0x43, 0xA8, 0x64,
                                      0x4E, 0x77, 0xE1, 0x67, 0x72, 0x96, 0xAB, 0x23 };
    uint32_t gm = g_f->spsr & PSR_MODE, cmd, args, buf, i, lr = gr_get(gm, 14), sp = gr_get(gm, 13);
    int ok = 1;

    cmd = gpa_rd32(g_f->r[4] + 12u, &ok) >> 16;
    args = gpa_rd32(g_f->r[5], &ok);
    if (cmd == 0x0Fu) {
        buf = gpa_rd32(args + 4u, &ok);
        ok = ok && guest_pa_host(buf, sizeof hash);
        for (i = 0; i < 16u && ok; i++)
            *(volatile uint8_t *)MON_VA_OF(gpa_host(buf + i)) = hash[i];
    }
    logt("secure ROM call: cmd %x args %08x lr %08x%s", cmd, args, lr, ok ? "" : " (bad pointer)");
    log_call(args);
    g_f->r[0] = 1;
    g_f->r[4] = 1;
    gr_set(gm, 13, sp + 4u);
    g_f->lr = (lr & ~0xFFFu) + 0xCu;
}
