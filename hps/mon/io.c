// SPDX-License-Identifier: GPL-3.0-or-later
// Guest I/O: every access to a guest physical address outside RAM lands here (emulated load/store).
// Unknown registers read back what was last written; some read fixed values (boot-time
// status bits the firmware polls).
#include "mon.h"
#include "dev.h"

#define IO_N 4096u

struct ioreg {
    uint32_t pa;
    uint32_t val;
};

static struct ioreg g_io[IO_N];
static uint32_t g_io_used;

static const uint32_t g_fixed[][2] = {
    { 0xFFFE2004u, 0xB5F7u },           // production ID 1: OMAP1710
    { 0xFFFED404u, 0x3B5F702Fu },       // JTAG IDCODE
    { 0xFFFEB014u, 0x1u },              // 32k WDT SYSSTATUS: reset done
    { 0xFFFED400u, 0x03330000u },       // die revision the secure-call trampoline accepts
};

// the entry of pa, or the free one where it goes (pa 0), 0: neither
static struct ioreg *io_slot(uint32_t pa)
{
    uint32_t h = HASH_MULTIPLY(pa >> 2) >> 20, i;

    for (i = 0; i < IO_N; i++) {
        struct ioreg *r = &g_io[(h + i) & (IO_N - 1u)];
        if (r->pa == pa || !r->pa)
            return r;
    }
    return 0;
}

static struct ioreg *io_find(uint32_t pa)
{
    struct ioreg *r = io_slot(pa);

    if (!r || r->pa)
        return r;
    if (g_io_used >= IO_N - 1u)
        return 0;
    g_io_used++;
    r->pa = pa;
    return r;
}

// the word at pa as the guest last left it (0 if never touched)
uint32_t io_value(uint32_t pa)
{
    const struct ioreg *r = io_slot(pa);

    return r && r->pa ? r->val : 0;
}

void io_reset(void)
{
    memset(g_io, 0, sizeof g_io);
    g_io_used = 0;
}

// size 1, 2 or 4; pa is the access address (byte lanes of the containing word)
uint32_t io_access(uint32_t pa, unsigned size, int write, uint32_t v)
{
    uint32_t wpa = pa & ~3u, sh = (pa & 3u) * 8u, mask = size == 4 ? 0xFFFFFFFFu : ((1u << (size * 8u)) - 1u);
    struct ioreg *r = io_find(wpa);
    uint32_t i, cur;
    int hit;

    ST->traps[N70T_IO]++;
    dev_advance();
    if (!r) {
        mlog("io: register table full at %08x", pa);
        return 0;
    }
    if (write) {
        r->val = (r->val & ~(mask << sh)) | (v & mask) << sh;
        dev_write(pa, size, v & mask);
        return 0;
    }
    cur = r->val;
    v = dev_read(pa, size, &hit);
    if (hit)
        cur = (cur & ~(mask << sh)) | (v & mask) << sh;
    for (i = 0; i < sizeof g_fixed / sizeof g_fixed[0]; i++)
        if (g_fixed[i][0] == wpa)
            cur = g_fixed[i][1];
    return cur >> sh & mask;
}
