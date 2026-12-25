// SPDX-License-Identifier: GPL-3.0-or-later
// Guest I/O: every access to a guest physical address outside RAM lands here (emulated load/store).
// Unknown registers read back what was last written; some read fixed values (boot-time
// status bits the firmware polls). The first ST->io_log_n accesses of each register and direction are logged.
#include "mon.h"
#include "dev.h"

#define IO_N 4096u

struct ioreg {
    uint32_t pa;
    uint32_t val;
    uint16_t nr;
    uint16_t nw;
    uint32_t hot;           // accesses since the last io_top
    uint32_t pc;            // last reader
};

static struct ioreg g_io[IO_N];
static uint32_t g_io_used;

static const uint32_t g_fixed[][2] = {
    { 0xFFFE2004u, 0xB5F7u },           // production ID 1: OMAP1710
    { 0xFFFED404u, 0x3B5F702Fu },       // JTAG IDCODE
    { 0xFFFEB014u, 0x1u },              // 32k WDT SYSSTATUS: reset done
    { 0xFFFED400u, 0x03330000u },       // die revision the secure-call trampoline accepts
};
static const uint32_t g_set[][2] = {
    { 0xFFFE084Cu, 0x8000u },           // ULPD APLL_CTRL: locked
    { 0xFFFECF00u, 0x1u },              // DPLL1_CTL: locked (a clock change waits for it after restoring the setting)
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

// the word at pa as the guest last left it (0 if never touched): handing a page over to the FPGA
uint32_t io_value(uint32_t pa)
{
    const struct ioreg *r = io_slot(pa);

    return r && r->pa ? r->val : 0;
}

void io_top(void)
{
    uint32_t k, i, best;

    for (k = 0; k < 12u; k++) {
        best = IO_N;
        for (i = 0; i < IO_N; i++)
            if (g_io[i].pa && g_io[i].hot && (best == IO_N || g_io[i].hot > g_io[best].hot))
                best = i;
        if (best == IO_N)
            break;
        mlog("iotop %08x accesses %u val %08x pc %08x", g_io[best].pa, g_io[best].hot, g_io[best].val, g_io[best].pc);
        g_io[best].hot = 0;
    }
    for (i = 0; i < IO_N; i++)
        g_io[i].hot = 0;
}

void io_reset(void)
{
    memset(g_io, 0, sizeof g_io);
    g_io_used = 0;
}

// size 1, 2 or 4; pa is the access address (byte lanes of the containing word)
uint32_t io_access(uint32_t pa, unsigned size, int write, uint32_t v, uint32_t pc)
{
    uint32_t wpa = pa & ~3u, sh = (pa & 3u) * 8u, mask = size == 4 ? 0xFFFFFFFFu : ((1u << (size * 8u)) - 1u);
    struct ioreg *r = io_find(wpa);
    uint32_t i, cur, n;
    int hit;

    uint32_t ts = pf_t0();
    ST->traps[N70T_IO]++;
    dev_advance();
    sub_add(PS_IO_ADVANCE, ts);
    ts = pf_t0();
    if (!r) {
        mlog("io: register table full at %08x", pa);
        return 0;
    }
    if (write) {
        r->val = (r->val & ~(mask << sh)) | (v & mask) << sh;
        n = r->nw < 0xFFFFu ? ++r->nw : r->nw;
        r->hot++;
        r->pc = pc;
        dev_write(pa, size, v & mask);
        sub_add(PS_IO_DEVICE, ts);
        if (n <= ST->io_log_n)
            mlog("io W %08x %u %08x pc %08x", pa, size, v & mask, pc);
        return 0;
    }
    cur = r->val;
    v = dev_read(pa, size, &hit);
    sub_add(PS_IO_DEVICE, ts);
    if (hit)
        cur = (cur & ~(mask << sh)) | (v & mask) << sh;
    for (i = 0; i < sizeof g_fixed / sizeof g_fixed[0]; i++)
        if (g_fixed[i][0] == wpa)
            cur = g_fixed[i][1];
    for (i = 0; i < sizeof g_set / sizeof g_set[0]; i++)
        if (g_set[i][0] == wpa)
            cur |= g_set[i][1];
    v = cur >> sh & mask;
    r->hot++;
    r->pc = pc;
    n = r->nr < 0xFFFFu ? ++r->nr : r->nr;
    if (n <= ST->io_log_n)
        mlog("io R %08x %u %08x pc %08x", pa, size, v, pc);
    return v;
}
