// SPDX-License-Identifier: GPL-3.0-or-later
// Larger device models for the native guest: the OMAP NAND controller
// with its 64MB small-page chip; the SSI modem link (ssi.c) and the fake DSP bridge (dsp.c).
#include "mon.h"
#include "dev.h"
#include "ssi.h"
#include "dsp.h"

// ---- NAND: controller at 0xFFFBCC00, chip 131072 pages of 512 + 16 bytes at PL_NAND_BASE ----

#define NAND_BASE       0xFFFBCC00u
#define NAND_PAGE       528u
#define NAND_PAGES      131072u
#define NAND_PPB        32u

static uint8_t *const g_chip = (uint8_t *)MON_VA_OF(PL_NAND_BASE);
static volatile uint8_t *const g_dirty = (volatile uint8_t *)MON_VA_OF(PL_NAND_DIRTY_BASE);   // n70ctl autosave

static struct {
    uint32_t address, command, cursor, page, area, status;
    uint8_t pend[NAND_PAGE];
    uint32_t npend;
    uint32_t unsupported[8];    // bit per command byte seen that the model does not do (logged once)
} g_nand;

static int nand_read_area(uint32_t c, uint32_t *area)
{
    if (c == 0x00u || c == 0x01u || c == 0x50u) {
        *area = c == 0x00u ? 0u : c == 0x01u ? 256u : 512u;
        return 1;
    }
    return 0;
}

static uint32_t nand_byte(void)
{
    uint32_t i, a;

    if (g_nand.command == 0x70u)
        return g_nand.status;
    i = g_nand.cursor++;
    if (g_nand.command == 0x90u && g_nand.address == 0u) {
        if (i < 2u)
            return i ? 0x36u : 0xECu;
    } else if (nand_read_area(g_nand.command, &a)) {
        if (g_nand.page < NAND_PAGES && i < NAND_PAGE)
            return g_chip[g_nand.page * NAND_PAGE + i];
    }
    return 0xFFu;
}

static void nand_program(void)
{
    uint32_t k;
    uint8_t *p;

    if (g_nand.page >= NAND_PAGES || !g_nand.npend || g_nand.cursor + g_nand.npend > NAND_PAGE) {
        g_nand.status = 0xC1u;
        return;
    }
    p = g_chip + g_nand.page * NAND_PAGE + g_nand.cursor;
    for (k = 0; k < g_nand.npend; k++)
        p[k] &= g_nand.pend[k];
    g_dirty[g_nand.page / NAND_PPB] = 1;
    g_nand.status = 0xC0u;
}

static void nand_erase(void)
{
    // the erase port packs the first row byte in bits 0..7 and the others above bit 8; no column
    uint32_t row = (g_nand.address >> 9) << 8 | (g_nand.address & 0xFFu), first = row - row % NAND_PPB, k;
    uint8_t *p;

    if (row >= NAND_PAGES) {
        g_nand.status = 0xC1u;
        return;
    }
    p = g_chip + first * NAND_PAGE;
    for (k = 0; k < NAND_PPB * NAND_PAGE; k++)
        p[k] = 0xFFu;
    g_dirty[first / NAND_PPB] = 1;
    g_nand.status = 0xC0u;
}

static uint32_t nand_read(uint32_t off, unsigned size, int *hit)
{
    uint32_t v = 0, k, a;

    *hit = 1;
    if (off == 0x1Cu || off == 0x68u)       // ready, reset ready
        return 1;
    if (off == 0x2Cu)                       // ECC: packs to all FF in the spare (erased spares match)
        return 0x0FFF0FFFu;
    if (off == 0x18u)                       // FIFO status
        return nand_read_area(g_nand.command, &a) ? 4u : g_nand.command == 0x80u ? 8u : 0u;
    if (off != 0x04u && off != 0x54u) {
        *hit = 0;
        return 0;
    }
    for (k = 0; k < size; k++)
        v |= nand_byte() << (8u * k);
    return v;
}

static void nand_write(uint32_t off, unsigned size, uint32_t v)
{
    uint32_t prev, c, k;

    if (off == 0x08u) {
        g_nand.address = v;
    } else if ((off == 0x04u || off == 0x54u) && g_nand.command == 0x80u) {
        for (k = 0; k < size && g_nand.npend < NAND_PAGE; k++)
            g_nand.pend[g_nand.npend++] = (uint8_t)(v >> (8u * k));
    } else if (off == 0x20u || off == 0x24u) {
        prev = g_nand.command;
        c = g_nand.command = v & 0xFFu;
        if (c == 0xFFu) {
            g_nand.address = g_nand.cursor = g_nand.page = g_nand.area = 0;
            g_nand.npend = 0;
            g_nand.status = 0xC0u;
        } else if (c == 0x90u) {
            g_nand.cursor = 0;
        } else if (nand_read_area(c, &g_nand.area) || c == 0x80u) {
            g_nand.page = g_nand.address >> 9;
            g_nand.cursor = g_nand.area + (g_nand.address & 0xFFu);
            if (c == 0x80u)
                g_nand.npend = 0;
        } else if (c == 0x10u && prev == 0x80u) {
            nand_program();
            g_nand.npend = 0;
        } else if (c == 0xD0u && prev == 0x60u) {
            nand_erase();
        } else if (c != 0x60u && c != 0x70u) {
            // an unimplemented operation is never reported as successful
            if (!(g_nand.unsupported[c >> 5] & 1u << (c & 31u)))
                logf("nand: command %02x not modelled", c);
            g_nand.unsupported[c >> 5] |= 1u << (c & 31u);
            g_nand.status = 0xC1u;
        }
    }
}

// ---- hooks for dev.c ----

void dev_ext_reset(void)
{
    uint8_t *p = (uint8_t *)&g_nand;
    uint32_t i;

    for (i = 0; i < sizeof g_nand; i++)
        p[i] = 0;
    g_nand.command = 0xFFu;
    g_nand.status = 0xC0u;
    ssi_reset();
    mmc_reset();
    dsp_reset();
}

void dev_ext_tick(uint32_t n)
{
    ssi_tick(n);
    dsp_tick(n);
    mmc_tick();
}

uint64_t dev_ext_next(void)
{
    uint64_t a = ssi_next(), b = dsp_next();

    uint64_t next = a < b ? a : b, card = mmc_next();
    return next < card ? next : card;
}

void dev_ext_levels(uint32_t *m)
{
    ssi_levels(m);
    dsp_levels(m);
    mmc_levels(m);
}

uint32_t dev_ext_read(uint32_t pa, unsigned size, int *hit)
{
    if (pa - NAND_BASE < 0x100u)
        return nand_read(pa - NAND_BASE, size, hit);
    if (mmc_owns(pa))
        return mmc_read(pa, size, hit);
    if (pa - SSI_BASE < SSI_SIZE) {
        *hit = 1;
        return ssi_read(pa - SSI_BASE, size);
    }
    return dsp_read(pa, size, hit);
}

void dev_ext_write(uint32_t pa, unsigned size, uint32_t v)
{
    if (pa - NAND_BASE < 0x100u)
        nand_write(pa - NAND_BASE, size, v);
    else if (mmc_owns(pa))
        mmc_write(pa, size, v);
    else if (pa - SSI_BASE < SSI_SIZE)
        ssi_write(pa - SSI_BASE, size, v);
    else
        dsp_write(pa, size, v);
}

void dev_ext_gpio(uint32_t bank, uint32_t old, uint32_t now)
{
    ssi_gpio(bank, old, now);
}
