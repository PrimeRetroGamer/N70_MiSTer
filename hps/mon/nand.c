// SPDX-License-Identifier: GPL-3.0-or-later
// The OMAP NAND controller with its 64 MB small-page chip: 131072 pages of 512 + 16 bytes at PL_NAND_BASE. The phone
// uses the one in the N70 core (rtl/n70_nand.sv) when that is loaded before it starts.
#include "mon.h"
#include "dev.h"

// the controller's registers
enum { NC_DATA = 0x04, NC_ADDRESS = 0x08, NC_STATUS = 0x18, NC_READY = 0x1C, NC_COMMAND = 0x20, NC_COMMAND2 = 0x24,
       NC_ECC = 0x2C, NC_DATA_FIFO = 0x54, NC_RESET_DONE = 0x68 };
#define FIFO_READABLE   4u
#define FIFO_WRITABLE   8u
// the chip's commands, and its status after them
enum { CMD_READ_A = 0x00, CMD_READ_B = 0x01, CMD_PROGRAM = 0x10, CMD_READ_SPARE = 0x50, CMD_ERASE_SETUP = 0x60,
       CMD_STATUS = 0x70, CMD_WRITE = 0x80, CMD_READ_ID = 0x90, CMD_ERASE = 0xD0, CMD_RESET = 0xFF };
#define STATUS_OK       0xC0u
#define STATUS_FAILED   0xC1u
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
    if (c == CMD_READ_A || c == CMD_READ_B || c == CMD_READ_SPARE) {
        *area = c == CMD_READ_A ? 0u : c == CMD_READ_B ? 256u : 512u;
        return 1;
    }
    return 0;
}

static uint32_t nand_byte(void)
{
    uint32_t i, a;

    if (g_nand.command == CMD_STATUS)
        return g_nand.status;
    i = g_nand.cursor++;
    if (g_nand.command == CMD_READ_ID && g_nand.address == 0u) {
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
        g_nand.status = STATUS_FAILED;
        return;
    }
    p = g_chip + g_nand.page * NAND_PAGE + g_nand.cursor;
    for (k = 0; k < g_nand.npend; k++)
        p[k] &= g_nand.pend[k];
    g_dirty[g_nand.page / NAND_PPB] = 1;
    g_nand.status = STATUS_OK;
}

static void nand_erase(void)
{
    // the erase port packs the first row byte in bits 0..7 and the others above bit 8; no column
    uint32_t row = (g_nand.address >> 9) << 8 | (g_nand.address & 0xFFu), first = row - row % NAND_PPB, k;
    uint8_t *p;

    if (row >= NAND_PAGES) {
        g_nand.status = STATUS_FAILED;
        return;
    }
    p = g_chip + first * NAND_PAGE;
    for (k = 0; k < NAND_PPB * NAND_PAGE; k++)
        p[k] = 0xFFu;
    g_dirty[first / NAND_PPB] = 1;
    g_nand.status = STATUS_OK;
}

uint32_t nand_read(uint32_t off, unsigned size, int *hit)
{
    uint32_t v = 0, k, a;

    *hit = 1;
    if (off == NC_READY || off == NC_RESET_DONE)
        return 1;
    if (off == NC_ECC)                      // packs to all FF in the spare (erased spares match)
        return 0x0FFF0FFFu;
    if (off == NC_STATUS)
        return nand_read_area(g_nand.command, &a) ? FIFO_READABLE : g_nand.command == CMD_WRITE ? FIFO_WRITABLE : 0u;
    if (off != NC_DATA && off != NC_DATA_FIFO) {
        *hit = 0;
        return 0;
    }
    for (k = 0; k < size; k++)
        v |= nand_byte() << (8u * k);
    return v;
}

static void nand_command(uint32_t c)
{
    uint32_t prev = g_nand.command;

    g_nand.command = c;
    if (c == CMD_RESET) {
        g_nand.address = g_nand.cursor = g_nand.page = g_nand.area = 0;
        g_nand.npend = 0;
        g_nand.status = STATUS_OK;
    } else if (c == CMD_READ_ID) {
        g_nand.cursor = 0;
    } else if (nand_read_area(c, &g_nand.area) || c == CMD_WRITE) {
        g_nand.page = g_nand.address >> 9;
        g_nand.cursor = g_nand.area + (g_nand.address & 0xFFu);
        if (c == CMD_WRITE)
            g_nand.npend = 0;
    } else if (c == CMD_PROGRAM && prev == CMD_WRITE) {
        nand_program();
        g_nand.npend = 0;
    } else if (c == CMD_ERASE && prev == CMD_ERASE_SETUP) {
        nand_erase();
    } else if (c != CMD_ERASE_SETUP && c != CMD_STATUS) {
        // an unimplemented operation is never reported as successful
        if (!(g_nand.unsupported[c >> 5] & 1u << (c & 31u)))
            mlog("nand: command %02x not modelled", c);
        g_nand.unsupported[c >> 5] |= 1u << (c & 31u);
        g_nand.status = STATUS_FAILED;
    }
}

void nand_write(uint32_t off, unsigned size, uint32_t v)
{
    uint32_t k;

    if (off == NC_ADDRESS) {
        g_nand.address = v;
    } else if ((off == NC_DATA || off == NC_DATA_FIFO) && g_nand.command == CMD_WRITE) {
        for (k = 0; k < size && g_nand.npend < NAND_PAGE; k++)
            g_nand.pend[g_nand.npend++] = (uint8_t)(v >> (8u * k));
    } else if (off == NC_COMMAND || off == NC_COMMAND2) {
        nand_command(v & 0xFFu);
    }
}

void nand_reset(void)
{
    memset(&g_nand, 0, sizeof g_nand);
    g_nand.command = CMD_RESET;
    g_nand.status = STATUS_OK;
}
