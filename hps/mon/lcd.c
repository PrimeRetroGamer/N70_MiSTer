// SPDX-License-Identifier: GPL-3.0-or-later
// The N70's display: a 176x208 smart panel with its own frame memory behind the OMAP SoSSI (0xFFFBAC00), fed
// by the OMAP LCD DMA channel (0xFFFEE3C0). The phone's LCD driver sends a command stream (MIPI DCS: column
// and row window, memory write) over SoSSI channel B, then pixels over channel A, written by the CPU or pushed
// by the LCD DMA from its frame buffer. The panel memory is the scan-out slot the N70 core shows (dev.c):
// every rectangle the driver sends is drawn into a copy of it in the format the driver chose, and a finished
// transfer is shown at once. Full-width rows of XRGB or RGB565 pixels, the normal case
// (the whole screen or a strip of it), are one DDR copy by the core (dev_copy_px) into the next slot. Nothing
// else of the guest's memory is ever looked at for display.
#include "mon.h"
#include "dev.h"

#define PW PL_FB_W
#define PH PL_FB_H

// SoSSI registers (32-bit): 0x00 ID, 0x04 INIT1 (channel A), 0x08 INIT2 (control/status), 0x0C INIT3 (bus
// format), 0x10 FIFO A, 0x14 REOTABLE, 0x18 TEARING, 0x1C INIT1B (channel B), 0x20 FIFO B
#define SO_INIT2_FIFO_READY 0x4u
#define SO_INIT2_IDLE       0x8u
#define SO_INIT2_REO_LOAD   0x20u

enum { FMT_XRGB, FMT_565, FMT_4444 };

static struct {
    uint32_t reg[9];
    uint32_t b_left;            // parameter bytes of the current command still to come
    uint8_t cmd, prm[8];
    uint32_t nprm;
    uint32_t xs, xe, ys, ye, cx, cy, madctl;
    int writing;                // after a memory write command, until the next command
    uint8_t rq[8];
    uint32_t rq_n, rq_i;        // panel read queue (FIFO A reads)
    int reo_next;               // the next REOTABLE word is the first after a load pulse
    uint32_t fmt;
    int dirty;                  // CPU pixel writes since the last frame
} g_so;

// LCD DMA channel, 16-bit registers at 0xFFFEE3C0 + 2 * i (OMAP1610 layout): 0 CSDP, 1 CCR, 2 CTRL,
// 4/5 TOP_B1 low/high, 12 SRC_EI_B1, 13 SRC_FI_B1, 16 SRC_EN_B1, 18 SRC_FN_B1
static uint16_t g_ld[32];
#define LD_CSDP 0
#define LD_CCR  1
#define LD_CTRL 2
#define LD_TOP_L 4
#define LD_TOP_U 5
#define LD_EI   12
#define LD_FI   13
#define LD_EN   16
#define LD_FN   18
#define LCD_DMA_LINE 25u

// the slot being drawn into: a copy of the panel picture the core shows, made at the first pixel of a CPU
// write or a partial transfer and shown when that is done
static uint32_t g_work;
static volatile uint32_t *g_wpx;    // its first pixel

// commands, CPU pixel words, DMA transfers, of which core copies, DMA units, refused transfers
static uint32_t g_lcd_stat[6];

// N70CMD_LCDPROF: 1 clears the counts, 0 logs them
void lcd_stats(int start)
{
    if (!start)
        logf("lcd panel: %u commands, %u cpu pixel words, %u dma transfers (%u core copies, %u units), "
             "%u refused", g_lcd_stat[0], g_lcd_stat[1], g_lcd_stat[2], g_lcd_stat[3], g_lcd_stat[4],
             g_lcd_stat[5]);
    for (uint32_t i = 0; i < 6u; i++)
        g_lcd_stat[i] = 0;
}

static int work_begin(void)
{
    if (!g_work) {
        if (!dev_lcd_on())
            return 0;
        g_work = dev_lcd_slot(1);
        g_wpx = (volatile uint32_t *)MON_VA_OF(g_work + 0x20u);
    }
    return 1;
}

static void work_show(void)
{
    if (g_work) {
        dev_lcd_show(g_work, 1);
        g_work = 0;
    }
}

// a rectangle of 0x00RRGGBB pixels written to the panel and shown (decoded video); 0 if it does not fit
int lcd_panel_put(uint32_t x, uint32_t y, uint32_t w, uint32_t h, const volatile uint32_t *pixels)
{
    if (!w || !h || x >= PW || y >= PH || w > PW - x || h > PH - y || !work_begin())
        return 0;
    for (uint32_t row = 0; row < h; row++)
        for (uint32_t col = 0; col < w; col++)
            g_wpx[(y + row) * PW + x + col] = pixels[row * w + col] & 0xFFFFFFu;
    work_show();
    return 1;
}

void lcd_reset(void)
{
    uint32_t i;

    for (i = 0; i < sizeof g_so.reg / sizeof g_so.reg[0]; i++)
        g_so.reg[i] = 0;
    g_so.b_left = g_so.nprm = g_so.rq_n = g_so.rq_i = 0;
    g_so.xs = g_so.ys = g_so.cx = g_so.cy = g_so.madctl = 0;
    g_so.xe = PW - 1u;
    g_so.ye = PH - 1u;
    g_so.writing = g_so.reo_next = g_so.dirty = 0;
    g_so.fmt = FMT_XRGB;
    for (i = 0; i < 32u; i++)
        g_ld[i] = 0;
    g_work = 0;
}

static inline uint32_t rgb565(uint32_t v)
{
    uint32_t r = v >> 11 & 31u, g = v >> 5 & 63u, b = v & 31u;
    return (r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2);
}

static inline uint32_t rgb4444(uint32_t v)
{
    return (v >> 8 & 15u) * 0x110000u | (v >> 4 & 15u) * 0x1100u | (v & 15u) * 0x11u;
}

static void panel_px(uint32_t rgb)
{
    uint32_t x = g_so.cx, y = g_so.cy;

    if (g_so.madctl & 0x40u)
        x = PW - 1u - x;
    if (g_so.madctl & 0x80u)
        y = PH - 1u - y;
    if (x < PW && y < PH && (g_work || work_begin()))
        g_wpx[y * PW + x] = rgb;
    if (++g_so.cx > g_so.xe) {
        g_so.cx = g_so.xs;
        if (++g_so.cy > g_so.ye)
            g_so.cy = g_so.ys;
    }
}

static void panel_unit16(uint32_t v)
{
    panel_px(g_so.fmt == FMT_4444 ? rgb4444(v & 0xFFFFu) : rgb565(v & 0xFFFFu));
}

// one transfer unit on channel A: a pixel in the 24-bit format, two 16-bit pixels (low half first) otherwise
static void panel_word(uint32_t w, unsigned size)
{
    if (!g_so.writing)
        return;
    if (g_so.fmt == FMT_XRGB)
        panel_px(w & 0xFFFFFFu);
    else {
        panel_unit16(w);
        if (size == 4)
            panel_unit16(w >> 16);
    }
}

static void panel_cmd_done(void)
{
    switch (g_so.cmd) {
    case 0x2A:
        g_so.xs = (uint32_t)g_so.prm[0] << 8 | g_so.prm[1];
        g_so.xe = (uint32_t)g_so.prm[2] << 8 | g_so.prm[3];
        if (g_so.xe >= PW)
            g_so.xe = PW - 1u;
        break;
    case 0x2B:
        g_so.ys = (uint32_t)g_so.prm[0] << 8 | g_so.prm[1];
        g_so.ye = (uint32_t)g_so.prm[2] << 8 | g_so.prm[3];
        if (g_so.ye >= PH)
            g_so.ye = PH - 1u;
        break;
    case 0x36:
        g_so.madctl = g_so.prm[0];
        break;
    }
}

static void panel_cmd(uint32_t c)
{
    g_lcd_stat[0]++;
    g_so.cmd = (uint8_t)c;
    g_so.nprm = 0;
    g_so.writing = 0;
    switch (c) {
    case 0x2C:      // memory write
        g_so.writing = 1;
        g_so.cx = g_so.xs;
        g_so.cy = g_so.ys;
        break;
    case 0x04: {    // display ID (dummy byte first); the driver accepts ID1 0x29, 0x45 or 0x83
        static const uint8_t r[] = { 0, 0x45, 0x00, 0x00 };
        for (uint32_t i = 0; i < sizeof r; i++)
            g_so.rq[i] = r[i];
        g_so.rq_n = sizeof r;
        g_so.rq_i = 0;
        break;
    }
    case 0x09: {    // display status: booster on, normal mode, display on, 18 bpp
        static const uint8_t r[] = { 0, 0xA0, 0x02, 0x04, 0x00 };
        for (uint32_t i = 0; i < sizeof r; i++)
            g_so.rq[i] = r[i];
        g_so.rq_n = sizeof r;
        g_so.rq_i = 0;
        break;
    }
    default:
        g_so.rq_n = g_so.rq_i = 0;
        break;
    }
}

static void fifob_write(uint32_t v)
{
    uint32_t ctl = g_so.reg[7], i;

    if (!(ctl & 0x40000u)) {
        panel_cmd(v & 0xFFu);
        g_so.b_left = 0;
        return;
    }
    if (!g_so.b_left)
        g_so.b_left = (ctl & 0x3FFFFu) + 1u;
    for (i = 0; i < 4u && g_so.b_left; i++, g_so.b_left--) {
        if (g_so.nprm < sizeof g_so.prm)
            g_so.prm[g_so.nprm] = (uint8_t)(v >> (8u * i));
        g_so.nprm++;
    }
    if (!g_so.b_left)
        panel_cmd_done();
}

static void reo_word(uint32_t v)
{
    if (!g_so.reo_next)
        return;
    g_so.reo_next = 0;
    if (v == 0x92859CC5u)
        g_so.fmt = FMT_4444;
    else if (v == 0x9AC5A928u)
        g_so.fmt = FMT_565;
    else
        g_so.fmt = FMT_XRGB;
}

uint32_t lcd_sossi_read(uint32_t off, int *hit)
{
    *hit = 1;
    if (off == 0x08u)
        return g_so.reg[2] | SO_INIT2_FIFO_READY | SO_INIT2_IDLE;
    if (off == 0x10u)
        return g_so.rq_i < g_so.rq_n ? g_so.rq[g_so.rq_i++] : 0u;
    if (off < 0x24u)
        return g_so.reg[off >> 2];
    *hit = 0;
    return 0;
}

void lcd_sossi_write(uint32_t off, unsigned size, uint32_t v)
{
    if (off >= 0x24u || (off & 3u))
        return;
    switch (off) {
    case 0x08:
        if ((v & SO_INIT2_REO_LOAD) && !(g_so.reg[2] & SO_INIT2_REO_LOAD))
            g_so.reo_next = 1;
        break;
    case 0x0C:
        if ((v & 0xFFu) == 0x47u)
            g_so.fmt = FMT_XRGB;
        break;
    case 0x10:
        g_lcd_stat[1]++;
        panel_word(v, size);
        g_so.dirty = 1;
        break;
    case 0x14:
        reo_word(v);
        break;
    case 0x20:
        fifob_write(v);
        break;
    }
    if (off != 0x10u && off != 0x20u)
        g_so.reg[off >> 2] = size == 4 ? v : (g_so.reg[off >> 2] & ~0xFFFFu) | (v & 0xFFFFu);
}

// monitor tick (100 Hz): show what the CPU wrote to the panel itself (power-on fill, recovery redraw)
void lcd_tick(void)
{
    if (g_so.dirty) {
        g_so.dirty = 0;
        work_show();
    }
}

// whole rows of XRGB or RGB565 pixels from one contiguous buffer, the panel's window full width and the
// cursor at a row start: they are contiguous in the slot too, so the core copies them (RGB565 expanded to
// XRGB on the way; the guest's dirty cache lines go to DDR first) over a copy of the frame shown, or over
// nothing when they cover the whole screen
static int lcd_dma_rows(uint32_t src, uint32_t es, uint32_t en, uint32_t fn, int32_t ei, int32_t fi)
{
    int expand = g_so.fmt == FMT_565;
    uint32_t host, a, bytes = en * fn * es, n = expand ? bytes / 2u : bytes / 4u, rows = n / PW, y = g_so.cy;

    if (es < 2u || (es == 2u && !expand) || ei || fi || !rows || n != rows * PW || (src & 7u) ||
        g_so.fmt == FMT_4444 || !g_so.writing || g_so.madctl || g_so.xs || g_so.xe != PW - 1u || g_so.cx ||
        y < g_so.ys || y > g_so.ye || rows > g_so.ye + 1u - y || !dev_can_copy())
        return 0;
    host = guest_pa_host(src, bytes);
    if (!host)
        return 0;
    for (a = MON_VA_OF(host); a < MON_VA_OF(host) + bytes; a += 32u)
        MCR15(0, 7, 10, 1, a);      // DCCMVAC
    l2_range(0x7B0u, host, host + bytes);   // guest RAM is outer write-back: the core reads DDR
    if (rows == PH)
        g_work = 0;                 // anything drawn but not shown yet is covered
    else
        work_show();
    a = dev_lcd_slot(rows != PH);
    dev_copy_px(host, a + 0x20u + y * PW * 4u, bytes, expand);
    dev_lcd_show(a, 0);
    g_so.cy = y + rows > g_so.ye ? g_so.ys : y + rows;
    g_lcd_stat[3]++;
    return 1;
}

// run the transfer the driver set up: element size from CSDP, CCR bits 12-13 = 3 double index (element
// index EI and frame index FI, both in bytes plus one), otherwise post-increment
static void lcd_dma_run(void)
{
    uint32_t src = (uint32_t)g_ld[LD_TOP_U] << 16 | g_ld[LD_TOP_L];
    uint32_t es = 1u << (g_ld[LD_CSDP] & 3u), en = g_ld[LD_EN], fn = g_ld[LD_FN], f, e;
    int32_t ei = 0, fi = 0;
    int64_t span;
    const uint8_t *p, *base;

    if (((g_ld[LD_CCR] >> 12) & 3u) == 3u) {
        ei = (int16_t)g_ld[LD_EI] - 1;
        fi = (int16_t)g_ld[LD_FI] - 1;
    }
    if (!en || !fn || es > 4u) {
        g_lcd_stat[5]++;
        return;
    }
    g_lcd_stat[2]++;
    g_lcd_stat[4] += en * fn;
    if (!dev_lcd_on() || lcd_dma_rows(src, es, en, fn, ei, fi))
        return;
    span = ((int64_t)en * (es + ei) + fi) * fn;                 // what the loop below can read
    base = span > 0 && span <= 0x100000 ? guest_pa_ptr(src, (uint32_t)span) : NULL;
    if (!base) {
        g_lcd_stat[5]++;
        return;
    }
    p = base;
    for (f = 0; f < fn; f++) {
        for (e = 0; e < en; e++) {
            uint32_t w = es == 4u ? *(const uint32_t *)p : es == 2u ? *(const uint16_t *)p : *p;
            panel_word(w, es);
            p += es + (e + 1u < en ? ei : fi);
        }
    }
    work_show();
}

uint32_t lcd_dma_read(uint32_t off, unsigned size, int *hit)
{
    uint32_t i = off >> 1;

    *hit = 1;
    if (i >= 32u)
        return 0;
    if (size == 4 && i + 1u < 32u)
        return g_ld[i] | (uint32_t)g_ld[i + 1u] << 16;
    if (size == 1)
        return g_ld[i] >> ((off & 1u) * 8u) & 0xFFu;
    return g_ld[i];
}

void lcd_dma_write(uint32_t off, unsigned size, uint32_t v)
{
    uint32_t i = off >> 1;
    int start;

    if (i >= 32u)
        return;
    start = 0;
    if (size == 4) {
        if (i == LD_CCR - 1u && (v >> 16 & 0x80u) && !(g_ld[LD_CCR] & 0x80u))
            start = 1;
        g_ld[i] = (uint16_t)v;
        if (i + 1u < 32u)
            g_ld[i + 1u] = (uint16_t)(v >> 16);
    } else if (size == 2) {
        if (i == LD_CCR && (v & 0x80u) && !(g_ld[LD_CCR] & 0x80u))
            start = 1;
        g_ld[i] = (uint16_t)v;
    } else {
        uint32_t sh = (off & 1u) * 8u;
        g_ld[i] = (uint16_t)((g_ld[i] & ~(0xFFu << sh)) | (v & 0xFFu) << sh);
    }
    if (!start)
        return;
    lcd_dma_run();
    // done at once: channel disabled, block 1 done (an interrupt if CTRL bit 1 enables it)
    g_ld[LD_CCR] &= (uint16_t)~0x80u;
    g_ld[LD_CTRL] |= 0x8u;
}

// IH1 line 25 (Lv1_DMAChLCD): block 1 done with its interrupt enabled
void lcd_levels(uint32_t *m)
{
    if ((g_ld[LD_CTRL] & 0x8u) && (g_ld[LD_CTRL] & 0x2u))
        m[0] |= 1u << LCD_DMA_LINE;
}
