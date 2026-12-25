// SPDX-License-Identifier: GPL-3.0-or-later
// The core's registers, memory reads and screenshots, for diagnostics.
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "ctl.h"

int cmd_fpga(void)
{
    uint32_t fb;

    if (!core_ready(1))
        return 1;
    fb = mrd(PL_FPGA_REGS_PA + N70C_FB);
    printf("N70 core version %u\n", mrd(PL_FPGA_REGS_PA + N70C_VERSION));
    printf("keys: pad/keyboard %07x, n70ctl %07x, keypad sees %07x, interrupt %u\n",
           mrd(PL_FPGA_REGS_PA + N70C_KEYS_HPS), mrd(PL_FPGA_REGS_PA + N70C_KEYS_SW),
           mrd(PL_FPGA_REGS_PA + N70C_KEYS), mrd(PL_FPGA_REGS_PA + N70C_IRQ) & 1u);
    printf("keypad: KBR %02x KBC %02x INT %u MASK %u\n", mrd(PL_FPGA_PA + 0xB5010u),
           mrd(PL_FPGA_PA + 0xB5014u), mrd(PL_FPGA_PA + 0xB5020u), mrd(PL_FPGA_PA + 0xB5028u));
    printf("screen: %u frames scanned, from %08x\n", fb >> 16, mrd(PL_FPGA_REGS_PA + N70C_FB_BASE));
    uint32_t c = mrd(PL_FPGA_REGS_PA + N70C_AUD_CTL), w = mrd(PL_FPGA_REGS_PA + N70C_AUD_WR),
             r = mrd(PL_FPGA_REGS_PA + N70C_AUD_RD), s = mrd(PL_FPGA_REGS_PA + N70C_AUD_STEP);
    printf("audio: %s%s, %u Hz, prime %u words, wr %05x rd %05x (%u bytes queued), %u underruns\n",
           c & 1u ? "on" : "off", c & 2u ? " stereo" : "", (uint32_t)(((uint64_t)s * 48000u + 0x80000000u) >> 32),
           c >> 16, w, r, (w - (r & ~7u)) & (PL_AUD_SIZE - 1u), mrd(PL_FPGA_REGS_PA + N70C_AUD_UNDER));
    return 0;
}

int cmd_peek(uint32_t pa, uint32_t n)
{
    uint32_t i;
    pa &= ~3u;
    for (i = 0; i < n; i++) {
        if (i % 4 == 0)
            printf("%s%08x:", i ? "\n" : "", pa + i * 4);
        printf(" %08x", mrd(pa + i * 4));
    }
    printf("\n");
    return 0;
}

int cmd_dump(uint32_t pa, uint32_t len, const char *path)
{
    FILE *f = fopen(path, "wb");
    static uint8_t buf[1 << 16];
    uint32_t off, n;

    if (!f) {
        printf("%s: %s\n", path, strerror(errno));
        return 1;
    }
    for (off = 0; off < len; off += n) {
        n = len - off < sizeof buf ? len - off : sizeof buf;
        ddr_read(pa + off, buf, (n + 3u) & ~3u);
        if (fwrite(buf, 1, n, f) != n) {
            perror(path);
            fclose(f);
            return 1;
        }
    }
    int failed = fflush(f);
    if (!failed)
        failed = fsync(fileno(f));
    if (fclose(f))
        failed = -1;
    if (failed) {
        perror(path);
        return 1;
    }
    printf("wrote %u bytes to %s\n", len, path);
    return 0;
}

static uint32_t crc32b(uint32_t c, const uint8_t *p, uint32_t n)
{
    uint32_t k;

    c = ~c;
    while (n--) {
        c ^= *p++;
        for (k = 0; k < 8; k++)
            c = c >> 1 ^ (0xEDB88320u & -(c & 1u));
    }
    return ~c;
}

static void png_chunk(FILE *f, const char *type, const uint8_t *d, uint32_t n)
{
    uint8_t h[8] = { (uint8_t)(n >> 24), (uint8_t)(n >> 16), (uint8_t)(n >> 8), (uint8_t)n };
    uint32_t c;

    memcpy(h + 4, type, 4);
    c = crc32b(crc32b(0, h + 4, 4), d, n);
    fwrite(h, 1, 8, f);
    if (n)
        fwrite(d, 1, n, f);
    h[0] = (uint8_t)(c >> 24);
    h[1] = (uint8_t)(c >> 16);
    h[2] = (uint8_t)(c >> 8);
    h[3] = (uint8_t)c;
    fwrite(h, 1, 4, f);
}

// The phone screen as an RGB PNG (stored deflate blocks), scaled by 1..4: the frame the core shows, a copy of
// the LCD panel's memory (0x00RRGGBB).
int cmd_shot(const char *path, int scale)
{
    static uint32_t px[PL_FB_W * PL_FB_H];
    static uint8_t raw[(1 + PL_FB_W * 3 * 4) * PL_FB_H * 4];
    static uint8_t z[sizeof raw + (sizeof raw / 65535 + 1) * 5 + 16];
    uint32_t w = PL_FB_W * (uint32_t)scale, h = PL_FB_H * (uint32_t)scale, x, y, i, n = 0, zn = 0;
    uint32_t a = 1, b = 0;
    uint8_t ihdr[13] = { 0, 0, (uint8_t)(w >> 8), (uint8_t)w, 0, 0, (uint8_t)(h >> 8), (uint8_t)h, 8, 2, 0, 0, 0 };
    int shown = 0;
    FILE *f;

    if (scale < 1 || scale > 4) {
        printf("scale 1..4\n");
        return 1;
    }
    if (core_ready(0)) {
        // the frame the core shows: a published slot is complete and always 0x00RRGGBB
        for (unsigned attempt = 0; attempt < 3; attempt++) {
            uint32_t published = mrd(PL_FPGA_REGS_PA + N70C_FB_BASE);
            uint32_t addr = published & ~7u;
            uint32_t offset = addr - (PL_PRESENT_BASE + 0x20u);
            if (offset >= PL_PRESENT_SLOTS * PL_PRESENT_STRIDE || offset % PL_PRESENT_STRIDE)
                break;
            ddr_read(addr, px, sizeof px);
            if (published == mrd(PL_FPGA_REGS_PA + N70C_FB_BASE)) {
                shown = 1;
                break;
            }
        }
    }
    if (!shown) {
        printf("no frame shown yet\n");
        return 1;
    }
    for (y = 0; y < h; y++) {
        raw[n++] = 0;
        for (x = 0; x < w; x++) {
            uint32_t v = px[y / (uint32_t)scale * PL_FB_W + x / (uint32_t)scale];
            raw[n++] = (uint8_t)(v >> 16);
            raw[n++] = (uint8_t)(v >> 8);
            raw[n++] = (uint8_t)v;
        }
    }
    z[zn++] = 0x78;
    z[zn++] = 0x01;
    for (i = 0; i < n; i += 65535) {
        uint32_t m = n - i < 65535 ? n - i : 65535;
        z[zn++] = i + m >= n;
        z[zn++] = (uint8_t)m;
        z[zn++] = (uint8_t)(m >> 8);
        z[zn++] = (uint8_t)~m;
        z[zn++] = (uint8_t)(~m >> 8);
        memcpy(z + zn, raw + i, m);
        zn += m;
    }
    for (i = 0; i < n; i++) {
        a = (a + raw[i]) % 65521u;
        b = (b + a) % 65521u;
    }
    z[zn++] = (uint8_t)(b >> 8);
    z[zn++] = (uint8_t)b;
    z[zn++] = (uint8_t)(a >> 8);
    z[zn++] = (uint8_t)a;
    f = fopen(path, "wb");
    if (!f) {
        printf("%s: %s\n", path, strerror(errno));
        return 1;
    }
    fwrite("\x89PNG\r\n\x1a\n", 1, 8, f);
    png_chunk(f, "IHDR", ihdr, 13);
    png_chunk(f, "IDAT", z, zn);
    png_chunk(f, "IEND", NULL, 0);
    if (ferror(f) | (fclose(f) != 0)) {
        printf("%s: write failed\n", path);
        return 1;
    }
    printf("wrote %s (%ux%u)\n", path, w, h);
    return 0;
}
