// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's memory and the core's registers, through /dev/mem.
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include "ctl.h"

#define MB  0x100000u

// Physical memory, each megabyte mapped strongly ordered (O_SYNC) on first use and kept, since callers keep pointers
// into it. Aligned 32-bit accesses only. NULL: no map
static volatile uint8_t *map(uint32_t pa)
{
    static volatile uint8_t *mapped[4096];
    static int fd = -1;
    volatile uint8_t **m = &mapped[pa / MB];
    void *p;

    if (*m)
        return *m + pa % MB;
    if (fd < 0 && (fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC)) < 0) {
        perror("/dev/mem");
        return NULL;
    }
    p = mmap(NULL, MB, PROT_READ | PROT_WRITE, MAP_SHARED, fd, pa - pa % MB);
    if (p == MAP_FAILED) {
        fprintf(stderr, "mmap %08x: %s\n", pa, strerror(errno));
        return NULL;
    }
    *m = p;
    return *m + pa % MB;
}

volatile void *pa_ptr(uint32_t pa)
{
    volatile uint8_t *p = map(pa);

    if (!p)
        exit(2);
    return p;
}

// A failed map is not fatal here: with core 1 taken the caller must still reach the park path. It reads as all ones,
// which cpu1.c treats as unknown, never 0.
uint32_t mrd(uint32_t pa)
{
    volatile uint32_t *p = (volatile uint32_t *)map(pa);

    return p ? *p : 0xFFFFFFFFu;
}

int mwr(uint32_t pa, uint32_t v)                // 0: written
{
    volatile uint32_t *p = (volatile uint32_t *)map(pa);

    if (!p)
        return -1;
    *p = v;
    return 0;
}

// Copy bytes from or to DDR; pa on a word. 0: done
int ddr_read(uint32_t pa, void *buf, uint32_t len)
{
    uint8_t *b = buf;

    if (pa & 3u)
        return -1;
    for (uint32_t i = 0; i < len; i += 4) {
        volatile uint32_t *p = (volatile uint32_t *)map(pa + i);
        if (!p)
            return -1;
        uint32_t w = *p;
        memcpy(b + i, &w, len - i < 4 ? len - i : 4);
    }
    return 0;
}

int ddr_write(uint32_t pa, const void *buf, uint32_t len)
{
    const uint8_t *b = buf;

    if (pa & 3u)
        return -1;
    for (uint32_t i = 0; i < len; i += 4) {
        uint32_t w = 0;
        memcpy(&w, b + i, len - i < 4 ? len - i : 4);
        if (mwr(pa + i, w))
            return -1;
    }
    return 0;
}

void ddr_fill(uint32_t pa, uint32_t len, uint32_t v)
{
    for (uint32_t i = 0; i < len; i += 4)
        *(volatile uint32_t *)pa_ptr(pa + i) = v;
}

#define NAME_WAIT_MS    100         // Main empties CORENAME before it writes the name: an empty one is read again

int core_named(char *name, size_t n)            // gets the loaded core's name: is it ours?
{
    name[0] = 0;
    for (int i = 0; i < NAME_WAIT_MS && !name[0]; i++) {
        FILE *f = fopen("/tmp/CORENAME", "r");
        if (f) {
            if (!fgets(name, (int)n, f))
                name[0] = 0;
            fclose(f);
        }
        if (!name[0])
            usleep(1000);
    }
    name[strcspn(name, "\r\n")] = 0;
    return !strcmp(name, CORE);
}

uint32_t core_sideband(void)
{
    uint32_t status = mrd(PL_FPGAMGR_GPI);

    return (status & PL_N70_GPI_MASK) == PL_N70_GPI_READY ? status : 0;
}

// True when the core is ours, its bridge is out of reset and its sideband says it runs. CORENAME can lag
// the FPGA, so all three are checked; the sideband is read through the FPGA manager, never the bridge.
int core_ready(int verbose)
{
    char name[32];

    if (!core_named(name, sizeof name)) {
        if (verbose)
            printf("N70 core not loaded (now: '%s')\n", name);
        return 0;
    }
    if (mrd(PL_RSTMGR_BRGMODRST) & PL_BRGMODRST_RESET) {
        if (verbose)
            puts("HPS-to-FPGA bridges are in reset");
        return 0;
    }
    if (!core_sideband()) {
        if (verbose)
            puts("N70 core is resetting or lacks its connection signal");
        return 0;
    }
    return 1;
}
