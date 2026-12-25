// SPDX-License-Identifier: GPL-3.0-or-later
// The log, the messages and the loading bar on the screen.
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "ctl.h"

uint64_t mono_ms(void)
{
    struct timespec t;

    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u;
}

void say(const char *fmt, ...)
{
    uint64_t t = mono_ms();
    va_list ap;

    printf("[%5u.%03u] ", (unsigned)(t / 1000u), (unsigned)(t % 1000u));
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
    fflush(stdout);
}

// a small file, whole or not at all
void put_file(const char *path, const char *text)
{
    char tmp[96];

    snprintf(tmp, sizeof tmp, "%s.%d.tmp", path, (int)getpid());
    FILE *f = fopen(tmp, "w");
    if (!f)
        return;
    fputs(text, f);
    if (fclose(f) || rename(tmp, path))
        unlink(tmp);
}

// kind: "info <ms>" (a message box), "note <ms>" (small, in the corner) or "progress <done> <total> <ms>"
void osd(const char *kind, const char *text)
{
    char b[256];

    snprintf(b, sizeof b, "%s\n%s", kind, text);
    put_file(F_INFO, b);
}

void osd_progress(uint32_t permille, int ms, const char *text)      // text at most 27 characters
{
    char head[64];

    snprintf(head, sizeof head, "progress %u 1000 %d", permille, ms);
    osd(head, text);
}

// MiSTer_n70 shows each message for its own time only. While a step writes nothing (clearing RAM, starting the card
// service, handing over core 1), writes the bar again so it stays up.
void osd_keep(void)
{
    struct stat sb;
    struct timespec now;
    char buf[256];

    if (stat(F_INFO, &sb))
        return;
    clock_gettime(CLOCK_REALTIME, &now);
    if ((now.tv_sec - sb.st_mtim.tv_sec) * 1000 + (now.tv_nsec - sb.st_mtim.tv_nsec) / 1000000 < 1000)
        return;
    FILE *f = fopen(F_INFO, "r");
    if (!f)
        return;
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = 0;
    if (!strncmp(buf, "progress ", 9))
        put_file(F_INFO, buf);
}

// The loading bar. Bytes put in DDR fill it to BOOT_LOADED per mille; the watcher moves it on by the usual time
// until the phone's first frame.
#define BOOT_TEXT       "Loading Symbian..."
#define BOOT_LOADED     900u
#define BOOT_FRAME_MS   8000u       // usual time from loaded to the first frame
static uint64_t g_prog_done, g_prog_total;
static uint64_t g_prog_ms;          // when the bar last moved

void prog_start(uint64_t bytes)
{
    g_prog_done = 0;
    g_prog_total = bytes;
    osd_progress(0, 2000, BOOT_TEXT);
}

void prog_add(uint32_t bytes)
{
    uint64_t now = mono_ms();

    if (!g_prog_total)
        return;
    g_prog_done += bytes;
    if (now - g_prog_ms < 200u)
        return;
    g_prog_ms = now;
    osd_progress((uint32_t)(g_prog_done * BOOT_LOADED / g_prog_total), 2000, BOOT_TEXT);
}

void prog_frame(uint64_t ms)
{
    uint64_t part = ms * (1000u - BOOT_LOADED) / BOOT_FRAME_MS;

    osd_progress(BOOT_LOADED + (uint32_t)(part < 1000u - BOOT_LOADED ? part : 990u - BOOT_LOADED), 1000,
                 BOOT_TEXT);
}
