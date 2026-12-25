// SPDX-License-Identifier: GPL-3.0-or-later
// Key presses: sent, recorded and replayed.
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "ctl.h"

// the N70's key matrix (ekeyp's scan table): bit row * 4 + col
static const struct { const char *name; int row, col; } g_keyrc[] = {
    { "lsk", 0, 0 }, { "rsk", 0, 1 }, { "left", 0, 2 }, { "right", 0, 3 },
    { "ok", 1, 0 }, { "send", 1, 1 }, { "up", 1, 2 }, { "down", 1, 3 },
    { "7", 2, 0 }, { "2", 2, 1 }, { "3", 2, 2 }, { "8", 2, 3 },
    { "5", 3, 0 }, { "1", 3, 2 }, { "6", 3, 3 },
    { "9", 4, 0 }, { "*", 4, 1 }, { "#", 4, 3 },
    { "end", 5, 0 }, { "4", 5, 3 },
    { "0", 6, 0 }, { "edit", 6, 1 }, { "c", 6, 2 }, { "menu", 6, 3 },
};

static uint32_t key_bit(const char *name)
{
    size_t i;

    for (i = 0; i < sizeof g_keyrc / sizeof g_keyrc[0]; i++)
        if (!strcmp(g_keyrc[i].name, name))
            return 1u << (g_keyrc[i].row * 4 + g_keyrc[i].col);
    return 0;
}

static int send_keys(uint32_t down)
{
    return mon_cmd(N70CMD_KEYS, down);
}

int cmd_press(int argc, char **argv)
{
    int i;

    for (i = 1; i < argc; i++) {
        uint32_t b = key_bit(argv[i]);
        if (!b) {
            printf("unknown key %s\n", argv[i]);
            return 1;
        }
        // ekeyp scans on a timer while a key is down: hold it long enough to be seen, then a gap
        if (send_keys(b))
            return 1;
        usleep(150000);
        if (send_keys(0))
            return 1;
        usleep(150000);
    }
    printf("pressed %d key%s\n", argc - 1, argc == 2 ? "" : "s");
    return 0;
}

// Key recording for repeatable test runs (N70 core): 'record FILE [SECONDS]' samples the keys the phone sees
// (N70C_KEYS: pads, keyboards and n70ctl together) every 5 ms and writes "ms mask" whenever they change, until
// SECONDS or Ctrl-C / kill. 'replay FILE' puts the same masks into N70C_KEYS_SW (ORed with the pads) at the same
// times from its start, then releases them. Timing is Linux's (~1 ms); the phone is not deterministic, so replay
// from the same screen with unhurried inputs.
static volatile sig_atomic_t g_rec_stop;
static void rec_stop(int sig) { (void)sig; g_rec_stop = 1; }

int cmd_record(const char *file, int seconds)
{
    FILE *f;
    uint64_t t0, t;
    uint32_t last = 0xFFFFFFFFu, k, n = 0;

    if (mrd(PL_FPGA_REGS_PA) != N70C_MAGIC) {
        printf("record: needs the N70 core\n");
        return 1;
    }
    f = fopen(file, "w");
    if (!f) {
        printf("record: cannot write %s\n", file);
        return 1;
    }
    signal(SIGINT, rec_stop);
    signal(SIGTERM, rec_stop);
    t0 = mono_ms();
    printf("recording keys to %s%s\n", file, seconds > 0 ? "" : " (Ctrl-C to stop)");
    fflush(stdout);
    for (t = t0; !g_rec_stop && (seconds <= 0 || t - t0 < (uint64_t)seconds * 1000u); t = mono_ms()) {
        k = mrd(PL_FPGA_REGS_PA + N70C_KEYS) & 0x0FFFFFFFu;
        if (k != last) {
            fprintf(f, "%llu %07x\n", (unsigned long long)(t - t0), k);
            fflush(f);
            last = k;
            n++;
        }
        usleep(5000);
    }
    fprintf(f, "%llu end\n", (unsigned long long)(mono_ms() - t0));
    fclose(f);
    printf("recorded %u changes in %.1f s\n", n, (double)(mono_ms() - t0) / 1000.0);
    return 0;
}

int cmd_replay(const char *file)
{
    FILE *f;
    char line[64], word[16];
    unsigned long long at;
    uint64_t t0;
    uint32_t n = 0;

    if (mrd(PL_FPGA_REGS_PA) != N70C_MAGIC) {
        printf("replay: needs the N70 core\n");
        return 1;
    }
    f = fopen(file, "r");
    if (!f) {
        printf("replay: cannot read %s\n", file);
        return 1;
    }
    signal(SIGINT, rec_stop);
    signal(SIGTERM, rec_stop);
    t0 = mono_ms();
    while (!g_rec_stop && fgets(line, sizeof line, f)) {
        if (sscanf(line, "%llu %15s", &at, word) != 2)
            continue;
        while (!g_rec_stop && mono_ms() - t0 < at) {
            uint64_t left = at - (mono_ms() - t0);
            usleep(left > 20u ? 10000u : 500u);
        }
        if (!strcmp(word, "end"))
            break;
        mwr(PL_FPGA_REGS_PA + N70C_KEYS_SW, (uint32_t)strtoul(word, 0, 16));
        n++;
    }
    mwr(PL_FPGA_REGS_PA + N70C_KEYS_SW, 0);
    fclose(f);
    printf("replayed %u changes in %.1f s%s\n", n, (double)(mono_ms() - t0) / 1000.0, g_rec_stop ? " (stopped)" : "");
    return 0;
}
