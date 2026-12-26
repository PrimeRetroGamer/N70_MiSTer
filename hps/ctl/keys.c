// SPDX-License-Identifier: GPL-3.0-or-later
// Key presses from a shell: sent, recorded and replayed.
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "ctl.h"

#define PRESS_MS    150u        // the phone scans its keys on a timer: long enough to be seen, then as long a gap

// the N70's key matrix (ekeyp's scan table): row * 4 + column
static const struct { const char *name; uint32_t bit; } KEYS[] = {
    { "up", 6 }, { "down", 7 }, { "left", 2 }, { "right", 3 }, { "ok", 4 }, { "lsk", 0 }, { "rsk", 1 },
    { "send", 5 }, { "end", 20 }, { "c", 26 }, { "menu", 27 }, { "edit", 25 }, { "multimedia", 22 },
    { "*", 17 }, { "#", 19 }, { "0", 24 }, { "1", 14 }, { "2", 9 }, { "3", 10 }, { "4", 23 }, { "5", 12 },
    { "6", 15 }, { "7", 8 }, { "8", 11 }, { "9", 16 },
};

static int keys_ready(void) { return core_ready(1); }

// Another core may load meanwhile, and an access to a bridge in reset hangs the MiSTer: each one looks first
static uint32_t keys_held(void)
{
    return core_ready(0) ? mrd(PL_FPGA_REGS_PA + N70C_KEYS) & 0x0FFFFFFFu : 0;
}

static void send_keys(uint32_t down)
{
    if (core_ready(0))
        mwr(PL_FPGA_REGS_PA + N70C_KEYS_SW, down);
}

static volatile sig_atomic_t g_key_stop;
static void key_stop(int sig) { (void)sig; g_key_stop = 1; }

// A stop signal must not leave a key down: it only ends the waiting. Not for watch, which has its own handler
void catch_stop(void)
{
    struct sigaction sa = { 0 };

    sa.sa_handler = key_stop;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);
}

static void wait_until(uint64_t ms)     // on mono_ms's clock, or a stop signal
{
    while (!g_key_stop) {
        uint64_t now = mono_ms();

        if (now >= ms)
            return;
        usleep(ms - now > 20u ? 10000u : 500u);
    }
}

static uint32_t key_bit(const char *name)
{
    for (size_t i = 0; i < sizeof KEYS / sizeof KEYS[0]; i++)
        if (!strcmp(KEYS[i].name, name))
            return 1u << KEYS[i].bit;
    return 0;
}

// press KEY[:MS]...
int cmd_press(int argc, char **argv)
{
    if (!keys_ready())
        return 1;
    catch_stop();
    for (int i = 1; i < argc && !g_key_stop; i++) {
        char name[16] = "";
        unsigned ms = PRESS_MS;

        sscanf(argv[i], "%15[^:]:%u", name, &ms);
        uint32_t bit = key_bit(name);
        if (!bit) {
            printf("unknown key %s\n", argv[i]);
            return 1;
        }
        send_keys(bit);
        wait_until(mono_ms() + ms);
        send_keys(0);
        wait_until(mono_ms() + PRESS_MS);
    }
    return g_key_stop;
}

// record FILE [SECONDS]: a line "ms keys" whenever the keys the phone sees change, until SECONDS or a stop signal
int cmd_record(const char *file, unsigned seconds)
{
    uint32_t last = ~0u, n = 0;

    if (!keys_ready())
        return 1;
    FILE *f = fopen(file, "w");
    if (!f) {
        perror(file);
        return 1;
    }
    catch_stop();
    printf("recording keys to %s%s\n", file, seconds ? "" : " (Ctrl-C to stop)");
    fflush(stdout);
    uint64_t t0 = mono_ms(), t = t0;
    for (; !g_key_stop && (!seconds || t - t0 < seconds * 1000ull); t = mono_ms()) {
        uint32_t keys = keys_held();

        if (keys != last) {
            fprintf(f, "%llu %07x\n", (unsigned long long)(t - t0), keys);
            last = keys;
            n++;
        }
        usleep(5000);
    }
    fprintf(f, "%llu end\n", (unsigned long long)(t - t0));
    if (fclose(f)) {
        perror(file);
        return 1;
    }
    printf("recorded %u changes in %.1f s\n", n, (double)(t - t0) / 1000.0);
    return 0;
}

// replay FILE: the same keys at the same times. The phone itself is not that exact: start from the same screen
int cmd_replay(const char *file)
{
    unsigned long long at;
    char line[64], word[16];
    uint32_t n = 0;

    if (!keys_ready())
        return 1;
    FILE *f = fopen(file, "r");
    if (!f) {
        perror(file);
        return 1;
    }
    catch_stop();
    uint64_t t0 = mono_ms();
    while (!g_key_stop && fgets(line, sizeof line, f)) {
        if (sscanf(line, "%llu %15s", &at, word) != 2)
            continue;
        wait_until(t0 + at);
        if (g_key_stop || !strcmp(word, "end"))
            break;
        send_keys((uint32_t)strtoul(word, NULL, 16));
        n++;
    }
    send_keys(0);
    fclose(f);
    printf("replayed %u changes in %.1f s%s\n", n, (double)(mono_ms() - t0) / 1000.0, g_key_stop ? " (stopped)" : "");
    return 0;
}
