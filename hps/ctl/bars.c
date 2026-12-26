// SPDX-License-Identifier: GPL-3.0-or-later
// What the phone's signal and battery bars show.
#include <dirent.h>
#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <unistd.h>
#include "ctl.h"

#define SIGNAL(dbm, percent)    ((dbm) << 8 | (percent))    // N70CMD_SIGNAL: minus dBm, percent

enum { DRAIN_SECONDS = 600, CHARGE_SECONDS = 30, FULL = 7 };    // a bar's time; all bars
enum { ARPHRD_ETHER = 1 };

static int port_value(const char *port, const char *entry)      // -1: none
{
    char path[PATH_MAX];
    int value = -1;

    snprintf(path, sizeof path, "/sys/class/net/%s/%s", port, entry);
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    if (fscanf(f, "%d", &value) != 1)
        value = -1;
    fclose(f);
    return value;
}

static int port_has(const char *port, const char *entry)
{
    char path[PATH_MAX];

    snprintf(path, sizeof path, "/sys/class/net/%s/%s", port, entry);
    return !access(path, F_OK);
}

// The MiSTer's link by its type, not its strength, which Wi-Fi drivers do not report usably: Ethernet 7 bars, Wi-Fi 6,
// no link 0 (the carrier name stays)
uint32_t link_signal(void)
{
    DIR *ports = opendir("/sys/class/net");
    struct dirent *e;
    uint32_t signal = 0;

    if (!ports)
        return 0;
    while ((e = readdir(ports))) {
        const char *port = e->d_name;
        if (port[0] == '.' || port_value(port, "carrier") != 1)
            continue;
        if (port_has(port, "phy80211") || port_has(port, "wireless")) {
            signal = SIGNAL(58, 86);
        } else if (port_has(port, "device") && port_value(port, "type") == ARPHRD_ETHER) {
            signal = SIGNAL(65, 100);
            break;
        }
    }
    closedir(ports);
    return signal;
}

// The bars for the menu's Battery setting: a fixed level (mode: bars missing), draining (N70BAT_SIMULATE) or charging
uint32_t battery_update(struct battery *b, unsigned mode, time_t now)
{
    if (mode > N70BAT_CHARGING)
        mode = 0;
    int charging = mode == N70BAT_CHARGING;
    if (b->mode != mode) {
        b->mode = mode;
        b->elapsed = 0;
        if (mode == N70BAT_SIMULATE)
            b->bars = FULL;
        else if (!charging)
            b->bars = FULL - mode;
    } else if (mode >= N70BAT_SIMULATE && b->sampled_at && now > b->sampled_at) {
        unsigned interval = charging ? CHARGE_SECONDS : DRAIN_SECONDS;
        b->elapsed += (unsigned)(now - b->sampled_at);
        unsigned steps = b->elapsed / interval, room = charging ? FULL - b->bars : b->bars;
        if (steps > room)
            steps = room;
        b->bars = charging ? b->bars + steps : b->bars - steps;
        b->elapsed %= interval;
    }
    b->sampled_at = now;

    uint32_t charger = N70CHARGER_UNPLUGGED;
    if (charging)
        charger = b->bars == FULL ? N70CHARGER_FULL : N70CHARGER_CHARGING;
    return charger << 8 | b->bars;
}
