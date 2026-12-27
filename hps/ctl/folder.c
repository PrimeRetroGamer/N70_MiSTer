// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's folder, games/N70: on a USB drive or on MiSTer's own SD card.
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "ctl.h"

enum {
    USB_DRIVES = 6,                     // MiSTer has them at /media/usb0 to usb5
    DRIVES_MS = 30000                   // after power-on: one can still appear
};

static int has_firmware(const char *folder)
{
    char path[96];
    int found = 0;

    snprintf(path, sizeof path, "%s/firmware", folder);
    DIR *d = opendir(path);
    for (struct dirent *e; d && !found && (e = readdir(d));)
        found = e->d_name[0] != '.';
    if (d)
        closedir(d);
    return found;
}

static int find_folder(char *folder, size_t n)     // 0: no firmware anywhere
{
    for (int i = 0; i < USB_DRIVES; i++) {
        snprintf(folder, n, "/media/usb%d/games/" CORE, i);
        if (has_firmware(folder))
            return 1;
    }
    snprintf(folder, n, "%s", GAMES);
    return has_firmware(folder);
}

// Goes to the folder that has the firmware, on a USB drive first, as MiSTer does for its other cores: the paths of the
// firmware and the memory card start there. Only before a start, so that the phone uses one folder until it stops.
void enter_folder(void)
{
    char folder[64];

    // at power-on MiSTer can load the core before the USB drive is there
    while (!find_folder(folder, sizeof folder) && mono_ms() < DRIVES_MS && !g_stop)
        usleep(500000);
    if (chdir(folder))
        say("%s: %s", folder, strerror(errno));
    else
        say("the phone's folder: %s", folder);
}
