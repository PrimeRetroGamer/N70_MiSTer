// SPDX-License-Identifier: GPL-3.0-or-later
// Putting a new file in an old one's place. rename() over the old one would do, but the exFAT driver of MiSTer's Linux
// 5.15 then never gives back the old one's room: the card fills up with every save. So the old file steps aside to
// NAME.aside, and is deleted once the new one is on the card. After a power cut there, replace_finish puts it right.
// Names stay within 15 characters, so .aside takes the place of the ending: a longer one takes the driver another
// entry in the folder, and a power cut can then leave two files that share their data.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "ctl.h"

static const char *aside(const char *path)
{
    static char name[96];

    snprintf(name, sizeof name, "%.*s.aside", (int)strcspn(path, "."), path);
    return name;
}

static int on_card(const char *path)    // the names too, which the driver would keep in memory for a while. 0: done
{
    int fd = open(path, O_RDONLY), bad = fd < 0 || syncfs(fd);

    if (fd >= 0)
        close(fd);
    return bad;
}

int replace_file(const char *tmp, const char *path)     // tmp is whole and synced. 0: done, else try again
{
    const char *old = aside(path);

    if (replace_finish(path))
        return -1;
    rename(path, old);                  // a read-only one cannot: the new one goes over it, and only its room is lost
    if (on_card(tmp) || rename(tmp, path)) {
        int e = errno;

        rename(old, path);
        errno = e;
        return -1;
    }
    if (on_card(path))
        return -1;
    unlink(old);
    on_card(path);
    return 0;
}

// Before `path` is read. 0: done; -1: it may still stand aside, so its absence does not mean that there is none
int replace_finish(const char *path)
{
    const char *old = aside(path);

    if (!access(path, F_OK)) {
        unlink(old);
        return 0;
    }
    return errno != ENOENT || (rename(old, path) && errno != ENOENT) ? -1 : 0;
}
