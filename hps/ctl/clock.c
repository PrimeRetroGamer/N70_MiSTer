// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's clock (UTC: the phone adds its own time zone) is MiSTer's time plus the offset the phone last set, which
// clock.txt holds in seconds. While MiSTer has no time (no RTC board, no network) the phone gets 0 and asks the user;
// cmd_autosave passes on a time that arrives later.
#include <stdio.h>
#include <time.h>
#include "ctl.h"

// MiSTer's UTC, or 0 while it has none: without an RTC board Linux starts in 1970 until the network brings the time
uint32_t clock_now(void)
{
    time_t t = time(0);

    return t >= 1735689600 ? (uint32_t)t : 0u;      // from 2025
}

void clock_start(void)
{
    long offset = 0;

    replace_finish(F_CLOCK);
    FILE *f = fopen(F_CLOCK, "r");
    if (f) {
        if (fscanf(f, "%ld", &offset) != 1)
            offset = 0;
        fclose(f);
    }
    mwr(ST(clock_unix), clock_now());
    mwr(ST(clock_off), (uint32_t)offset);
}

int clock_save(void)                            // 0: saved, or the phone set no other time since its start
{
    int32_t offset = (int32_t)mrd(ST(clock_off));
    char text[16];

    if (!mrd(ST(clock_gen)))
        return 0;
    int n = snprintf(text, sizeof text, "%ld\n", (long)offset);
    if (save_file(F_CLOCK, text, (size_t)n)) {
        perror(F_CLOCK);
        return -1;
    }
    say("clock: offset %ld s saved", (long)offset);
    return 0;
}
