// SPDX-License-Identifier: GPL-3.0-or-later
// n70ctl: loads and runs the N70 monitor on core 1, and debugs it. usage() has the commands.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "ctl.h"

static int usage(void)
{
    puts("n70ctl watch                    started by MiSTer_n70: runs the phone while the N70 core is loaded\n"
         "n70ctl boot | stop | autosave   its steps, as programs of their own\n"
         "n70ctl status | fpga            the monitor and core 1, the N70 core's registers\n"
         "n70ctl log [-f] [-n BYTES]      the monitor's log\n"
         "n70ctl cmd [NAME [ARG]]         a monitor command; without a name lists them\n"
         "n70ctl press KEY[:MS]...        0-9 * # up down left right ok lsk rsk menu send end c edit\n"
         "n70ctl power [MS]               hold the power key (1500 ms)\n"
         "n70ctl record FILE [S] | replay FILE\n"
         "n70ctl internet-setup           send the browser's settings message\n"
         "n70ctl shot [FILE.png] [SCALE]\n"
         "n70ctl peek PA [N] | poke PA V | fill PA LEN V | dump PA LEN FILE");
    return 1;
}

// names for n70ctl cmd (hps/common/n70_status.h)
static const struct { const char *name; uint32_t id; const char *use; } COMMANDS[] = {
    { "evlog", N70CMD_EVLOG, "1|0: routine event lines in the log" },
    { "stats", N70CMD_STATS, ": log the CPU speed limit's counters since the last call" },
    { "cpuspeed", N70CMD_CPUSPEED, "N|0: instructions per ms, follow OSD" },
};

#define NO_COMMAND      0xFFFFFFFFu

// a command's mailbox id from its name
static uint32_t cmd_id(const char *s)
{
    for (unsigned i = 0; i < sizeof COMMANDS / sizeof COMMANDS[0]; i++)
        if (!strcmp(s, COMMANDS[i].name))
            return COMMANDS[i].id;
    return NO_COMMAND;
}

static int list_commands(void)
{
    for (unsigned i = 0; i < sizeof COMMANDS / sizeof COMMANDS[0]; i++)
        printf("  %-9s %s\n", COMMANDS[i].name, COMMANDS[i].use);
    return 0;
}

static uint32_t num(const char *s) { return (uint32_t)strtoul(s, NULL, 0); }

static int cmd_mailbox(int argc, char **argv)
{
    uint32_t id, v[4] = {0}, res[4];

    if (argc == 1)
        return list_commands();
    id = cmd_id(argv[1]);
    if (id == NO_COMMAND) {
        printf("unknown command '%s'; n70ctl cmd lists them\n", argv[1]);
        return 1;
    }
    if (argc > 2)
        v[0] = num(argv[2]);
    return mon_send(id, v, res);
}

int main(int argc, char **argv)
{
    const char *c = argc > 1 ? argv[1] : "help";

    setvbuf(stdout, NULL, _IOLBF, 0);
    argc--;
    argv++;
    if (!strcmp(c, "boot"))
        return cmd_boot();
    if (!strcmp(c, "stop"))
        return cmd_stop();
    if (!strcmp(c, "watch"))
        return cmd_watch();
    if (!strcmp(c, "autosave"))
        return cmd_autosave();
    if (!strcmp(c, "status"))
        return cmd_status();
    if (!strcmp(c, "fpga"))
        return cmd_fpga();
    if (!strcmp(c, "log"))
        return cmd_log(argc, argv);
    if (!strcmp(c, "cmd"))
        return cmd_mailbox(argc, argv);
    if (!strcmp(c, "press") && argc > 1)
        return cmd_press(argc, argv);
    if (!strcmp(c, "power")) {
        catch_stop();
        return cmd_power(argc > 1 ? num(argv[1]) : 1500u);
    }
    if (!strcmp(c, "record") && argc > 1)
        return cmd_record(argv[1], argc > 2 ? num(argv[2]) : 0);
    if (!strcmp(c, "replay") && argc > 1)
        return cmd_replay(argv[1]);
    if (!strcmp(c, "internet-setup"))
        return cmd_internet_setup();
    if (!strcmp(c, "shot"))
        return cmd_shot(argc > 1 ? argv[1] : "/tmp/n70.png", argc > 2 ? num(argv[2]) : 2);
    if (!strcmp(c, "peek") && argc > 1)
        return cmd_peek(num(argv[1]), argc > 2 ? num(argv[2]) : 1);
    if (!strcmp(c, "poke") && argc > 2)
        return mwr(num(argv[1]) & ~3u, num(argv[2])) != 0;
    if (!strcmp(c, "fill") && argc > 3) {
        ddr_fill(num(argv[1]) & ~3u, num(argv[2]), num(argv[3]));
        return 0;
    }
    if (!strcmp(c, "dump") && argc > 3)
        return cmd_dump(num(argv[1]) & ~3u, num(argv[2]), argv[3]);
    return usage();
}
