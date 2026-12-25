// SPDX-License-Identifier: GPL-3.0-or-later
// n70ctl: loads and runs the N70 monitor on core 1, and debugs it, from a shell or over TCP. usage() has the commands.
#include <netinet/in.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "ctl.h"

#define DEFAULT_PORT    7070

static int usage(void)
{
    puts("n70ctl boot [options]           start the phone as the watcher does\n"
         "n70ctl start [MON.BIN] [options] only what the options name: --rom F --ape F --patch F --nand RAW --no-ape\n"
         "                                --no-fpga --no-save --card --no-card --card-dir DIR --no-sim\n"
         "                                --internet --no-internet --io-log N\n"
         "n70ctl stop                     park the monitor, save, give core 1 back to Linux\n"
         "n70ctl watch                    started by MiSTer_n70: runs the phone while the N70 core is loaded\n"
         "n70ctl autosave                 started with the phone: saves what it changes\n"
         "n70ctl status | cpu1 | fpga     the monitor, core 1, the N70 core's registers\n"
         "n70ctl log [-f] [-n BYTES]      the monitor's log\n"
         "n70ctl cmd [NAME [ARG...]]      a monitor command; without a name lists them\n"
         "n70ctl press KEY...             0-9 * # up down left right ok lsk rsk menu send end c edit\n"
         "n70ctl power [MS]               hold the power key (1500 ms)\n"
         "n70ctl record FILE [S] | replay FILE\n"
         "n70ctl card eject|insert|reinsert | cardsync\n"
         "n70ctl nandsave [FILE]          the phone's flash (default " F_NAND ")\n"
         "n70ctl internet-setup           send the browser's settings message\n"
         "n70ctl shot [FILE.png] [SCALE] | uart TEXT (\\r \\n)\n"
         "n70ctl peek PA [N] | poke PA V | fill PA LEN V | dump PA LEN FILE\n"
         "n70ctl serve [PORT] [--lan]     a command per line, answered by its output and \"ok\" or \"err CODE\".\n"
         "                                On 127.0.0.1; --lan opens it to the network without a password: anyone\n"
         "                                who can connect can write physical memory");
    return 1;
}

// names for n70ctl cmd (hps/common/n70_status.h)
static const struct { const char *name; uint32_t id; const char *use; } COMMANDS[] = {
    { "ping", N70CMD_PING, "V: answers V + 1" },
    { "evlog", N70CMD_EVLOG, "1|0: routine event lines in the log" },
    { "prof", N70CMD_PROF, "1-6|0: where core 1's time goes, every 5 s" },
    { "cpuspeed", N70CMD_CPUSPEED, "N|0|1: instructions per ms, follow OSD, log stats" },
    { "jaudio", N70CMD_JAUDIO, "0|1|2: next Java app follows OSD, accelerated, stock" },
    { "lcdprof", N70CMD_LCDPROF, "1|0: count LCD traffic, stop and log" },
    { "mmcprof", N70CMD_MMCPROF, "1|0: card measurements, stop and log" },
    { "iotop", N70CMD_IOTOP, ": most-read I/O registers since last call" },
    { "audkeep", N70CMD_AUDKEEP, "US|0: sound queued before the next buffer, log stats" },
    { "rdva", N70CMD_RDVA, "VA [N]: guest words at VA" },
    { "pokeva", N70CMD_POKEVA, "VA NEW OLD: write a guest word if it holds OLD" },
    { "watch", N70CMD_WATCH, "VA|0: log stores to 8 bytes at VA" },
    { "fnprobe", N70CMD_FNPROBE, "VA N [MODE] [R1+1]: count a function's callers" },
    { "svclog", N70CMD_SVCLOG, "N: log the next N executive calls" },
    { "imblog", N70CMD_IMBLOG, "N|0: log the next N I-cache invalidates" },
    { "swtrace", N70CMD_SWTRACE, "N: record the next N thread switches" },
    { "javaclock", N70CMD_JAVACLOCK, "0|1|2|3: fine Java clock off, on, status, or follow OSD" },
    { "ptaudit", N70CMD_PTAUDIT, "1|0: check watched page tables at every TLB flush" },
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

static int run(int argc, char **argv);

static int cmd_serve(int port, int lan)
{
    int s = socket(AF_INET, SOCK_STREAM, 0), one = 1, c;
    struct sockaddr_in a = { 0 };

    if (s < 0) {
        perror("serve");
        return 1;
    }
    signal(SIGCHLD, SIG_IGN);
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(lan ? INADDR_ANY : INADDR_LOOPBACK);
    if (bind(s, (struct sockaddr *)&a, sizeof a) || listen(s, 4)) {
        perror("serve");
        return 1;
    }
    printf("n70ctl serving on %s port %d\n", lan ? "all interfaces" : "127.0.0.1", port);
    fflush(stdout);
    for (;;) {
        c = accept(s, NULL, NULL);
        if (c < 0) {
            usleep(100000);         // out of descriptors or a dying connection: do not spin
            continue;
        }
        if (fork() == 0) {
            char line[512], *av[16];
            int ac;

            close(s);
            dup2(c, 0);
            dup2(c, 1);
            dup2(c, 2);
            close(c);
            setvbuf(stdout, NULL, _IOLBF, 0);
            signal(SIGPIPE, SIG_DFL);
            printf("n70ctl ready\n");
            while (fgets(line, sizeof line, stdin)) {
                ac = 0;
                for (char *t = strtok(line, " \t\r\n"); t && ac < 15; t = strtok(NULL, " \t\r\n"))
                    av[ac++] = t;
                av[ac] = NULL;
                if (!ac)
                    continue;
                if (!strcmp(av[0], "quit"))
                    break;
                int rc = run(ac, av);
                printf(rc ? "err %d\n" : "ok\n", rc);
                fflush(stdout);
            }
            _exit(0);
        }
        close(c);
    }
}

static uint32_t num(const char *s) { return (uint32_t)strtoul(s, NULL, 0); }

static int cmd_mailbox(int argc, char **argv)
{
    uint32_t v[4] = {0}, id;

    if (argc == 1)
        return list_commands();
    id = cmd_id(argv[1]);
    if (id == NO_COMMAND) {
        printf("unknown command '%s'; n70ctl cmd lists them\n", argv[1]);
        return 1;
    }
    for (int k = 0; k < 4 && k + 2 < argc; k++)
        v[k] = num(argv[k + 2]);
    return mon_ask(id, v);
}

static int card(int argc, char **argv)
{
    static const struct { const char *name; uint32_t command; } how[] = {
        { "eject", N70CARD_EJECT }, { "insert", N70CARD_INSERT }, { "reinsert", N70CARD_REINSERT },
    };

    for (size_t i = 0; argc == 2 && i < sizeof how / sizeof how[0]; i++)
        if (!strcmp(argv[1], how[i].name))
            return cmd_card(how[i].command);
    return usage();
}

static int save_flash(const char *file)
{
    if (nand_export(file) < 0)
        return 1;
    printf("saved %s\n", file);
    return 0;
}

static int serve(int argc, char **argv)
{
    int port = DEFAULT_PORT, lan = 0;

    for (int i = 1; i < argc; i++)
        if (!strcmp(argv[i], "--lan"))
            lan = 1;
        else
            port = (int)num(argv[i]);
    return cmd_serve(port, lan);
}

static int run(int argc, char **argv)
{
    const char *c = argc ? argv[0] : "help";

    if (!strcmp(c, "start") || !strcmp(c, "boot"))
        return cmd_start(argc, argv);
    if (!strcmp(c, "stop"))
        return cmd_stop();
    if (!strcmp(c, "watch"))
        return cmd_watch();
    if (!strcmp(c, "autosave"))
        return cmd_autosave();
    if (!strcmp(c, "status"))
        return cmd_status();
    if (!strcmp(c, "cpu1"))
        return puts(cpu1_state()) < 0;
    if (!strcmp(c, "fpga"))
        return cmd_fpga();
    if (!strcmp(c, "log"))
        return cmd_log(argc, argv);
    if (!strcmp(c, "cmd"))
        return cmd_mailbox(argc, argv);
    if (!strcmp(c, "press") && argc > 1)
        return cmd_press(argc, argv);
    if (!strcmp(c, "power"))
        return cmd_power(argc > 1 ? num(argv[1]) : 1500u);
    if (!strcmp(c, "record") && argc > 1)
        return cmd_record(argv[1], argc > 2 ? (int)num(argv[2]) : 0);
    if (!strcmp(c, "replay") && argc > 1)
        return cmd_replay(argv[1]);
    if (!strcmp(c, "card"))
        return card(argc, argv);
    if (!strcmp(c, "cardsync"))
        return cmd_card(N70CARD_SYNC);
    if (!strcmp(c, "nandsave"))
        return save_flash(argc > 1 ? argv[1] : F_NAND);
    if (!strcmp(c, "internet-setup"))
        return cmd_internet_setup();
    if (!strcmp(c, "shot"))
        return cmd_shot(argc > 1 ? argv[1] : "/tmp/n70.png", argc > 2 ? (int)num(argv[2]) : 2);
    if (!strcmp(c, "uart") && argc > 1)
        return cmd_uart(argc, argv);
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
    if (!strcmp(c, "serve"))
        return serve(argc, argv);
    return usage();
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    return run(argc - 1, argv + 1);
}
