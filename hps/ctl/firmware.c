// SPDX-License-Identifier: GPL-3.0-or-later
// The first start: bin/n70fw.py makes the phone's files from the user's two RM-84 package files, with a bar on the
// screen.
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <fnmatch.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>
#include "ctl.h"

#define FW_LOG          "/tmp/n70fw.log"
#define NOT_PREPARED    "Firmware not prepared.\nRestart phone to retry.\nLog: " FW_LOG

enum { FW_DONE = 0, FW_WRONG_FILES = 3 };       // n70fw.py's exit codes

// n70fw.py's steps as it logs them, where each starts and ends on the bar (thousandths) and its usual length on the
// MiSTer: the bar's share of each step follows its time
static const struct { const char *mark; uint32_t from, to, seconds; } STEPS[] = {
    { "> fpsx.py", 0, 600, 37 }, { "> xzip.py", 600, 770, 10 }, { "> mkpatch.py", 770, 1000, 14 },
};
#define N_STEPS         (sizeof STEPS / sizeof STEPS[0])

static int files_there(void)
{
    return !access(F_ROM, R_OK) && !access(F_APE, R_OK) && !access(F_PATCH, R_OK);
}

static int language_there(void)
{
    DIR *d = opendir(FW_DIR);
    int found = 0;

    for (struct dirent *e; d && !found && (e = readdir(d));)
        found = !fnmatch("RM84_51003301.V[0-9][0-9]", e->d_name, 0);
    if (d)
        closedir(d);
    return found;
}

static size_t running_step(void)                // the last one named in the log
{
    char log[4096];
    size_t step = 0;
    FILE *f = fopen(FW_LOG, "r");
    size_t n = f ? fread(log, 1, sizeof log - 1, f) : 0;

    if (f)
        fclose(f);
    log[n] = 0;
    for (size_t i = 1; i < N_STEPS; i++)
        if (strstr(log, STEPS[i].mark))
            step = i;
    return step;
}

// 90% of the step's share by its usual length, then ever slower towards its end: a slow step does not stop the bar
static uint32_t bar_at(size_t step, uint64_t ms)
{
    uint64_t span = STEPS[step].to - STEPS[step].from, len = STEPS[step].seconds * 1000u;

    return STEPS[step].from + (uint32_t)(ms < len ? span * 9u * ms / (10u * len) : span - span * len / (10u * ms));
}

static int run_tool(void)                       // n70fw.py's exit code, -1 if it was stopped or did not start
{
    size_t step = 0;
    uint32_t shown = 0;
    uint64_t from = mono_ms();
    pid_t child, ended;
    int st = 0;

    unlink(FW_LOG);         // the bar reads it at once: an earlier run's would show every step done
    child = fork();
    if (child == 0) {
        int fd = open(FW_LOG, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        signal(SIGTERM, SIG_DFL);
        if (g_stop)             // it came before this process could be ended by it
            _exit(1);
        prctl(PR_SET_PDEATHSIG, SIGTERM);
        if (fd >= 0) {
            dup2(fd, STDOUT_FILENO);
            dup2(fd, STDERR_FILENO);
        }
        execl("/usr/bin/python3", "python3", "-u", GAMES "/bin/n70fw.py", FW_DIR, (char *)NULL);
        _exit(127);
    }
    if (child < 0)
        return -1;
    while (!(ended = waitpid(child, &st, WNOHANG)) || (ended < 0 && errno == EINTR)) {
        if (g_stop) {
            kill(child, SIGTERM);
            waitpid(child, &st, 0);
            return -1;
        }
        size_t now = running_step();
        if (now > step) {
            step = now;
            from = mono_ms();
        }
        uint32_t at = bar_at(step, mono_ms() - from);
        if (at > shown)     // it never moves back
            shown = at;
        osd_progress(shown, 2000, "Preparing firmware...");
        usleep(200000);
    }
    return ended == child && WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}

const char *firmware_ready(void)
{
    enter_folder();
    if (files_there())
        return NULL;
    if (!language_there() || access(FW_DIR "/RM84_51003301.C0", R_OK))
        return "Firmware files missing.\nCopy the RM84 files to\ngames/N70/firmware";
    say("firmware: preparing the phone's files (log " FW_LOG ")");
    switch (run_tool()) {
    case FW_DONE:
        say("firmware: ready");
        osd_progress(1000, 2000, "Preparing firmware...");
        usleep(600000);     // for Main to show it full before the boot bar
        return NULL;
    case FW_WRONG_FILES:
        return "Wrong firmware.\nIt must be RM-84\nV 5.1003.3.0.1.";
    default:
        return NOT_PREPARED;
    }
}
