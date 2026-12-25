// SPDX-License-Identifier: GPL-3.0-or-later
// Starts the memory card's worker (card.c) as a process of its own, and passes it the user's commands.
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/wait.h>
#include <unistd.h>
#include "card.h"
#include "ctl.h"

#define F_COMMAND_LOCK  "/tmp/n70-card-control.lock"

static volatile struct n70card_io *card_io(void) { return pa_ptr(PL_MMC_IO); }

static int core_there(void) { return core_sideband() != 0; }

void card_notice(const char *text) { osd("note 6000", text); }

static int worker_lock(void)            // -1: the last worker still writes back
{
    int lock = open(F_CARD_LOCK, O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);

    if (lock < 0)
        return -1;
    for (int i = 0; i < 200; i++) {
        if (!flock(lock, LOCK_EX | LOCK_NB))
            return lock;
        usleep(10000);
    }
    close(lock);
    return -1;
}

static int serve_card(const char *dir, int fpga)        // in the worker's process; its exit code
{
    int log = open(F_CARD_LOG, O_WRONLY | O_APPEND | O_CREAT | O_NOFOLLOW, 0644);
    int null = open("/dev/null", O_RDONLY);

    setsid();
    if (log < 0 || null < 0)
        return 1;
    dup2(log, STDOUT_FILENO);
    dup2(log, STDERR_FILENO);
    dup2(null, STDIN_FILENO);
    close(log);
    close(null);
    return card_worker(dir, card_io(), pa_ptr(PL_MMC_BASE), pa_ptr(PL_STATUS_BASE), fpga ? core_there : NULL,
                       fpga ? card_notice : NULL);
}

int start_card_worker(const char *dir, int fpga)        // 0: it has the card ready
{
    volatile struct n70card_io *io = card_io();
    int lock = worker_lock();

    if (lock < 0)
        return -1;
    ddr_fill(PL_MMC_IO, sizeof *io, 0);
    fflush(NULL);
    pid_t child = fork();
    if (child == 0)
        _exit(serve_card(dir, fpga));   // the lock stays with it
    close(lock);
    if (child < 0)
        return -1;
    for (int i = 0; i < 1200; i++) {
        if (io->ready == N70CARD_MAGIC)
            return 0;
        if (waitpid(child, NULL, WNOHANG) == child)
            return -1;
        usleep(10000);
    }
    io->stop = 1;
    return -1;
}

// Passes the command to the worker and waits for its result, an errno value
static int ask_worker(uint32_t command)
{
    volatile struct n70card_io *io = card_io();
    uint32_t control = io->control + 1u;

    io->command = command;
    __sync_synchronize();
    io->control = control;
    for (int i = 0; i < 6000 && mrd(ST(state)) == N70ST_STATE_RUN; i++) {
        if (io->control_ack == control) {
            __sync_synchronize();
            return (int)io->control_error;
        }
        usleep(10000);
    }
    return ETIMEDOUT;
}

int cmd_card(uint32_t command)
{
    volatile struct n70card_io *io = card_io();
    int error;

    if (!(mrd(ST(boot_opts)) & N70BOOT_CARD_HOST) || !mon_live() || io->ready != N70CARD_MAGIC) {
        puts("card: no running folder-backed card service");
        return CARD_NONE;
    }
    int lock = open(F_COMMAND_LOCK, O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock < 0)
        return CARD_FAILED;
    if (flock(lock, LOCK_EX | LOCK_NB) || io->control != io->control_ack) {
        close(lock);
        puts("card: another command is running");
        return CARD_BUSY;
    }
    error = ask_worker(command);
    close(lock);
    if (error) {
        fprintf(stderr, "card: %s (details in " F_CARD_LOG ")\n", strerror(error));
        return CARD_FAILED;
    }
    printf("card: %s\n", mrd(ST(mmc_sectors)) ? "inserted" : "ejected");
    return CARD_OK;
}
