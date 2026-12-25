// SPDX-License-Identifier: GPL-3.0-or-later
// The watcher that MiSTer_n70 starts with the core: runs the phone while the core is loaded, follows the OSD, and tells
// the user what went wrong.
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "ctl.h"

#define UNSAVED_NOTE    "Save failed.\nPhone stopped to keep data.\nRestart phone to retry."

static volatile sig_atomic_t g_stop;    // MiSTer_n70 loads another core

static struct {
    int lock;
    struct timespec booted;     // the CORENAME stamp the phone was started for; 0: no phone
    int seen_core;              // a pass has seen which core is loaded
    int unsaved;                // the phone stopped, and its changes are only in DDR
    const char *fault;          // shown again every few seconds until the next start
    uint64_t next_fault;
    uint64_t started;           // when the phone was started, for the loading bar
    uint64_t next_signal, next_battery;
    struct battery battery;
} g_w = { .battery = { .bars = 7 } };

static void on_term(int sig)
{
    (void)sig;
    g_stop = 1;
}

static void busy(int on)                // while booting or saving: n70_leave waits longer
{
    if (on)
        put_file(F_BUSY, "");
    else
        unlink(F_BUSY);
}

// Runs 'n70ctl <arg>' and waits for it. bar: holds its loading bar up meanwhile. Its exit code, -1 if it has none
static int run_self(const char *arg, int bar)
{
    pid_t child = fork(), ended;
    int st = 0;

    if (child == 0) {
        execl("/proc/self/exe", "n70ctl", arg, (char *)NULL);
        _exit(127);
    }
    if (child < 0)
        return -1;
    while (!(ended = waitpid(child, &st, WNOHANG)) || (ended < 0 && errno == EINTR)) {
        if (bar)
            osd_keep();
        usleep(50000);
    }
    return ended == child && WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}

static void set_fault(const char *text, uint32_t wait_ms)
{
    g_w.fault = text;
    g_w.next_fault = mono_ms() + wait_ms;
}

static void bars_again(void)            // a new phone: it is told the signal and battery at once
{
    g_w.next_signal = g_w.next_battery = 0;
    g_w.battery.sampled_at = 0;
}

// the core shows the last frame left in DDR until the phone draws: black instead
static void blank_frames(void)
{
    ddr_fill(PL_FB_BASE, PL_FB_SIZE, 0);
    ddr_fill(PL_PRESENT_BASE, PL_FB_SIZE, 0);
    ddr_fill(PL_PRESENT_BASE + PL_PRESENT_STRIDE, PL_FB_SIZE, 0);
}

static int core_exit_parked(void)       // the monitor parked because the FPGA was reset
{
    return mrd(ST(state)) == N70ST_STATE_PARKED && mrd(ST(park_reason)) == N70ST_PARK_CORE_EXIT;
}

// Core 1 back to Linux without saving: another core owns the FPGA, and maybe the DDR, now
static void release(void)
{
    if (core_exit_parked())
        say("watch: monitor parked on FPGA reset");
    int rc = cpu1_recover();
    say("watch: core 1 back to Linux: %s (%s)", cpu1_state(), cpu1_error(rc));
}

// Stops and saves the phone, if it runs. 0: another may start. Else its save failed: it stays stopped with the changes
// in DDR rather than being booted over, and Restart phone tries again
static int stop_phone(void)
{
    if (!g_w.unsaved && cpu1_with_linux())
        return 0;
    busy(1);
    int rc = run_self("stop", 0);
    busy(0);
    g_w.unsaved = rc == STOP_UNSAVED || rc < 0;     // below 0: it did not run to its end
    if (rc == STOP_LOST) {
        say("watch: the monitor hangs: the changes since the last save are lost");
        osd("info 8000", "Last changes not saved.\nLog: " F_LOG);
    }
    if (!g_w.unsaved)
        return 0;
    say("watch: the last save failed: the phone stays stopped, not restarted over its data");
    set_fault(UNSAVED_NOTE, 0);
    return -1;
}

static const char *boot(void)           // NULL, or the message to show
{
    const char *fault = firmware_ready();

    if (fault) {
        say("watch: the phone's files are not ready: not started");
        return fault;
    }
    say("watch: starting the phone");
    int rc = run_self("boot", 1);
    say("watch: start %s (%d)", rc ? "failed" : "done", rc);
    g_w.started = mono_ms();
    if (rc == START_NO_SAVES)
        return "Can't read the saves.\nCheck the SD card, then\nchoose Restart phone.";
    return rc ? "Phone didn't start.\nRestart phone to retry.\nLog: " F_LOG : NULL;
}

static void start_phone(void)
{
    busy(1);                            // n70_leave waits for a boot to finish
    set_fault(boot(), 0);
    busy(0);
    bars_again();
}

// After a fault: the status and the monitor's log, which the next start overwrites, in F_FAULT
static void keep_fault_log(void)
{
    fflush(NULL);
    pid_t child = fork();
    if (child == 0) {
        int fd = open(F_FAULT, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd < 0 || dup2(fd, STDOUT_FILENO) < 0)
            _exit(1);
        cmd_status();
        cmd_log(0, NULL);
        _exit(fflush(stdout) != 0);
    }
    if (child > 0)
        waitpid(child, NULL, 0);
}

// The phone's own switch-off, by its power key, so it closes its files itself. 0: not done within OFF_WAIT_MS, or it
// can't be asked: the caller stops it as it is
#define OFF_HOLD_MS     1500u       // the phone takes a key held past its first repeat, 600 ms, as the long press
#define OFF_WAIT_MS     30000u
static int phone_switch_off(void)
{
    uint64_t from = mono_ms();

    if (mrd(ST(state)) != N70ST_STATE_RUN || mrd(ST(fatal)) || (core_sideband() & PL_N70_GPI_BOOT_HOLD))
        return 0;                   // stopped, or not started far enough to have a screen yet
    if (!mrd(ST(restart_req)) && cmd_power(OFF_HOLD_MS))
        return 0;
    do {
        if (mrd(ST(restart_req)))
            return 1;
        usleep(100000);
    } while (!g_stop && core_ready(0) && mrd(ST(state)) == N70ST_STATE_RUN && mono_ms() - from < OFF_WAIT_MS);
    return 0;
}

// The card worker outlives the phone while it writes the phone's changes back to the memcard folder
static void wait_for_card(void)
{
    int lock = open(F_CARD_LOCK, O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);

    if (lock < 0)
        return;
    if (flock(lock, LOCK_EX | LOCK_NB)) {
        osd("info 600000", "Saving the\nmemory card...");
        while (!g_stop && flock(lock, LOCK_EX | LOCK_NB))
            usleep(100000);
    }
    close(lock);
}

// "Shutdown and exit": the phone off, everything written, then MiSTer's menu
static void shut_down(void)
{
    static const char load[] = "load_core menu.rbf\n";

    osd("info 60000", "Shutting down...");
    if (mrd(ST(state)) == N70ST_STATE_RUN)
        say(phone_switch_off() ? "watch: the phone has switched itself off" :
                                 "watch: the phone did not switch itself off");
    if (g_stop || stop_phone())
        return;
    wait_for_card();
    sync();
    if (g_stop)
        return;
    say("watch: all saved: to the MiSTer menu");
    int fd = open("/dev/MiSTer_cmd", O_WRONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0 || write(fd, load, sizeof load - 1) != (ssize_t)sizeof load - 1)
        say("watch: /dev/MiSTer_cmd: %s", strerror(errno));
    if (fd >= 0)
        close(fd);
    set_fault("Phone is off.\nChoose Restart phone.", 10000);       // for when Main doesn't load it
}

// In a process of its own: the worker can take long over a large file, and the watcher must follow the core
static void reinsert_card(void)
{
    fflush(NULL);
    pid_t child = fork();

    if (child < 0)
        say("watch: card reinsert: %s", strerror(errno));
    if (child)
        return;
    close(g_w.lock);                    // n70_leave waits for it to go
    int rc = cmd_card(N70CARD_REINSERT);        // the worker says on the OSD how it went
    if (rc == CARD_NONE)
        card_notice("No memory card.\nRestart phone to retry.");
    else if (rc == CARD_BUSY)
        card_notice("Card busy.\nTry again when idle.");
    say(rc ? "watch: card reinsert failed; see " F_CARD_LOG : "watch: card reinserted");
    _exit(rc);
}

static void restart_phone(void)
{
    if (stop_phone())
        return;
    blank_frames();
    start_phone();
}

// The core holds a menu request until it is cleared here. 1: one was served
static int menu_request(uint32_t sideband)
{
    unsigned chosen = PL_N70_GPI_MENU(sideband);

    if (!chosen || !core_ready(0))
        return 0;
    if (chosen == N70_MENU_SHUTDOWN) {
        mwr(PL_FPGA_REGS_PA + N70C_OPTS, N70C_OPT_SHUTDOWN);
        say("watch: OSD: shutdown and exit");
        shut_down();
    } else if (chosen == N70_MENU_RESTART) {
        mwr(PL_FPGA_REGS_PA + N70C_OPTS, N70C_OPT_RESTART);
        say("watch: OSD: restart the phone");
        restart_phone();
    } else if (chosen == N70_MENU_REINSERT) {
        mwr(PL_FPGA_REGS_PA + N70C_OPTS, N70C_OPT_REINSERT);
        say("watch: OSD: reinsert the memory card");
        reinsert_card();
    }
    return 1;
}

// The loading bar until the first frame, and the faults
static void show_state(uint32_t sideband)
{
    if (!g_w.fault && core_ready(0)) {
        if (mrd(ST(fatal))) {
            say("watch: emulation fault: the phone has stopped (" F_FAULT ")");
            keep_fault_log();
            set_fault(sideband & PL_N70_GPI_BOOT_HOLD ?
                      "Phone didn't start.\nRestart phone to retry.\nLog: " F_FAULT :
                      "Emulation fault.\nChoose Restart phone.\nLog: " F_FAULT, 0);
        } else if (sideband & PL_N70_GPI_BOOT_HOLD) {
            prog_frame(mono_ms() - g_w.started);
        }
    }
    if (g_w.fault && mono_ms() >= g_w.next_fault) {
        osd("info 4000", g_w.fault);
        g_w.next_fault = mono_ms() + 3000u;
    }
}

static void update_bars(void)
{
    uint64_t now = mono_ms();
    uint32_t opts = mrd(ST(boot_opts));

    if ((opts & N70BOOT_BATTERY_MENU) && now >= g_w.next_battery) {
        g_w.next_battery = now + 1000u;
        // sent every time: the monitor ignores repeats, and a phone booted without this watcher starts from its own
        // defaults
        mon_cmd(N70CMD_BATTERY, battery_update(&g_w.battery, mrd(ST(battery_menu)), (time_t)(now / 1000u)));
    }
    if ((opts & (N70BOOT_HOST_SIGNAL | N70BOOT_NO_SIM)) == N70BOOT_HOST_SIGNAL && now >= g_w.next_signal) {
        g_w.next_signal = now + 4000u;
        mon_cmd(N70CMD_SIGNAL, link_signal());
    }
}

// The same core as in the last pass
static void follow_phone(void)
{
    uint32_t sideband = core_sideband();        // no bridge access, which could hang while Main changes the FPGA

    show_state(sideband);
    if (menu_request(sideband))
        return;
    if (mrd(ST(state)) != N70ST_STATE_RUN) {
        g_w.battery.sampled_at = 0;
    } else if (mrd(ST(restart_req)) && core_ready(0)) {     // set once its writes are complete
        say("watch: the phone shut down: restarting it");
        restart_phone();
    } else if (mrd(ST(fatal))) {
        g_w.battery.sampled_at = 0;
    } else {
        update_bars();
    }
}

// The N70 core was loaded, perhaps over itself. A phone that still runs with it is kept: Main may write CORENAME again
// without a load
static void new_core(const struct timespec *stamp)
{
    uint32_t state = mrd(ST(state));
    int first = !g_w.seen_core;

    g_w.booted = *stamp;
    g_w.seen_core = 1;
    bars_again();
    if (mrd(ST(fpga)) && (state == N70ST_STATE_RUN || state == N70ST_STATE_BOOT) && !cpu1_with_linux()) {
        if (first)
            say("watch: N70 core with a running phone: kept");
        return;
    }
    mwr(PL_FPGA_REGS_PA + N70C_OPTS, N70C_OPT_RESTART | N70C_OPT_REINSERT | N70C_OPT_SHUTDOWN);
    blank_frames();
    if (g_w.unsaved || !cpu1_with_linux())
        say("watch: N70 core loaded again: stopping the running phone");
    if (stop_phone())
        return;
    say("watch: N70 core loaded");
    start_phone();
}

static void no_phone(void)
{
    g_w.booted = (struct timespec){0, 0};
    g_w.battery.sampled_at = 0;
}

static void follow_core(void)
{
    char name[32];
    struct stat sb;

    // The monitor can park while Main still says N70: core 1 goes back as soon as it has seen the FPGA reset
    if (g_w.booted.tv_sec && core_exit_parked() && !cpu1_with_linux()) {
        release();
        no_phone();
    }
    if (stat("/tmp/CORENAME", &sb))
        return;
    if (!core_named(name, sizeof name)) {
        // Once, when the phone loses its core: whatever takes core 1 afterwards is left alone
        if (g_w.booted.tv_sec && !cpu1_with_linux()) {
            say("watch: core now '%s'", name);
            release();
        }
        g_w.seen_core = 1;
        no_phone();
    } else if (g_w.booted.tv_sec == sb.st_mtim.tv_sec && g_w.booted.tv_nsec == sb.st_mtim.tv_nsec) {
        follow_phone();
    } else if (core_ready(0)) {         // Main writes CORENAME several times in a load: wait for the core itself
        new_core(&sb.st_mtim);
    }
}

// Main loads another core (n70_leave): the last save while the FPGA and DDR are still ours, then core 1 back to Linux.
// F_FINAL has the result for Main to warn about
static void final_save(void)
{
    const char *result = "none\n";

    busy(1);
    if (g_w.unsaved || !cpu1_with_linux()) {
        result = "skipped\n";           // the core is already going: its DDR may not be ours to save from
        if (core_ready(0) && !core_exit_parked()) {
            int rc = run_self("stop", 0);
            int saved = !rc || rc == STOP_CARD_KEPT || rc == STOP_NO_CPU1;
            result = rc == STOP_UNSAVED ? "failed\n" : saved ? "saved\n" : "skipped\n";
        }
        if (!cpu1_with_linux())
            release();
    }
    put_file(F_FINAL, result);
    busy(0);
}

int cmd_watch(void)
{
    struct sigaction sa = {0};
    char pid[16];

    g_w.lock = open(F_LOCKFILE, O_CREAT | O_RDWR | O_CLOEXEC, 0644);
    if (g_w.lock < 0 || flock(g_w.lock, LOCK_EX | LOCK_NB)) {
        say("watch: another watcher is running");
        return 0;
    }
    say("watch: started, pid %d", (int)getpid());
    sa.sa_handler = on_term;
    sigaction(SIGTERM, &sa, NULL);
    unlink(F_FINAL);
    busy(0);
    snprintf(pid, sizeof pid, "%d\n", (int)getpid());
    put_file(F_PID, pid);
    while (!g_stop) {
        while (waitpid(-1, NULL, WNOHANG) > 0) { }
        follow_core();
        usleep(300000);
    }
    say("watch: MiSTer_n70 is loading another core: saving and stopping");
    final_save();
    unlink(F_PID);
    say("watch: stopped");
    return 0;
}
