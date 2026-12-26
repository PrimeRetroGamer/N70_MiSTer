// SPDX-License-Identifier: GPL-3.0-or-later
// N70 core support for Main_MiSTer (MiSTer_n70).
// - n70_init: when the N70 core is loaded, start `n70ctl watch`, which prepares the firmware, boots the phone
//   and serves the core's menu options. The watcher keeps a lock, so a second start (Main restarts) exits.
// - n70_leave (Main's fpga_load_rbf, once the new core's file is open, and reboot): stop the watcher, which gives
//   core 1 back to Linux, before the next core is loaded. The next core's Main pins itself to core 1 once at start
//   (main.cpp); with the monitor still there that fails and leaves it on core 0.
// - n70_poll (Main's core_poll for this core): show the watcher's messages in the OSD. The watcher renames
//   F_INFO into place, one of
//     "info <ms>\n<text>"                   a message box
//     "note <ms>\n<text>"                   a small note in the screen corner (Main's Info)
//     "progress <done> <total> <ms>\n<text>" a progress bar, drawn like Main's own loading bar
//   and each new file is shown once for <ms> milliseconds, when no menu is open. The watcher writes it again while
//   the message should stay up, so it goes away by itself when the watcher stops.
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "../../hardware.h"
#include "../../input.h"
#include "../../menu.h"
#include "../../user_io.h"
#include "n70.h"
#include "n70_files.h"
#include "n70_keyboard.h"

#define N70_TITLE "N70"

static int active;
static unsigned long next_poll;
static struct timespec shown;
static struct n70_keyboard *keyboard;
static bool caps_lock;

static void open_keyboard(void)
{
    if (keyboard)
        return;     // mapped by an earlier load of the core
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0)
        return;
    void *mapped = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, PL_KEYBOARD_BASE);
    close(fd);
    if (mapped != MAP_FAILED)
        keyboard = static_cast<struct n70_keyboard *>(mapped);
}

bool n70_active(void) { return active; }

int n70_keyboard_mode(int mode)
{
    if (!active)
        return mode;
    return user_io_status_get("[12]") ? EMU_JOY0 : EMU_NONE;
}

bool n70_keyboard_key(unsigned short key, int press)
{
    if (n70_keyboard_mode(EMU_NONE) == EMU_JOY0)
        return true;    // only the defined buttons reach the phone
    if (!active || !keyboard)
        return false;

    // Navigation, F1-F5 and the numeric keypad keep their phone bindings.
    // Printable keys use the US layout.
    static const struct { uint16_t key; char plain, shifted; } printable[] = {
        { KEY_1, '1', '!' }, { KEY_2, '2', '@' }, { KEY_3, '3', '#' },
        { KEY_4, '4', '$' }, { KEY_5, '5', '%' }, { KEY_6, '6', '^' },
        { KEY_7, '7', '&' }, { KEY_8, '8', '*' }, { KEY_9, '9', '(' },
        { KEY_0, '0', ')' }, { KEY_MINUS, '-', '_' }, { KEY_EQUAL, '=', '+' },
        { KEY_Q, 'q', 'Q' }, { KEY_W, 'w', 'W' }, { KEY_E, 'e', 'E' },
        { KEY_R, 'r', 'R' }, { KEY_T, 't', 'T' }, { KEY_Y, 'y', 'Y' },
        { KEY_U, 'u', 'U' }, { KEY_I, 'i', 'I' }, { KEY_O, 'o', 'O' },
        { KEY_P, 'p', 'P' }, { KEY_LEFTBRACE, '[', '{' }, { KEY_RIGHTBRACE, ']', '}' },
        { KEY_A, 'a', 'A' }, { KEY_S, 's', 'S' }, { KEY_D, 'd', 'D' },
        { KEY_F, 'f', 'F' }, { KEY_G, 'g', 'G' }, { KEY_H, 'h', 'H' },
        { KEY_J, 'j', 'J' }, { KEY_K, 'k', 'K' }, { KEY_L, 'l', 'L' },
        { KEY_SEMICOLON, ';', ':' }, { KEY_APOSTROPHE, '\'', '"' },
        { KEY_GRAVE, '`', '~' }, { KEY_BACKSLASH, '\\', '|' },
        { KEY_Z, 'z', 'Z' }, { KEY_X, 'x', 'X' }, { KEY_C, 'c', 'C' },
        { KEY_V, 'v', 'V' }, { KEY_B, 'b', 'B' }, { KEY_N, 'n', 'N' },
        { KEY_M, 'm', 'M' }, { KEY_COMMA, ',', '<' }, { KEY_DOT, '.', '>' },
        { KEY_SLASH, '/', '?' }, { KEY_SPACE, ' ', ' ' },
    };
    if (key == KEY_CAPSLOCK) {
        if (press == 1) {
            caps_lock = !caps_lock;
            set_kbdled(HID_LED_CAPS_LOCK, caps_lock ? HID_LED_CAPS_LOCK : 0);
        }
        return true;
    }
    for (const auto &entry : printable) {
        if (key != entry.key)
            continue;
        uint32_t mods = get_key_mod();
        if (press && !(mods & (LCTRL | RCTRL | LALT | RALT | LGUI | RGUI)) &&
            __atomic_load_n(&keyboard->ready, __ATOMIC_ACQUIRE) == N70_KEYBOARD_READY) {
            bool shift = (mods & (LSHIFT | RSHIFT)) != 0;
            if (entry.plain >= 'a' && entry.plain <= 'z')
                shift ^= caps_lock;
            uint32_t write = __atomic_load_n(&keyboard->write, __ATOMIC_RELAXED);
            uint32_t read = __atomic_load_n(&keyboard->read, __ATOMIC_ACQUIRE);
            // A held key repeats faster than the phone takes characters: it must not type on after its release.
            if (press == 1 ? write - read < N70_KEYBOARD_SLOTS : write == read) {
                keyboard->characters[write % N70_KEYBOARD_SLOTS] = shift ? entry.shifted : entry.plain;
                __atomic_store_n(&keyboard->write, write + 1, __ATOMIC_RELEASE);
            }
        }
        return true;
    }
    return false;
}

// Main pins its threads to CPU 1, which the phone takes. Move them to CPU 0 first, so taking CPU 1 offline
// never has to push a busy Main thread off it.
static void leave_cpu1(void)
{
    cpu_set_t cpus;
    DIR *dir = opendir("/proc/self/task");
    struct dirent *e;

    CPU_ZERO(&cpus);
    CPU_SET(0, &cpus);
    if (!dir) {
        sched_setaffinity(0, sizeof cpus, &cpus);
        return;
    }
    while ((e = readdir(dir)))
        if (e->d_name[0] != '.')
            sched_setaffinity((pid_t)atoi(e->d_name), sizeof cpus, &cpus);
    closedir(dir);
    // the calling thread runs on CPU 0 from here
    sched_yield();
}

// Start the watcher detached (double fork) and report real failures. The first child's exit status says if the
// second fork worked; a close-on-exec pipe says if the exec did (a failed exec writes its errno there).
static void start_watch(void)
{
    int pfd[2];

    if (pipe2(pfd, O_CLOEXEC)) {
        printf("N70: watcher not started: %s\n", strerror(errno));
        return;
    }
    pid_t pid = fork();

    if (pid < 0) {
        printf("N70: watcher not started: fork: %s\n", strerror(errno));
        close(pfd[0]);
        close(pfd[1]);
        return;
    }
    if (pid > 0) {
        int st = 0, e = 0;
        ssize_t r;

        close(pfd[1]);
        while (waitpid(pid, &st, 0) < 0 && errno == EINTR)
            ;
        while ((r = read(pfd[0], &e, sizeof e)) < 0 && errno == EINTR)
            ;
        close(pfd[0]);
        if (!WIFEXITED(st) || WEXITSTATUS(st))
            printf("N70: watcher not started: fork: %s\n", strerror(WIFEXITED(st) ? WEXITSTATUS(st) : EINTR));
        else if (r > 0)
            printf("N70: watcher not started: %s: %s\n", F_CTL, strerror(e));
        return;
    }
    // first child: detach, then leave the grandchild to init
    close(pfd[0]);
    setsid();
    pid_t g = fork();

    if (g < 0)
        _exit(errno ? errno : 1);
    if (g)
        _exit(0);

    // Main pins itself to CPU 1 and may run with a raised priority; the watcher must not inherit either
    cpu_set_t cpus;
    struct sched_param sp = {};
    sigset_t none;

    CPU_ZERO(&cpus);
    for (int i = 0; i < CPU_SETSIZE; i++)
        CPU_SET(i, &cpus);
    sched_setaffinity(0, sizeof cpus, &cpus);
    sched_setscheduler(0, SCHED_OTHER, &sp);
    setpriority(PRIO_PROCESS, 0, 0);
    for (int s = 1; s < NSIG; s++)
        signal(s, SIG_DFL);
    sigemptyset(&none);
    sigprocmask(SIG_SETMASK, &none, NULL);

    int in = open("/dev/null", O_RDONLY), out = open(F_LOG, O_WRONLY | O_CREAT | O_APPEND, 0644);

    if (in >= 0)
        dup2(in, 0);
    if (out >= 0) {
        dup2(out, 1);
        dup2(out, 2);
    }
    for (int fd = 3; fd < 1024; fd++)
        if (fd != pfd[1])
            close(fd);
    execl(F_CTL, F_CTL, "watch", (char *)NULL);
    int e = errno;

    if (write(pfd[1], &e, sizeof e) < 0)
        _exit(127);
    _exit(127);
}

// In a message box: a space before each line, off the title's stripe, and the lines in the middle of its eight rows
static void show_message(const char *text, int ms)
{
    char buf[256];
    size_t n = 0;
    int lines = 1;

    for (const char *c = text; *c; c++)
        lines += *c == '\n';
    for (int row = 1; row < (8 - lines) / 2; row++)     // Main's text starts on the second row
        buf[n++] = '\n';
    buf[n++] = ' ';
    for (; *text && n < sizeof buf - 2; text++) {
        buf[n++] = *text;
        if (*text == '\n')
            buf[n++] = ' ';
    }
    buf[n] = 0;
    InfoMessage(buf, ms, N70_TITLE);
}

// the watcher's pid if it is running: n70ctl writes F_PID once it holds the lock
static pid_t watch_pid(void)
{
    char buf[64];
    FILE *f = fopen(F_PID, "r");
    long pid = 0;

    if (!f)
        return 0;
    if (fscanf(f, "%ld", &pid) != 1)
        pid = 0;
    fclose(f);
    if (pid <= 1)
        return 0;
    snprintf(buf, sizeof buf, "/proc/%ld/comm", pid);
    f = fopen(buf, "r");
    if (!f)
        return 0;
    int ours = fgets(buf, sizeof buf, f) && !strncmp(buf, "n70ctl", 6);
    fclose(f);
    return ours ? (pid_t)pid : 0;
}

int n70_leave(void)
{
    if (!active)
        return 1;
    pid_t pid = watch_pid();
    if (!pid) {
        active = 0;
        return 1;
    }
    unsigned long t0 = GetTimer(0);
    kill(pid, SIGTERM);
    // The lock is free once the watcher has saved the phone, given core 1 back and exited: a few seconds, longer
    // while the phone starts or a big save is written. The next core would take the DDR the save reads.
    int fd = open(F_LOCKFILE, O_RDWR);
    int ok = fd < 0;
    for (int i = 0; i < 1200 && !ok; i++) {
        ok = !flock(fd, LOCK_EX | LOCK_NB);
        if (!ok)
            usleep(50000);
    }
    if (fd >= 0) {
        if (ok)
            flock(fd, LOCK_UN);
        close(fd);
    }
    printf("N70: watcher %s after %lu ms\n", ok ? "stopped" : "still running", GetTimer(0) - t0);
    if (!ok)
        return 0;       // the phone may still run: the next core must not take its memory and bridge
    active = 0;
    char res[16] = "";
    FILE *f = fopen(F_FINAL, "r");
    if (f) {
        if (!fgets(res, sizeof res, f))
            res[0] = 0;
        fclose(f);
    }
    printf("N70: final save: %s", res[0] ? res : "no result\n");
    if (!strncmp(res, "failed", 6) || !strncmp(res, "skipped", 7) || !res[0]) {
        show_message("Last changes not saved.\nLog: " F_LOG, 5000);
        usleep(1500000);
    }
    return 1;
}

void n70_refused(void)
{
    printf("N70: core switch refused: the watcher still runs\n");
    show_message("Phone didn't stop.\nCore not changed.\nRetry or reboot.", 6000);
}

void n70_init(const char *core_name)
{
    struct stat sb;

    active = !strcasecmp(core_name, "N70");
    if (!active)
        return;
    open_keyboard();
    core_poll = n70_poll;   // Main calls it from user_io_poll
    // a message written before this Main started is not shown again
    if (!stat(F_INFO, &sb))
        shown = sb.st_mtim;
    if (access(F_CTL, X_OK)) {
        printf("N70: %s is missing\n", F_CTL);
        return;
    }
    leave_cpu1();
    start_watch();
}

// the bar of Main's ProgressMessage (menu.cpp): 28 cells, the last one partly filled
static void show_progress(const char *text, unsigned done, unsigned total, int ms)
{
    static const char part[] = { (char)0x8C, (char)0x8E, (char)0x8F, (char)0x90, (char)0x91, (char)0x7F };
    const unsigned cells = 28, steps = cells * sizeof part - 1;
    unsigned v = total ? (unsigned)((unsigned long long)(done > total ? total : done) * steps / total) : 0;
    char buf[128];
    int n = snprintf(buf, sizeof buf, "%s\n", text);

    for (unsigned i = 0; i <= v / sizeof part && n < (int)sizeof buf - 1; i++)
        buf[n++] = i < v / sizeof part ? (char)0x7F : part[v % sizeof part];
    buf[n] = 0;
    show_message(buf, ms);
}

void n70_poll(void)
{
    struct stat sb;
    char buf[512];
    unsigned done, total;
    int ms;

    if (!active || (next_poll && !CheckTimer(next_poll)))
        return;
    next_poll = GetTimer(200);
    if (user_io_osd_is_visible())       // InfoMessage would drop it: it comes when the menu closes
        return;
    if (stat(F_INFO, &sb) || (sb.st_mtim.tv_sec == shown.tv_sec && sb.st_mtim.tv_nsec == shown.tv_nsec))
        return;
    shown = sb.st_mtim;

    int fd = open(F_INFO, O_RDONLY);

    if (fd < 0)
        return;

    ssize_t n = read(fd, buf, sizeof buf - 1);

    close(fd);
    if (n <= 0)
        return;
    buf[n] = 0;

    char *text = strchr(buf, '\n');

    if (!text)
        return;
    *text++ = 0;
    if (sscanf(buf, "progress %u %u %d", &done, &total, &ms) == 3) {
        if (!menu_popup())      // the list of a controller's buttons stays its time, the next bar comes after it
            show_progress(text, done, total, ms);
    } else if (sscanf(buf, "info %d", &ms) == 1)
        show_message(text, ms);
    else if (sscanf(buf, "note %d", &ms) == 1)
        Info(text, ms);
}
