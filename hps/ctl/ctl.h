// SPDX-License-Identifier: GPL-3.0-or-later
// n70ctl's own files share this.
#ifndef N70_CTL_H
#define N70_CTL_H

#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>
#include "../common/n70_card.h"
#include "../common/n70_files.h"
#include "../common/n70_platform.h"
#include "../common/n70_status.h"

#define CORE            "N70"
#define GAMES           "/media/fat/games/N70"
#define F_MON           GAMES "/bin/n70mon.bin"
// These are in the phone's folder (folder.c)
#define FW_DIR          "firmware"              // the RM84 package files and what n70fw.py makes from them
#define F_ROM           FW_DIR "/core.rom"
#define F_APE           FW_DIR "/ape.bin"
#define F_PATCH         FW_DIR "/n70patch.bin"
#define F_CARD          "memcard"
#define SAVES           "/media/fat/saves/N70"
#define F_NAND          SAVES "/nand.raw"       // the phone's flash (nand_store.c)
#define F_WALLET        SAVES "/wallet.bin"     // the modem's secure storage (struct n70wallet, mon/wallet.c)
#define F_CLOCK         SAVES "/clock.txt"      // the phone's clock (UTC) minus MiSTer's, seconds (mon/clock.c)
#define F_FAULT         "/tmp/n70fault.log"
#define F_CARD_LOCK     "/tmp/n70-card-worker.lock"     // held while a card worker lives
#define F_SAVE_LOCK     "/tmp/n70autosave.lock"         // held while the autosaver lives

#define ST(f)           (PL_STATUS_BASE + (uint32_t)offsetof(struct n70st, f))

// osd.c
uint64_t mono_ms(void);
void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));       // to the log
void put_file(const char *path, const char *text);
void osd(const char *kind, const char *text);
void osd_progress(uint32_t permille, int ms, const char *text);
void osd_keep(void);
void prog_start(uint64_t bytes);        // the loading bar: so many bytes are to be put in DDR
void prog_add(uint32_t bytes);
void prog_frame(uint64_t ms);           // they are, since ms: it goes on until the phone's first frame

// mem.c
volatile void *pa_ptr(uint32_t pa);     // never NULL: without /dev/mem the process ends
uint32_t mrd(uint32_t pa);
int mwr(uint32_t pa, uint32_t v);
int ddr_read(uint32_t pa, void *buf, uint32_t len);
int ddr_write(uint32_t pa, const void *buf, uint32_t len);
void ddr_fill(uint32_t pa, uint32_t len, uint32_t v);
int core_named(char *name, size_t n);
uint32_t core_sideband(void);           // the core's status word, 0 without a running N70 core
int core_ready(int verbose);

// cpu1.c: core 1 between Linux and the monitor
enum {
    CPU1_OK = 0, CPU1_E_LIVE = -1, CPU1_E_AFFINITY = -2, CPU1_E_SYSFS = -3, CPU1_E_REG = -4, CPU1_E_READBACK = -5,
    CPU1_E_ONLINE = -6, CPU1_E_NO_PARK_ACK = -7
};
const char *cpu1_error(int e);
const char *cpu1_state(void);           // "linux", "offline", "held" (in reset) or "unknown"
int cpu1_with_linux(void);
int cpu1_take(uint32_t entry);          // for the monitor at `entry`
int cpu1_recover(void);                 // parks the monitor and gives the core back
int mon_live(void);                     // its heartbeat moves; takes 100 ms

// mon.c
int mon_send(uint32_t cmd, const uint32_t arg[4], uint32_t res[4]);
int mon_cmd(uint32_t cmd, uint32_t arg);        // without a word on stdout
void mon_version(char v[17]);
int cmd_status(void);
int cmd_log(int argc, char **argv);
int cmd_internet_setup(void);

// session.c
enum { START_NO_SAVES = 3 };            // cmd_boot: the card can't be read, nothing was changed
enum {                                  // cmd_stop; 0: stopped and saved, 1: another error
    STOP_UNSAVED = 4,                   // the save failed: the phone stays parked, its data in DDR
    STOP_CARD_KEPT = 5,                 // saved; the memory card was in use, its journal waits for the next start
    STOP_LOST = 6,                      // the monitor hangs: the changes since the last save are lost
    STOP_NO_CPU1 = 7                    // saved, but Linux did not get core 1 back
};
int cmd_boot(void);
int cmd_stop(void);
int cmd_power(uint32_t ms);

// folder.c
void enter_folder(void);

// firmware.c
const char *firmware_ready(void);       // NULL, or the message to show

// replace.c
int replace_file(const char *tmp, const char *path);
int replace_finish(const char *path);

// save.c
int save_file(const char *path, const void *data, size_t n);
uint64_t file_size(const char *path);
int wallet_save(void);
int nand_sync(int live);
int cmd_autosave(void);

// clock.c
uint32_t clock_now(void);
void clock_start(void);
int clock_save(void);

// card_start.c
enum { CARD_OK = 0, CARD_FAILED = 1, CARD_NONE = 2, CARD_BUSY = 3 };
int start_card_worker(void);
int cmd_card(uint32_t command);

// bars.c
struct battery {
    time_t sampled_at;
    unsigned mode, bars, elapsed;
};
uint32_t battery_update(struct battery *b, unsigned mode, time_t now);
uint32_t link_signal(void);

// watch.c
extern volatile sig_atomic_t g_stop;    // MiSTer_n70 loads another core
int cmd_watch(void);

// keys.c
void catch_stop(void);
int cmd_press(int argc, char **argv);
int cmd_record(const char *file, unsigned seconds);
int cmd_replay(const char *file);

// debug.c
int cmd_fpga(void);
int cmd_peek(uint32_t pa, uint32_t n);
int cmd_dump(uint32_t pa, uint32_t len, const char *path);
int cmd_shot(const char *path, unsigned scale);

#endif
