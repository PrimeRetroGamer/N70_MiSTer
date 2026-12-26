// SPDX-License-Identifier: GPL-3.0-or-later
// Status page and log ring shared by the monitor and n70ctl. Both sides map them non-cacheable.
#ifndef N70_STATUS_H
#define N70_STATUS_H

#include <stddef.h>
#include <stdint.h>

#define N70ST_MAGIC     0x5453374Eu     // "N7ST"

enum { N70ST_STATE_BOOT = 0, N70ST_STATE_RUN = 1, N70ST_STATE_PARKED = 2 };
enum {
    N70ST_PARK_NONE = 0, N70ST_PARK_REQUEST = 1, N70ST_PARK_FATAL = 2, N70ST_PARK_CORE_EXIT = 4
};
// debug mailbox: n70ctl writes args, then cmd; the monitor writes the result and sets ack = cmd. The ids are
// internal: people type the names in n70ctl.c COMMANDS (n70ctl cmd lists them).
enum {
    N70CMD_NONE = 0,
    // arg[0] 1: also log routine events (modem replies, card commands, sound streams, MMU switches); 0: off (default)
    N70CMD_EVLOG = 1,
    N70CMD_CPUSPEED = 2,    // arg[0]: guest instructions per ms (CPU speed limit), 0: follow the OSD
    N70CMD_STATS = 3,       // log the CPU speed limit's counters since the last call
    // sent by n70ctl itself
    N70CMD_CLEAN = 4,       // clean core 1's D-cache to DDR (before Linux reads guest memory or the NAND chip)
    N70CMD_SIGNAL = 5,      // arg[0]: signal percent in low byte, dBm magnitude in next byte
    N70CMD_BATTERY = 6,     // arg[0]: battery bars in low byte, charger state in next byte
    N70CMD_INTERNET_SETUP = 7, // request the native MiSTer Internet configuration message
    N70CMD_POWER = 8,       // the power key: arg[0] = 1 down, 0 up; res[0] 1 = the phone takes keys
};
enum { N70PROV_SENT = 1, N70PROV_WAIT = 2, N70PROV_DISABLED = 3, N70PROV_ALREADY_SENT = 4 };
enum { N70T_CP15 = 0, N70T_IO = 1, N70T_FILL = 2, N70T_ALIGN = 3, N70T_GDABT = 4, N70T_GPABT = 5, N70T_TICK = 6,
       N70T_DROP = 7, N70T_GIRQ = 8, N70T_WFI = 9, N70T_N = 10 };
#define N70T_NAMES { "cp15", "io", "fill", "align", "g-dabt", "g-pabt", "tick", "drop", "g-irq", "wfi" }
enum { N70_FK_NONE = 0, N70_FK_PABT = 3, N70_FK_DABT = 4, N70_FK_FIQ = 6, N70_FK_PATCH = 9, N70_FK_CP15 = 10,
       N70_FK_EMUL = 11, N70_FK_SHADOW = 12, N70_FK_WINDOW = 13, N70_FK_CORE = 14 };

struct n70st_fatal {
    uint32_t kind;
    uint32_t pc;
    uint32_t cpsr;
    uint32_t spsr;
    uint32_t r[13];
    uint32_t sp;
    uint32_t lr;
    uint32_t dfsr;
    uint32_t dfar;
    uint32_t ifsr;
    uint32_t ifar;
    uint32_t info[4];
};

struct n70st {
    uint32_t magic;
    char version[16];
    uint32_t state;
    uint32_t park_reason;
    uint32_t heartbeat;
    uint32_t park_req;
    uint32_t gt_lo;         // global timer at the last heartbeat
    uint32_t gt_hi;
    uint32_t cmd;
    uint32_t cmd_ack;
    uint32_t arg[4];
    uint32_t res[4];
    uint32_t guest_pc;      // last guest PC the monitor saw (traps and the 100 Hz tick)
    uint32_t guest_cpsr;
    uint32_t traps[N70T_N]; // N70T_*
    uint32_t g_ctrl;        // guest CP15 control, TTBR, DACR
    uint32_t g_ttbr;
    uint32_t g_dacr;
    uint32_t patches;       // CP15 sites patched into the ROM
    uint32_t fatal;
    struct n70st_fatal fatal_rec;
    uint32_t mmc_sectors;   // monitor: sectors of the currently inserted card
    uint32_t timer_wakes;   // physical FPGA timer interrupts received by the monitor
    uint32_t clock_unix;    // n70ctl: MiSTer's UTC when it started the monitor, s since 1970 (0: none yet)
    int32_t clock_off;      // the phone's clock minus MiSTer's, s: n70ctl loads it from clock.txt; the monitor
    uint32_t clock_gen;     // changes it when the phone sets its clock and counts that here (n70ctl saves)
    uint32_t boot_opts;     // n70ctl: N70BOOT_* (read once, when the monitor patches the ROM)
    uint32_t battery_menu;  // monitor's last Battery selection from the FPGA
    uint32_t restart_req;   // monitor: the phone has shut itself down, its writes complete; the watcher stops it
};

#define N70BOOT_CARD_HOST   1u      // the Linux worker owns the memory card backend
#define N70BOOT_NO_SIM      2u      // the phone starts with its virtual SIM removed
#define N70BOOT_INTERNET_SETUP 4u   // send the configuration message once on a fresh Internet-enabled phone
#define N70BOOT_BATTERY_SHIFT 8u    // initial Battery menu selection, zero = 7 bars

enum { N70BAT_SIMULATE = 8, N70BAT_CHARGING = 9 };
enum { N70CHARGER_UNPLUGGED = 1, N70CHARGER_CHARGING = 3, N70CHARGER_FULL = 4 };

_Static_assert(sizeof(struct n70st) <= 0x1000, "the status block fits its page");

#define N70WALLET_MAGIC 0x544C4157u     // "WALT"
#define N70WALLET_SLOTS 31u
// wallet secure storage (PL_WALLET_BASE): the phone's write requests (ISI payload from frame +0x0A), one per
// stored entry; gen counts changes so n70ctl knows when to save
struct n70wallet {
    uint32_t magic;
    uint32_t gen;
    uint32_t n;
    uint32_t pad;
    struct {
        uint32_t len;
        uint8_t d[1020];
    } slot[N70WALLET_SLOTS];
};

#define N70LOG_MAGIC    0x474F4C4Eu     // "NLOG"
// text ring: head counts every byte ever written; byte i lives at data[i % size]
struct n70log {
    uint32_t magic;
    uint32_t size;
    uint32_t head;
    uint32_t pad[13];
    char data[];
};

#endif
