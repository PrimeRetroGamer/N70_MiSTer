// SPDX-License-Identifier: GPL-3.0-or-later
// Status page and log ring shared by the monitor and n70ctl. Both sides map them non-cacheable.
#ifndef N70_STATUS_H
#define N70_STATUS_H

#include <stddef.h>
#include <stdint.h>

#define N70ST_MAGIC     0x5453374Eu     // "N7ST"
#define N70ST_LAYOUT    4u

enum { N70ST_STATE_BOOT = 0, N70ST_STATE_RUN = 1, N70ST_STATE_PARKED = 2 };
enum {
    N70ST_PARK_NONE = 0, N70ST_PARK_REQUEST = 1, N70ST_PARK_FATAL = 2, N70ST_PARK_HALT = 3,
    N70ST_PARK_CORE_EXIT = 4
};
// debug mailbox: n70ctl writes args, then cmd; the monitor writes the result and sets ack = cmd. The ids are
// internal: people type the names in n70ctl.c g_cmd_names (n70ctl cmd lists them).
enum {
    N70CMD_NONE = 0,
    // switches and measurements (1-9)
    N70CMD_PING = 1,        // res[0] = arg[0] + 1
    N70CMD_EVLOG = 2,       // arg[0] 1: also log routine events (modem replies, card commands, sound streams, MMU switches); 0: off (default)
    N70CMD_PROF = 3,        // arg[0] 1: log where core 1's time goes every 5 s (main.c prof_tick); 2: plus frame intervals ("fi" lines); 3: plus a trace of device events, presents and sleeps ("tr" lines); 4/5: plus pc samples; 6: per-frame execution budget; 0: off
    N70CMD_CPUSPEED = 4,    // arg[0]: guest instructions per ms (CPU speed limit), 0: follow the OSD; 1: log statistics; 3: arg[1] = instructions refunded per guest branch mispredict in 1/16. res[0] = the budget in use
    N70CMD_JAUDIO = 5,    // next Java launch: 0 follow OSD, 1 accelerated, 2 stock
    N70CMD_LCDPROF = 6,     // arg[0] 1: start counting LCD panel traffic and frames shown; 0: stop and log
    N70CMD_MMCPROF = 7,     // arg[0] 1: start card measurements; 0: stop and log
    N70CMD_IOTOP = 8,       // log the most-read I/O registers since the last IOTOP, with the last reader's pc
    N70CMD_AUDKEEP = 9,    // arg[0] us: sound kept queued before the phone may send the next PCM buffer; 0: log + clear queue stats
    // guest inspection and probes (10-17)
    N70CMD_RDVA = 10,       // res[0..3] = the guest words at VA arg[0] through the guest's current tables; arg[1] n: also log n words (<= 256; more: copied to PL_TRACE_BASE)
    N70CMD_POKEVA = 11,     // guest word at VA arg[0] := arg[1] if it holds arg[2] (diagnostics); res[0] 1 = done
    N70CMD_WATCH = 12,      // arg[0] guest VA: log stores to its 8 bytes (A9 watchpoints, first 24 hits); 0 off
    N70CMD_FNPROBE = 13,    // arg[0] VA (bit 0: Thumb) of a function starting with a push, arg[1] n: count its callers for n calls, then log; arg[0] 0: stop + log; arg[2] 1: each call also logs r0-r3 and 10 words at r1, 2: plus
                            // code addresses on the caller's stack, 3: plus the Java VM call frame at [[r0]+4] and 10 words at
                            // its return address; arg[3] f + 1: only calls with r1 == f count
    N70CMD_SVCLOG = 14,     // log the guest's next arg[0] executive calls (SWIs) made from RAM-loaded code
    N70CMD_IMBLOG = 15,     // arg[0]: log the next n I-cache range invalidates (JIT code installs); 0 off
                            // high bit: report scan statistics
    N70CMD_SWTRACE = 16,    // arg[0] n: record the next n thread switches (<= 32768; guest.c guest_swtrace)
    N70CMD_PTAUDIT = 17,    // arg[0] 1: every guest TLB flush also checks all watched page tables, logs missed changes
    N70CMD_JAVACLOCK = 18,  // 0 off, 1 on, 2 query, 3 follow OSD; res: enabled, hook installs, corrected reads, stock fallbacks
    // sent by n70ctl itself (32 up): boot, the watcher, keys / press, uart
    N70CMD_KEYS = 32,       // keypad: arg[0] = keys down, bit row * 4 + col of the matrix (n70ctl keys / press)
    N70CMD_UART = 33,       // UART1 input: arg[0] = byte count (<= 12), arg[1..3] = bytes
    N70CMD_FPGA = 34,       // the N70 core is loaded (n70ctl checked it): keypad to the FPGA; res[0] 1 = done
    N70CMD_CLEAN = 35,      // clean core 1's D-cache to DDR (before Linux reads guest memory or the NAND chip)
    N70CMD_SIGNAL = 36, // arg[0]: signal percent in low byte, dBm magnitude in next byte
    N70CMD_BATTERY = 37,    // arg[0]: battery bars in low byte, charger state in next byte
    N70CMD_INTERNET_SETUP = 38, // request the native MiSTer Internet configuration message
};
enum { N70PROV_SENT = 1, N70PROV_WAIT = 2, N70PROV_DISABLED = 3, N70PROV_ALREADY_SENT = 4 };
enum { N70T_CP15 = 0, N70T_IO = 1, N70T_FILL = 2, N70T_ALIGN = 3, N70T_GDABT = 4, N70T_GPABT = 5, N70T_TICK = 6,
       N70T_DROP = 7, N70T_GIRQ = 8, N70T_WFI = 9, N70T_N = 10 };
#define N70T_NAMES { "cp15", "io", "fill", "align", "g-dabt", "g-pabt", "tick", "drop", "g-irq", "wfi" }
enum { N70_FK_NONE = 0, N70_FK_UND = 1, N70_FK_SVC = 2, N70_FK_PABT = 3, N70_FK_DABT = 4, N70_FK_IRQ = 5,
       N70_FK_FIQ = 6, N70_FK_RST = 7, N70_FK_ASSERT = 8, N70_FK_PATCH = 9, N70_FK_CP15 = 10, N70_FK_EMUL = 11,
       N70_FK_SHADOW = 12, N70_FK_WINDOW = 13 };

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
    uint32_t layout;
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
    uint32_t traps[10];     // N70T_*
    uint32_t g_ctrl;        // guest CP15 control, TTBR, DACR
    uint32_t g_ttbr;
    uint32_t g_dacr;
    uint32_t patches;       // CP15 sites patched into the ROM
    uint32_t io_log_n;      // log the first N accesses of each I/O register and direction (n70ctl sets it)
    uint32_t fatal;
    struct n70st_fatal fatal_rec;
    uint32_t fpga;          // n70ctl: the N70 core is loaded, guest boot hands it the keypad and NAND pages
    uint32_t mmc_sectors;   // monitor: sectors of the currently inserted card
    uint32_t timer_wakes;   // physical FPGA timer interrupts received by the monitor
    uint32_t clock_unix;    // n70ctl: MiSTer's UTC when it started the monitor, s since 1970 (0: none yet)
    int32_t clock_off;      // the phone's clock minus MiSTer's, s: n70ctl loads it from clock.txt; the monitor
    uint32_t clock_gen;     // changes it when the phone sets its clock and counts that here (n70ctl saves)
    uint32_t boot_opts;     // n70ctl: N70BOOT_* (read once, when the monitor patches the ROM)
    uint32_t battery_menu;  // monitor's last Battery selection from the FPGA
    uint32_t restart_req;   // monitor: the phone has shut itself down; the watcher restarts it
};

#define N70BOOT_FPGA_GPI    2u      // the controller found the N70 ready signature on the HPS GPIO port
#define N70BOOT_CARD_HOST   4u      // the Linux worker owns the memory card backend
#define N70BOOT_NO_SIM      8u      // the phone starts with its virtual SIM removed
#define N70BOOT_HOST_SIGNAL 16u    // start with zero bars until the Linux watcher reports a link
#define N70BOOT_BATTERY_MENU 32u   // the core provides a live Battery selector
#define N70BOOT_INTERNET_SETUP 64u // send the configuration message once on a fresh Internet-enabled phone
#define N70BOOT_BATTERY_SHIFT 8u    // initial Battery menu selection, zero = 7 bars

enum { N70BAT_SIMULATE = 8, N70BAT_CHARGING = 9 };
enum { N70CHARGER_UNPLUGGED = 1, N70CHARGER_CHARGING = 3, N70CHARGER_FULL = 4 };

_Static_assert(sizeof(struct n70st) <= 0xFF0, "status block below the c1rst words");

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
