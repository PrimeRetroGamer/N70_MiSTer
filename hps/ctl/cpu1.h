// SPDX-License-Identifier: GPL-3.0-or-later
// Hand core 1 between Linux and the monitor: take it, park it, give it back.
#ifndef N70_CPU1_H
#define N70_CPU1_H

#include <stddef.h>
#include <stdint.h>

#include "../common/n70_platform.h"
#include "../common/n70_status.h"

struct n70_io {
    int (*sys_read)(void *ctx, const char *path, char *buf, int len);
    int (*sys_write)(void *ctx, const char *path, const char *val);
    uint32_t (*rd32)(void *ctx, uint32_t pa);
    int (*wr32)(void *ctx, uint32_t pa, uint32_t val);
    void (*sleep_ms)(void *ctx, uint32_t ms);
    int (*set_affinity)(void *ctx, int with_cpu1);   // 0: only core 0, 1: cores 0 and 1
    void (*log)(void *ctx, const char *msg);
    void *ctx;
};

enum {
    N70_OK = 0, N70_E_LIVE = -1, N70_E_AFFINITY = -2, N70_E_SYSFS = -3, N70_E_REG = -4, N70_E_READBACK = -5,
    N70_E_ONLINE = -6, N70_E_NO_PARK_ACK = -7, N70_E_MEM = -8, N70_E_CPU1_LINUX = -9
};
#define N70_NERR 10

#define N70_CPU1_ONLINE "/sys/devices/system/cpu/cpu1/online"
#define N70_ST(f)       (PL_STATUS_BASE + (uint32_t)offsetof(struct n70st, f))

const char *n70_strerror(int e);
int n70_mon_live(const struct n70_io *io);
int n70_cpu1_take(const struct n70_io *io, uint32_t entry, int force);
const char *n70_cpu1_state(const struct n70_io *io);
int n70_mon_park(const struct n70_io *io);
int n70_cpu1_recover(const struct n70_io *io);

#endif
