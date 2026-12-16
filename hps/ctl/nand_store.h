// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_NAND_STORE_H
#define N70_NAND_STORE_H
#include <stdint.h>

// Recover before loading. Returns 1 for an existing image, 0 if absent, -1 on error.
int nand_recover(const char *path);
// NULL dirty means an explicit whole-image export. prepare cleans the live guest cache.
// On error, pending marks are restored. Caller must keep the source available during capture.
int nand_commit(const char *path, volatile uint8_t *dirty, int (*prepare)(void),
                int (*read_block)(unsigned, void *));
#endif
