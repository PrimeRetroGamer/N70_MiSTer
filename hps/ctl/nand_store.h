// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_NAND_STORE_H
#define N70_NAND_STORE_H
#include <stdint.h>

// nand_recover's results; below 0: the card can't be read or written
enum { NAND_NONE, NAND_READY, NAND_OLDER /* a damaged log set aside */, NAND_LOST /* the image set aside too */ };
// Before loading: finishes an interrupted save, and gives up what is damaged.
int nand_recover(const char *path);
// NULL dirty means an explicit whole-image export. prepare cleans the live guest cache.
// On error, pending marks are restored. Caller must keep the source available during capture.
int nand_commit(const char *path, volatile uint8_t *dirty, int (*prepare)(void),
                int (*read_block)(unsigned, void *));
// Renames a damaged file to the first free PATH.b1, .b2, ... 0: done
int set_aside(const char *path);
#endif
