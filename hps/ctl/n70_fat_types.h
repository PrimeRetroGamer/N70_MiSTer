// SPDX-License-Identifier: GPL-3.0-or-later
// The folder entry, output sink and source callbacks the FAT16 builder works with.
#ifndef N70_FAT_TYPES_H
#define N70_FAT_TYPES_H

#include <stdint.h>

struct n70_entry {
    char path[200];
    uint32_t size;
    uint8_t is_dir;
    uint8_t read_only;
};

struct n70_sink {
    int (*write)(void *ctx, uint64_t off, const void *buf, uint32_t len);
    void *ctx;
};

struct n70_src_ops {
    int (*count)(void *src);
    const struct n70_entry *(*entry)(void *src, int idx);
};


#endif
