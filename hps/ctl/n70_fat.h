// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_FAT_H
#define N70_FAT_H

#include <stdint.h>

#include "n70_fat_types.h"
#include "../common/n70_card.h"

#define N70_FAT_SECTORS 128u
#define N70_ROOT_SECTORS 32u
#define N70_ROOT_LBA (1u + 2u * N70_FAT_SECTORS)
#define N70_DATA_LBA (N70_ROOT_LBA + N70_ROOT_SECTORS)
#define N70_CLUSTER_SECTORS 64u

struct n70_report {
    uint32_t files;
    uint32_t dirs;
    uint32_t clusters;
    uint64_t bytes;
    char err[96];
};

// The sink receives FAT16 metadata. Unwritten sectors read as zero or are
// provided on demand by the file extents delivered through map_file.
int n70_fat_folder(const struct n70_src_ops *ops, void *src, const struct n70_sink *sink,
                   int (*map_file)(void *, int, uint64_t), struct n70_report *rep);
uint8_t n70_fat_lfn_sum(const uint8_t name11[11]);

#endif
