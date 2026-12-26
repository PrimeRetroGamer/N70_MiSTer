// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_FAT_H
#define N70_FAT_H

#include <stdint.h>

#include "n70_fat_types.h"
#include "../common/n70_card.h"

#define N70_FAT_SECTORS 128u
#define N70_ROOT_SECTORS 32u
#define N70_FAT_LBA 1u
#define N70_ROOT_LBA (N70_FAT_LBA + 2u * N70_FAT_SECTORS)
#define N70_DATA_LBA (N70_ROOT_LBA + N70_ROOT_SECTORS)
#define N70_CLUSTER_SECTORS 64u
#define N70_FAT_SERIAL 0xC4B414F5u      // the volume serial of a card that was never reinserted while the phone ran

struct n70_report {
    uint32_t files;
    uint32_t dirs;
    char err[96];
};

// The sink receives FAT16 metadata. Unwritten sectors read as zero or are
// provided on demand by the file extents delivered through map_file.
int n70_fat_folder(const struct n70_src_ops *ops, void *src, const struct n70_sink *sink,
                   int (*map_file)(void *, int, uint64_t), uint32_t volume_id, struct n70_report *rep);
int n70_fat_name_ok(const char *name);      // can a FAT directory hold this name?
uint8_t n70_fat_lfn_sum(const uint8_t name11[11]);

#endif
