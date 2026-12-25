// SPDX-License-Identifier: GPL-3.0-or-later
// The memory card between the monitor (mon/mmc.c) and the card worker (ctl/card.c): requests in shared DDR.
#ifndef N70_CARD_IO_H
#define N70_CARD_IO_H

#include <stdint.h>

#define N70CARD_SECTOR 512u
#define N70CARD_SECTORS (2u * 1024u * 1024u)
#define N70CARD_BATCH 128u
#define N70CARD_BUFFER (N70CARD_SECTOR * N70CARD_BATCH)
#define N70CARD_MAGIC 0x4443374Eu     // "N7CD"
#define N70CARD_READ 1u
#define N70CARD_WRITE 2u
#define N70CARD_WP 1u
#define N70CARD_EJECT 1u
#define N70CARD_INSERT 2u
#define N70CARD_REINSERT 3u
#define N70CARD_SYNC 4u

// Request and reply sequence counters publish their fields across non-cacheable
// DDR with a barrier. The buffer belongs to the publisher until the reply.
struct n70card_io {
    uint32_t request, op, lba, count;        // monitor
    uint32_t response, io_error;             // Linux worker
    uint32_t media, sectors, flags;          // Linux worker
    uint32_t media_ack, media_busy;          // monitor
    uint32_t control, command, stop;          // controller
    uint32_t control_ack, control_error;     // Linux worker (errno)
    uint32_t ready;                          // Linux worker
};

#endif
