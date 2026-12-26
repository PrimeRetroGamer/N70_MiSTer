// SPDX-License-Identifier: GPL-3.0-or-later
// Video between the monitor and n70vid: coded packets one way, frames the other.
#ifndef N70_VIDEO_H
#define N70_VIDEO_H

#include <stdint.h>
#include "n70_platform.h"

#define N70VP_BASE PL_VIDEO_BASE
#define N70VP_MAGIC 0x3156444Eu
#define N70VP_PACKET_WORDS 4096u
#define N70VP_WIDTH 176u
#define N70VP_HEIGHT 208u

enum { N70VP_MPEG4_H263 = 1, N70VP_REALVIDEO = 2 };

// Producer and consumer each own a separate cache line. A new generation
// invalidates frame contents and partial packets from the previous movie.
struct n70_video_bus {
    uint32_t magic, generation, input_write, input_bytes;
    uint32_t width, height, format, rotation;
    uint32_t input_read, input_read_pad[7];
    uint32_t frame_write, frame_generation, pts, frame_w, frame_h, end_generation, frame_pad[2];
    uint32_t frame_read, frame_read_pad[7];
    uint32_t source_width, source_height, decoder_session, source_pad[5];
    uint32_t input[N70VP_PACKET_WORDS];
    uint32_t frame[N70VP_WIDTH * N70VP_HEIGHT];
};

_Static_assert(sizeof(struct n70_video_bus) <= PL_VIDEO_SIZE, "Video mailbox exceeds reserved DDR");

#endif
