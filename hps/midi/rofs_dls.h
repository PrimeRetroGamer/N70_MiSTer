// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_ROFS_DLS_H
#define N70_ROFS_DLS_H

#include <stddef.h>

// The phone's DLS bank, decoded from a RM-84 APE image. The caller owns it; NULL: none found
unsigned char *n70_read_firmware_bank(const char *filename, size_t *length);

#endif
