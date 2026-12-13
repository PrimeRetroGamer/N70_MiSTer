/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef N70_ROFS_DLS_H
#define N70_ROFS_DLS_H

#include <stddef.h>

/* Decode the phone's DLS bank from a mapped RM-84 APE image. Caller owns the result. */
unsigned char *n70_decode_dls(const void *ape, size_t ape_size, size_t *dls_size);

unsigned char *n70_read_firmware_bank(const char *filename, size_t *length);

#endif
