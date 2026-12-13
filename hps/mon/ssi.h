// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_SSI_H
#define N70_SSI_H

#include <stdint.h>

#define SSI_BASE    0x30000000u             // guest PA, 0x2000 bytes
#define SSI_SIZE    0x2000u

void ssi_reset(void);
void ssi_set_signal(uint32_t signal);
void ssi_set_battery(uint32_t state);
uint32_t ssi_internet_setup(void);
void ssi_tick(uint32_t n);
uint64_t ssi_next(void);
void ssi_levels(uint32_t *m);
void ssi_gpio(uint32_t bank, uint32_t old, uint32_t now);
uint32_t ssi_read(uint32_t off, unsigned size);
void ssi_write(uint32_t off, unsigned size, uint32_t v);

#endif
