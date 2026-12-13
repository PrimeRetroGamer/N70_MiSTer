// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_CARD_H
#define N70_CARD_H

#include "../common/n70_card.h"
#include "../common/n70_status.h"

int card_worker(const char *dir, volatile struct n70card_io *io, volatile uint32_t *buffer,
                const volatile struct n70st *status, int (*core_ready)(void), void (*notice)(const char *text));

#endif
