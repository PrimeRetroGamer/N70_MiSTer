// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_CARD_H
#define N70_CARD_H

#include "../common/n70_card.h"
#include "../common/n70_status.h"

#define CARD_IN     "Card reinserted."
#define CARD_IN_USE "Phone is using the card.\nTry again in a moment."
#define CARD_NOT_IN "Card not reinserted.\nRestart phone to retry.\nLog: " F_CARD_LOG

int card_worker(const char *dir, volatile struct n70card_io *io, volatile uint32_t *buffer,
                const volatile struct n70st *status, int (*core_ready)(void),
                void (*notice)(const char *kind, const char *text));

#endif
