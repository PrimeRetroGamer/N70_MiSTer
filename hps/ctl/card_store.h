// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_CARD_STORE_H
#define N70_CARD_STORE_H

#include <stdint.h>

// A FAT card image built from a host folder. File contents are read from the folder's files; the phone's writes go
// to a journal in the folder (.n70-storage) and are written back into the folder by card_commit.
struct card_store;

// Opens the folder as a card. Writes a previous session left in the journal are written back first.
struct card_store *card_open(const char *folder);
void card_close(struct card_store *card);
int card_writable(const struct card_store *card);
int card_read(struct card_store *card, uint32_t lba, uint32_t count, void *data);
int card_write(struct card_store *card, uint32_t lba, uint32_t count, const void *data);
int card_flush(struct card_store *card);
// The phone's file updates are complete up to here (it went quiet, or it dismounted the card).
int card_mark(struct card_store *card);
// Writes the journal up to its last mark back into the folder. Afterwards the store no longer matches the folder:
// close it and open the folder again.
int card_commit(struct card_store *card);
// Entries the last write-back left out: names the folder can't hold (a line in the log each)
unsigned card_left_out(const struct card_store *card);
// Just after card_open: the last session's changes are still only in the journal; the errno of their write-back
int card_unsaved(const struct card_store *card);
// Gives the folder a new volume serial for its next open, for a card reinserted while the phone runs: its contents may
// differ from what the phone's FAT remembers. Otherwise the serial never changes, as on a real card.
int card_renew_serial(const char *folder);

#endif
