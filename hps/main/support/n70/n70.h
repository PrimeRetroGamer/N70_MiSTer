// SPDX-License-Identifier: GPL-3.0-or-later
// N70 core support for Main_MiSTer (MiSTer_n70): starts the phone's controller and shows its messages.
#ifndef N70_H
#define N70_H

void n70_init(const char *core_name);
void n70_poll(void);
bool n70_keyboard_key(unsigned short key, int press);

#endif
