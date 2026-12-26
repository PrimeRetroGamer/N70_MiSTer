// SPDX-License-Identifier: GPL-3.0-or-later
// N70 core support for Main_MiSTer (MiSTer_n70): starts the phone's controller and shows its messages.
#ifndef N70_H
#define N70_H

void n70_init(const char *core_name);
// Call before loading another core. 1 once the watcher has stopped and given core 1 back; 0 if it still runs, and then
// the switch must not go on (the monitor may still use the bridge).
int n70_leave(void);
// tells the user a core switch was refused (n70_leave gave 0)
void n70_refused(void);
void n70_poll(void);
// a USB keyboard's key that no button is defined as; true: not for the core
bool n70_keyboard_key(unsigned short key, int press);
// what a USB keyboard is for Main: the OSD's choice while the N70 runs, else mode
int n70_keyboard_mode(int mode);
bool n70_active(void);

#endif
