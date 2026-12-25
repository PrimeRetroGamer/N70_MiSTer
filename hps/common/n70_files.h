// SPDX-License-Identifier: GPL-3.0-or-later
// The files through which MiSTer_n70 (hps/main), n70ctl and its card worker work together.
#ifndef N70_FILES_H
#define N70_FILES_H

#define F_CTL       "/media/fat/games/N70/bin/n70ctl"
#define F_LOG       "/tmp/n70watch.log"
#define F_CARD_LOG  "/tmp/n70card.log"
#define F_LOCKFILE  "/tmp/n70watch.lock"        // locked while the watcher runs
#define F_PID       "/tmp/n70watch.pid"
#define F_INFO      "/tmp/n70info"              // a message for the screen, from the controller
#define F_BUSY      "/tmp/n70busy"              // there while the phone boots or is saved: Main waits longer
#define F_FINAL     "/tmp/n70final"             // how the last save went: saved, none, failed or skipped

#endif
