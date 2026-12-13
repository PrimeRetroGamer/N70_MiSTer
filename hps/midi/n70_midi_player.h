// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_MIDI_PLAYER_H
#define N70_MIDI_PLAYER_H

#include <stdint.h>
#include "n70_midi_mix.h"

enum n70_midi_state { N70_MIDI_EMPTY, N70_MIDI_READY, N70_MIDI_PLAYING, N70_MIDI_PAUSED };

struct n70_midi_player {
    BAESong song;
    struct n70_midi_dynamics dynamics;
    enum n70_midi_state state;
    int32_t loop_count;       // MIDP number of plays, or -1 for infinite.
    int32_t repeats_left;
    uint32_t ended;          // Increments after the entire play request finishes.
};

BAEResult n70_midi_load(struct n70_midi_player *player, BAEMixer mixer,
                       const unsigned char *data, uint32_t length);
BAEResult n70_midi_loops(struct n70_midi_player *player, int32_t plays);
BAEResult n70_midi_start(struct n70_midi_player *player);
BAEResult n70_midi_stop(struct n70_midi_player *player);
BAEResult n70_midi_update(struct n70_midi_player *player);
void n70_midi_close(struct n70_midi_player *player);

#endif
