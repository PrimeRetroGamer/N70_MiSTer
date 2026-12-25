// SPDX-License-Identifier: GPL-3.0-or-later
// Java sound between the monitor (mon/java_audio.c) and n70midid: commands, reports and the sound files.
#ifndef N70_MIDI_BUS_H
#define N70_MIDI_BUS_H
#include <stdint.h>
#include "n70_platform.h"

#define N70_MIDI_MAGIC    0x3144494Du
#define N70_MIDI_SLOTS    15u
#define N70_MIDI_BYTES    65536u
#define N70_MIDI_QUEUE    64u
#define N70_MIDI_DATA_OFF 0x1000u

enum n70_midi_op { MIDI_LOAD = 1, MIDI_START, MIDI_STOP, MIDI_CLOSE, MIDI_LOOPS, MIDI_VOLUME, MIDI_SEEK };
enum n70_midi_status { MIDI_FREE, MIDI_READY, MIDI_STARTED, MIDI_PAUSED, MIDI_FAILED };

struct n70_midi_cmd {
    uint32_t operation, slot, generation;
    int32_t argument;
};

struct n70_midi_report {
    uint32_t generation, state, completions, position_ms;
};

struct n70_midi_bus {
    uint32_t magic, heartbeat, consumed;
    uint32_t daemon_reserved[5];
    uint32_t produced;
    uint32_t launch_epoch, monitor_reserved[6];
    struct n70_midi_cmd command[N70_MIDI_QUEUE];
    struct n70_midi_report report[N70_MIDI_SLOTS];
};

// Both sides map the bus uncached. The producer owns a slot's MIDI bytes
// until LOAD is posted. The slot becomes reusable only after CLOSE/FREE.
static inline volatile uint32_t *n70_midi_payload(volatile struct n70_midi_bus *bus, unsigned slot)
{
    return (volatile uint32_t *)((volatile uint8_t *)bus + N70_MIDI_DATA_OFF + slot * N70_MIDI_BYTES);
}
#endif
