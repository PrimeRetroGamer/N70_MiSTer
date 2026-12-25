// SPDX-License-Identifier: GPL-3.0-or-later
// How many notes a MIDI file sounds at once, which sets how loud it is mixed.
#include <stddef.h>
#include <string.h>
#include "n70_midi_mix.h"

// Song preparation evaluates events before advancing the render clock.
// Released notes still contribute at time zero. Channel All Sound Off
// removes them outright, and a repeated note replaces its record.
struct note_weight {
    uint8_t channel, key, weight;
    uint8_t used;
};

struct track {
    const uint8_t *next, *end;
    uint64_t tick;
    unsigned running;
};

static int read_vlq(struct track *track, unsigned *out)
{
    unsigned value = 0;
    for (unsigned i = 0; i < 4 && track->next < track->end; i++) {
        unsigned b = *track->next++;
        value = (value << 7) | (b & 127u);
        if (!(b & 128u)) {
            *out = value;
            return 1;
        }
    }
    return 0;
}

static int next_tick(struct track *track)
{
    if (track->next != track->end) {
        unsigned delta;
        if (!read_vlq(track, &delta) || track->next == track->end)
            return 0;
        track->tick += delta;
    } else {
        track->tick = UINT64_MAX;
    }
    return 1;
}

static int next_message(struct track *track, unsigned *status, unsigned *a, unsigned *b)
{
    unsigned cmd = *track->next;
    if (cmd >= 128)
        ++track->next;
    else
        cmd = track->running;
    if (cmd == 0xFF || cmd == 0xF0 || cmd == 0xF7) {
        unsigned type = 0;
        if (cmd == 0xFF) {
            if (track->next == track->end)
                return 0;
            type = *track->next++;
        }
        unsigned size;
        if (!read_vlq(track, &size) || (size_t)(track->end - track->next) < size)
            return 0;
        track->next += size;
        if (type == 0x2F)
            track->next = track->end;
    } else {
        unsigned hi = cmd >> 4;
        if (hi < 8 || hi > 14)
            return 0;
        unsigned size = (hi == 12 || hi == 13) ? 1u : 2u;
        if ((size_t)(track->end - track->next) < size)
            return 0;
        *a = *track->next++;
        *b = size == 2 ? *track->next++ : 0;
        if ((*a | *b) & 128u)
            return 0;
        track->running = cmd;
    }
    *status = cmd;
    return next_tick(track);
}

int n70_midi_voice_metric(const unsigned char *midi, uint32_t length)
{
    enum { SMF_TRACKS = 128, NOTE_RECORDS = 65, MIDI_RANGE_SQUARED = 127 * 127 };
    if (length < 14 || memcmp(midi, "MThd\0\0\0\6", 8))
        return 0;
    unsigned ntracks = (unsigned)midi[10] << 8 | midi[11];
    if (!ntracks || ntracks > SMF_TRACKS)
        return 0;
    struct track track[SMF_TRACKS] = {0};
    const uint8_t *p = midi + 14, *end = midi + length;
    for (unsigned t = 0; t < ntracks; t++) {
        if (end - p < 8 || memcmp(p, "MTrk", 4))
            return 0;
        uint32_t size = (uint32_t)p[4] << 24 | (uint32_t)p[5] << 16 | (uint32_t)p[6] << 8 | p[7];
        p += 8;
        if ((size_t)(end - p) < size)
            return 0;
        track[t].next = p;
        track[t].end = p += size;
        if (!next_tick(&track[t]))
            return 0;
    }

    struct note_weight notes[NOTE_RECORDS] = {0};
    unsigned volume[16], expression[16], weight[16], melodic = 0, peak = 0;
    for (unsigned ch = 0; ch < 16; ++ch) {
        volume[ch] = 100;
        expression[ch] = 127;
        weight[ch] = 61;
    }
    for (;;) {
        uint64_t tick = UINT64_MAX;
        unsigned t = 0;
        for (unsigned i = 0; i < ntracks; i++) {
            if (track[i].tick < tick) {
                tick = track[i].tick;
                t = i;
            }
        }
        if (tick == UINT64_MAX)
            break;
        unsigned status, a = 0, b = 0;
        if (!next_message(&track[t], &status, &a, &b))
            return 0;
        unsigned ch = status & 15u;
        unsigned kind = status >> 4;
        if (kind == 9 && b) {
            if (ch != 9)
                melodic |= 1u << ch;
            unsigned slot = NOTE_RECORDS, free_slot = NOTE_RECORDS;
            for (unsigned i = 0; i < NOTE_RECORDS; ++i) {
                if (notes[i].used && notes[i].channel == ch && notes[i].key == a) {
                    slot = i;
                    break;
                }
                if (!notes[i].used && free_slot == NOTE_RECORDS)
                    free_slot = i;
            }
            if (slot == NOTE_RECORDS)
                slot = free_slot;
            if (slot == NOTE_RECORDS)
                continue;
            notes[slot] = (struct note_weight){ch, a, 100u * b * b / MIDI_RANGE_SQUARED, 1};
        } else if (kind == 11 && (a == 7 || a == 11)) {
            if (a == 7)
                volume[ch] = b;
            else
                expression[ch] = b;
            unsigned scaled = 128u * volume[ch] * expression[ch] / 127u;
            weight[ch] = 100u * (scaled * scaled / 16256u) / 16256u;
        } else {
            if (kind == 11 && a == 120)
                for (unsigned i = 0; i < NOTE_RECORDS; ++i)
                    if (notes[i].channel == ch)
                        notes[i].used = 0;
            continue;
        }
        unsigned total = 0;
        for (unsigned i = 0; i < NOTE_RECORDS; ++i)
            if (notes[i].used)
                total += weight[notes[i].channel] * notes[i].weight / 100u;
        if (total > peak)
            peak = total;
    }
    unsigned metric = (peak + 50u) / 100u;
    unsigned channel_floor = __builtin_popcount(melodic);
    if (metric < channel_floor)
        metric = channel_floor;
    return metric ? (int)metric : 1;
}
