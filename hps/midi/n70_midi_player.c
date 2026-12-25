// SPDX-License-Identifier: GPL-3.0-or-later
// One MIDI file in NeoBAE: load, start, stop and loops as Java's Player has them.
#include <string.h>
#include "n70_midi_player.h"

static uint32_t be32(const unsigned char *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static int complete_midi(const unsigned char *data, size_t size)
{
    if (size < 14 || memcmp(data, "MThd", 4) || be32(data + 4) != 6 || !(data[12] | data[13]))
        return 0;
    unsigned format = (unsigned)data[8] << 8 | data[9];
    unsigned tracks = (unsigned)data[10] << 8 | data[11];
    if (format > 1 || tracks == 0 || tracks > 128 || (format == 0 && tracks != 1))
        return 0;
    data += 14;
    size -= 14;
    for (unsigned i = 0; i < tracks; i++) {
        if (size < 8 || memcmp(data, "MTrk", 4))
            return 0;
        size_t track = be32(data + 4);
        if (track > size - 8)
            return 0;
        data += 8 + track;
        size -= 8 + track;
    }
    return size == 0;
}

static uint32_t le32(const unsigned char *p)
{
    return (uint32_t)p[3] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[1] << 8 | p[0];
}

static int unpack_rmid(const unsigned char **data, uint32_t *length)
{
    const unsigned char *p = *data;
    uint32_t size = *length;
    if (size < 12 || memcmp(p, "RIFF", 4))
        return 1;
    if (memcmp(p + 8, "RMID", 4) || le32(p + 4) != size - 8)
        return 0;
    p += 12;
    size -= 12;
    const unsigned char *midi = NULL;
    uint32_t midi_length = 0;
    while (size >= 8) {
        uint32_t chunk = le32(p + 4);
        uint32_t padding = chunk & 1u;
        if (chunk > size - 8 || padding > size - 8 - chunk)
            return 0;
        if (!memcmp(p, "data", 4)) {
            if (midi)
                return 0;
            midi = p + 8;
            midi_length = chunk;
        } else if (memcmp(p, "JUNK", 4) && memcmp(p, "PAD ", 4)) {
            // Custom banks and other extensions require the guest controller.
            return 0;
        }
        p += 8 + chunk + padding;
        size -= 8 + chunk + padding;
    }
    if (size || !midi)
        return 0;
    *data = midi;
    *length = midi_length;
    return 1;
}

BAEResult n70_midi_load(struct n70_midi_player *player, BAEMixer mixer,
                       const unsigned char *data, uint32_t length)
{
    if (player->state != N70_MIDI_EMPTY || !data || !unpack_rmid(&data, &length) ||
        !complete_midi(data, length))
        return BAE_PARAM_ERR;
    int voice_metric = n70_midi_voice_metric(data, length);
    if (!voice_metric)
        return BAE_PARAM_ERR;
    BAESong song = BAESong_New(mixer);
    if (!song)
        return BAE_MEMORY_ERR;
    BAEResult result = BAESong_LoadMidiFromMemory(song, data, length, TRUE);
    if (result != BAE_NO_ERROR) {
        BAESong_Delete(song);
        return result;
    }
    *player = (struct n70_midi_player){
        .song = song, .state = N70_MIDI_READY, .loop_count = 1,
        .dynamics = { .gain = N70_MIDI_UNITY }
    };
    BAEMixer_SetMobileDLSMix(mixer, n70_midi_headroom((unsigned)voice_metric),
                            n70_midi_stream_dynamics, &player->dynamics);
    return BAE_NO_ERROR;
}

BAEResult n70_midi_loops(struct n70_midi_player *player, int32_t plays)
{
    if (player->state == N70_MIDI_EMPTY || player->state == N70_MIDI_PLAYING ||
        (plays <= 0 && plays != -1))
        return BAE_PARAM_ERR;
    player->loop_count = plays;
    if (player->state == N70_MIDI_PAUSED)
        player->repeats_left = plays == -1 ? -1 : plays - 1;
    return BAE_NO_ERROR;
}

BAEResult n70_midi_start(struct n70_midi_player *player)
{
    if (player->state == N70_MIDI_EMPTY)
        return BAE_NOT_SETUP;
    if (player->state == N70_MIDI_PLAYING)
        return BAE_NO_ERROR;
    BAEResult result;
    if (player->state == N70_MIDI_PAUSED) {
        result = BAESong_Resume(player->song);
    } else {
        player->dynamics.gain = N70_MIDI_UNITY;
        result = BAESong_Start(player->song, 0);
        player->repeats_left = player->loop_count == -1 ? -1 : player->loop_count - 1;
    }
    if (result == BAE_NO_ERROR)
        player->state = N70_MIDI_PLAYING;
    return result;
}

BAEResult n70_midi_stop(struct n70_midi_player *player)
{
    if (player->state != N70_MIDI_PLAYING)
        return BAE_NO_ERROR;
    BAEResult result = BAESong_Pause(player->song);
    if (result == BAE_NO_ERROR)
        player->state = N70_MIDI_PAUSED;
    return result;
}

BAEResult n70_midi_update(struct n70_midi_player *player)
{
    if (player->state != N70_MIDI_PLAYING)
        return BAE_NO_ERROR;
    BAE_BOOL done = FALSE;
    BAEResult result = BAESong_IsDone(player->song, &done);
    if (result != BAE_NO_ERROR || !done)
        return result;
    if (player->repeats_left) {
        result = BAESong_Start(player->song, 0);
        if (result == BAE_NO_ERROR) {
            if (player->repeats_left > 0)
                player->repeats_left--;
            return result;
        }
    }
    player->state = N70_MIDI_READY;
    player->ended++;
    return result;
}

void n70_midi_close(struct n70_midi_player *player)
{
    if (player->state == N70_MIDI_PLAYING || player->state == N70_MIDI_PAUSED)
        BAESong_Stop(player->song, FALSE);
    if (player->song)
        BAESong_Delete(player->song);
    *player = (struct n70_midi_player){0};
}
