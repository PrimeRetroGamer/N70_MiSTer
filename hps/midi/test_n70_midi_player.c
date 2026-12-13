/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "n70_midi_player.h"

extern void BAE_BuildMixerSlice(void *, void *, int32_t, int32_t);
extern int16_t BAE_GetMaxSamplePerSlice(void);

static void advance(struct n70_midi_player *player)
{
    int frames = BAE_GetMaxSamplePerSlice();
    int16_t pcm[1024];
    assert(frames > 0 && frames <= (int)(sizeof pcm / sizeof pcm[0]));
    BAE_BuildMixerSlice(NULL, pcm, frames * (int)sizeof pcm[0], frames);
    assert(n70_midi_update(player) == BAE_NO_ERROR);
}

int main(int argc, char **argv)
{
    assert(argc == 3);
    FILE *input = fopen(argv[2], "rb");
    assert(input);
    unsigned char midi[4096];
    size_t count = fread(midi, 1, sizeof midi, input);
    assert(count > 1 && count < sizeof midi && feof(input) && !ferror(input));
    fclose(input);

    BAEMixer mixer = BAEMixer_New();
    assert(mixer && BAEMixer_Open(mixer, BAE_RATE_24K, BAE_LINEAR_INTERPOLATION,
                                  BAE_USE_16, 64, 8, 64, FALSE) == BAE_NO_ERROR);
    BAEMixer_MakeCurrent(mixer);
    BAEBankLoadInfo bank;
    assert(BAEMixer_LoadBankFromPath(mixer, argv[1], &bank) == BAE_NO_ERROR);
    assert(bank.kind == BAE_BANK_KIND_DLS);

    struct n70_midi_player player = {0};
    assert(n70_midi_start(&player) == BAE_NOT_SETUP);
    assert(n70_midi_load(&player, mixer, midi, (uint32_t)count - 1) == BAE_PARAM_ERR);
    assert(n70_midi_load(&player, mixer, midi, (uint32_t)count) == BAE_NO_ERROR);
    assert(n70_midi_loops(&player, 0) == BAE_PARAM_ERR);
    assert(n70_midi_loops(&player, 2) == BAE_NO_ERROR);
    assert(n70_midi_start(&player) == BAE_NO_ERROR);
    assert(n70_midi_loops(&player, 1) == BAE_PARAM_ERR);

    unsigned iterations = 0;
    while (player.state == N70_MIDI_PLAYING && iterations < 2000) {
        advance(&player);
        iterations++;
    }
    assert(iterations > 800 && iterations < 1600);
    assert(player.state == N70_MIDI_READY && player.ended == 1);
    assert(n70_midi_loops(&player, -1) == BAE_NO_ERROR);
    assert(n70_midi_start(&player) == BAE_NO_ERROR);
    for (unsigned i = 0; i < 1500; i++)
        advance(&player);
    assert(player.state == N70_MIDI_PLAYING && player.ended == 1);

    uint64_t before = 0, after = 0;
    assert(n70_midi_stop(&player) == BAE_NO_ERROR);
    assert(player.state == N70_MIDI_PAUSED);
    assert(BAESong_GetMicrosecondPosition64(player.song, &before) == BAE_NO_ERROR);
    for (unsigned i = 0; i < 50; i++)
        advance(&player);
    assert(BAESong_GetMicrosecondPosition64(player.song, &after) == BAE_NO_ERROR);
    assert(before == after);
    assert(n70_midi_start(&player) == BAE_NO_ERROR);
    for (unsigned i = 0; i < 10; i++)
        advance(&player);
    assert(BAESong_GetMicrosecondPosition64(player.song, &after) == BAE_NO_ERROR);
    assert(before != after);

    n70_midi_close(&player);
    n70_midi_close(&player);
    assert(player.state == N70_MIDI_EMPTY && !player.song);
    BAEMixer_Delete(mixer);
    printf("MIDI lifecycle passed (two plays in %u mixer slices)\n", iterations);
    return 0;
}
