#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Build n70midid, the accelerated Java audio helper: NeoBAE (patched, no sound-device backend) with the N70
# player, plus the audio-only FFmpeg from build_ffmpeg.sh and OpenCORE AMR (hps/ctl/build_amr.sh).
# usage: build.sh NEOBAE_SRC NEOBAE_BUILD FFMPEG_SRC FFMPEG_BUILD AMR_BUILD
set -eu
source_tree=$1
build_tree=$2
media_source=$3
media_build=$4
amr=$5
patch_dir=$(CDPATH= cd -- "$(dirname "$0")" && pwd)
apply_source_patch() {
    patch_file=$1
    shift
    # The patch files may have Windows line endings in the project checkout.
    sed 's/\r$//' "$patch_file" | git -C "$source_tree" apply --ignore-space-change "$@" -
}
for patch_file in "$patch_dir/neobae-shared-dls.patch" "$patch_dir/neobae-song-close.patch" \
    "$patch_dir/neobae-mobile-mix.patch" "$patch_dir/neobae-envelope-render.patch"; do
    if ! apply_source_patch "$patch_file" --reverse --check 2>/dev/null; then
        apply_source_patch "$patch_file"
    fi
done
cmake -S "$source_tree" -B "$build_tree" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=arm \
    -DCMAKE_C_FLAGS=-DBAE_N70_MIX=1 \
    -DCMAKE_C_COMPILER=arm-linux-gnueabihf-gcc \
    -DCMAKE_CXX_COMPILER=arm-linux-gnueabihf-g++ \
    -DBAE_PLATFORM=Ansi -DBUILD_PLAYBAE=OFF -DBUILD_ZEFIDI=OFF \
    -DBUILD_CLITOOLS=OFF -DBUILD_NBEDITOR=OFF \
    -DBAE_DISABLE_EMBED_PATCHES=ON -DBAE_DISABLE_XMF_SUPPORT=ON \
    -DBAE_DISABLE_RMI_SUPPORT=ON -DBAE_DISABLE_ZMF_SUPPORT=ON \
    -DBAE_DISABLE_LZMA=ON -DBAE_DISABLE_CREATION_API=ON \
    -DBAE_DISABLE_KARAOKE=ON -DBAE_DISABLE_BAESCRIPT=ON -DBAE_DISABLE_PLAYLIST=ON \
    -DBAE_DISABLE_MIDI_HARDWARE=ON -DBAE_DISABLE_RETRO_RINGTONE_SUPPORT=ON \
    -DBAE_DISABLE_NOKIA_PATCH=OFF -DBAE_DISABLE_ADP_SUPPORT=ON \
    -DBAE_DISABLE_WMA_SUPPORT=ON -DBAE_DISABLE_QOA_SUPPORT=ON \
    -DBAE_DISABLE_MP3_ENCODER=ON -DBAE_DISABLE_MP3_DECODER=ON \
    -DBAE_DISABLE_FLAC_ENCODER=ON -DBAE_DISABLE_FLAC_DECODER=ON \
    -DBAE_DISABLE_VORBIS_ENCODER=ON -DBAE_DISABLE_VORBIS_DECODER=ON \
    -DBAE_DISABLE_OPUS_ENCODER=ON -DBAE_DISABLE_OPUS_DECODER=ON \
    -DBAE_DISABLE_SF2_SUPPORT=ON -DBAE_DISABLE_FLUIDLITE=ON
cmake --build "$build_tree" --parallel 6 --target neobae

headers="$source_tree/neobae/src/BAE_Source"
project=$(CDPATH= cd -- "$(dirname "$0")/../.." && pwd)
player_sources=$(dirname "$0")
arm-linux-gnueabihf-gcc -Wall -Wextra -Werror -O2 -static \
    -DX_PLATFORM=X_ANSI -DTRUE=1 -DFALSE=0 \
    -I"$headers/Common" -I"$headers/Platform" -I"$project/hps/common" -I"$player_sources" \
    -I"$media_build" -I"$media_source" \
    "$project/hps/ctl/n70midid.c" "$project/hps/ctl/n70_wav.c" "$project/hps/ctl/n70_media_pcm.c" \
    "$player_sources/rofs_dls.c" "$player_sources/n70_midi_player.c" \
    "$player_sources/n70_midi_mix.c" "$player_sources/n70_midi_metric.c" "$build_tree/libneobae.a" \
    "$media_build/libavformat/libavformat.a" "$media_build/libavcodec/libavcodec.a" \
    "$media_build/libswresample/libswresample.a" "$media_build/libavutil/libavutil.a" \
    "$amr/libopencore-amrnb.a" "$amr/libopencore-amrwb.a" \
    -lm -lpthread -o "$build_tree/n70midid"
