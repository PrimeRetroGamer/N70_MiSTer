#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the pinned, audio-only FFmpeg libraries for n70midid.
set -eu
source_tree=$(cd "$1" && pwd)
build_tree=$2
amr=$(cd "$3" && pwd)
target=${4:-arm}
case "$target" in
    arm) set -- --enable-cross-compile --target-os=linux --arch=arm --cpu=cortex-a9 --cross-prefix=arm-linux-gnueabihf- ;;
    host) set -- --disable-x86asm ;;
    *) echo "expected arm or host" >&2; exit 2 ;;
esac
mkdir -p "$build_tree"
cd "$build_tree"
"$source_tree/configure" "$@" --disable-autodetect --disable-network --disable-everything \
    --disable-programs --disable-doc --disable-debug --disable-avdevice --disable-avfilter \
    --disable-swscale --disable-postproc --disable-encoders --disable-protocols \
    --enable-version3 --enable-libopencore-amrnb --enable-libopencore-amrwb \
    --extra-cflags="-I$amr/include" --extra-ldflags="-L$amr" \
    --enable-demuxer=wav,au,aiff,aac,amr,mp3,mov \
    --enable-decoder=pcm_u8,pcm_s8,pcm_s16le,pcm_s16be,pcm_s24le,pcm_s24be,pcm_s32le,pcm_s32be,pcm_alaw,pcm_mulaw,adpcm_ima_wav,adpcm_ms,adpcm_ima_qt,mp3,mp3float,aac,aac_latm,libopencore_amrnb,libopencore_amrwb \
    --enable-parser=aac,aac_latm,amr,mpegaudio
make -j "${N70_BUILD_JOBS:-6}" libavformat/libavformat.a libavcodec/libavcodec.a libswresample/libswresample.a libavutil/libavutil.a