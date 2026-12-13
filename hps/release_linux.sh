#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the Linux controller, helpers and MiSTer_n70, then copy them into hps/build.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_LINUX_OUT:-$here/build}
deps=$out/deps    # sources fetched at pinned versions, and what is built from them
N70_OUT=$out bash "$here/ctl/build.sh"
N70_OUT=$out bash "$here/ctl/build_aud.sh"     # also minimp3, FAAD2, OpenCORE AMR and the FFmpeg source
N70_OUT=$out bash "$here/ctl/build_video.sh"
N70_OUT=$out bash "$here/ctl/build_net.sh"

# n70midid: NeoBAE, and an audio-only FFmpeg of its own
if [ ! -d "$deps/NeoBAE" ]; then
    git clone -q https://github.com/zefie/miniBAE.git "$deps/NeoBAE"
    git -C "$deps/NeoBAE" -c advice.detachedHead=false checkout -q 5ab1df2def1a7df0008b90d918d27187cac6aefc
    git -C "$deps/NeoBAE" submodule update -q --init --recursive
fi
sh "$here/midi/build_ffmpeg.sh" "$deps/ffmpeg-7.1.5" "$deps/ffmpeg-audio" "$deps/amr-arm"
sh "$here/midi/build.sh" "$deps/NeoBAE" "$deps/neobae-arm" "$deps/ffmpeg-7.1.5" "$deps/ffmpeg-audio" "$deps/amr-arm"

mkdir -p "$here/build"
N70_MAIN_WORK=$out/main bash "$here/main/build.sh"
if [ "$out" != "$here/build" ]; then
    for f in n70ctl n70aud n70vid n70net; do cp "$out/$f" "$here/build/"; done
fi
cp "$deps/neobae-arm/n70midid" "$here/build/"
