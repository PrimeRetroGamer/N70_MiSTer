# SPDX-License-Identifier: GPL-3.0-or-later
# Build n70aud and n70vid (the Linux audio and video decoders) for MiSTer Linux (armhf, static). Fetches its decoders
# into build/deps on first use: minimp3 (CC0), FAAD2 2.11.1 (GPL-2.0-or-later),
# opencore-amr (Apache-2.0), and FFmpeg (LGPL, Cook audio and video decoders).
# Needs arm-linux-gnueabihf-gcc/g++, git and cmake (on Windows: in WSL).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_OUT:-$(cd "$here/.." && pwd)/build}
deps=$out/deps
cc=${N70_LINUX_CC:-arm-linux-gnueabihf-gcc}
cxx=${N70_LINUX_CXX:-arm-linux-gnueabihf-g++}
mkdir -p "$deps"
cd "$deps"
if [ ! -d minimp3 ]; then
    git clone -q https://github.com/lieff/minimp3.git
    git -C minimp3 checkout -q 48e3a08
fi
[ -d faad2 ] || git clone -q --depth 1 --branch 2.11.1 https://github.com/knik0/faad2.git
if [ ! -d opencore-amr ]; then
    git clone -q https://git.code.sf.net/p/opencore-amr/code opencore-amr
    git -C opencore-amr checkout -q v0.1.6
fi

# FAAD2: static library
if [ ! -f faad2/build-arm/libfaad.a ]; then
    cmake -S faad2 -B faad2/build-arm -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=arm \
        -DCMAKE_C_COMPILER="$cc" -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF -DFAAD_BUILD_CLI=OFF >/dev/null
    cmake --build faad2/build-arm -j"$(nproc)" --target faad >/dev/null 2>&1
fi

o=$deps/amr-arm
if [ ! -f "$o/libopencore-amrnb.a" ] || [ ! -f "$o/libopencore-amrwb.a" ]; then
    bash "$here/build_amr.sh" "$deps/opencore-amr" "$o"
fi

N70_OUT="$out" bash "$here/build_video.sh"
ffsrc=$deps/ffmpeg-7.1.5
ffbuild=$deps/ffmpeg-arm
$cxx -O2 -Wall -Werror -static -o "$out/n70aud" -x c "$here/n70aud.c" -x none \
    -I"$deps/minimp3" -I"$deps/faad2/include" -I"$o/include" -I"$ffsrc" -I"$ffbuild" "$deps/faad2/build-arm/libfaad.a" \
    "$o/libopencore-amrnb.a" "$o/libopencore-amrwb.a" \
    "$ffbuild/libavcodec/libavcodec.a" "$ffbuild/libavutil/libavutil.a" -lm -pthread
ls -l "$out/n70aud"
