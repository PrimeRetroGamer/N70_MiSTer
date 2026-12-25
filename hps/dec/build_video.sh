# SPDX-License-Identifier: GPL-3.0-or-later
# Build the Linux video decoder and the FFmpeg libraries shared with n70aud.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_OUT:-$(cd "$here/.." && pwd)/build}
prefix=${N70_LINUX_CROSS_PREFIX:-arm-linux-gnueabihf-}
cc=${N70_LINUX_CC:-${prefix}gcc}
version=7.1.5
archive=ffmpeg-$version.tar.xz
digest=de668509caf9e35e3cd162473441fdb29538c6d96ed080292b3cf9e6fc5d558f
src=$out/deps/ffmpeg-$version
build=$out/deps/ffmpeg-arm
mkdir -p "$build"
if [ ! -f "$src/configure" ]; then
    cd "$out/deps"
    if [ ! -f "$archive" ]; then
        curl -fL --retry 2 -o "$archive.part" "https://ffmpeg.org/releases/$archive"
        printf '%s  %s\n' "$digest" "$archive.part" | sha256sum -c -
        mv "$archive.part" "$archive"
    fi
    printf '%s  %s\n' "$digest" "$archive" | sha256sum -c -
    tar -xf "$archive"
fi
cd "$build"
if [ ! -f ffbuild/config.mak ]; then
    "$src/configure" --enable-cross-compile --target-os=linux --arch=arm --cpu=cortex-a9 \
        --cross-prefix="$prefix" --cc="$cc" --disable-autodetect \
        --disable-network --disable-everything --disable-programs --disable-doc --disable-debug \
        --disable-avformat --disable-avdevice --disable-avfilter --disable-swscale --disable-swresample \
        --enable-decoder=h263,mpeg4,rv30,cook
fi
make -j "${N70_JOBS:-4}" libavcodec/libavcodec.a libavutil/libavutil.a
"$cc" -O2 -Wall -Wextra -Werror -static -I"$src" -I"$build" -o "$out/n70vid" "$here/n70vid.c" \
    "$build/libavcodec/libavcodec.a" "$build/libavutil/libavutil.a" -lm -pthread
