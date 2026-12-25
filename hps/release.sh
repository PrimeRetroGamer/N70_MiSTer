#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build every binary, assemble releases/ in the SD card's layout and pack it into
# releases/N70_MiSTer_<date>.zip:
#   releases/_Phone/N70_<date>.rbf   releases/MiSTer_n70   releases/games/N70/{bin/, firmware/, memcard/}
# Windows: run from Git Bash; the monitor is built with devkitARM, the Linux programs in WSL (Ubuntu-24.04).
# Needs:
#   fpga/output_files/N70.rbf          the core, built with Quartus first
#   N70_LINUX_OUT                      Linux build directory, without spaces in its path (default hps/build);
#                                      the other sources are fetched into its deps/
#   N70_MAIN_TC, N70_MAIN_GIT          for MiSTer_n70 (hps/main/build.sh)
# N70_DATE overrides the date in the core's file name.
# Publish the binaries together with the source archive hps/release_sources.sh makes (GPL and LGPL require it).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/.." && pwd)
rel=$root/releases
date=${N70_DATE:-$(date +%Y%m%d)}
rbf=$root/fpga/output_files/N70.rbf
die() { echo "release.sh: $*" >&2; exit 1; }

if [ "${1:-}" = linux ]; then       # the Linux half: the controller, the helpers and MiSTer_n70, into hps/build
    out=${N70_LINUX_OUT:-$here/build}
    deps=$out/deps    # sources fetched at pinned versions, and what is built from them
    N70_OUT=$out bash "$here/ctl/build.sh"
    N70_OUT=$out bash "$here/dec/build.sh"         # also minimp3, FAAD2, OpenCORE AMR and the FFmpeg source
    N70_OUT=$out bash "$here/net/build.sh"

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
    exit
fi
[ -f "$rbf" ] || die "no $rbf: build the core first"
for f in $(git -C "$root" ls-files fpga); do
    if [ "$root/$f" -nt "$rbf" ]; then die "$f is newer than the core: build it again"; fi
done

PATH=/c/devkitPro/devkitARM/bin:$PATH bash "$here/mon/build.sh"
if command -v arm-linux-gnueabihf-gcc >/dev/null; then
    bash "$here/release.sh" linux
else
    # the N70_* values are WSL paths: Git Bash must not turn them into Windows paths on the way
    MSYS2_ENV_CONV_EXCL='*' MSYS2_ARG_CONV_EXCL='*' WSLENV=N70_LINUX_OUT:N70_MAIN_TC:N70_MAIN_GIT \
        wsl -d "${N70_WSL:-Ubuntu-24.04}" -- \
        bash -c "cd \"\$(wslpath '$(cygpath -m "$here")')\" && bash release.sh linux"
fi

rm -rf "$rel"/_* "$rel"/MiSTer_* "$rel/games"    # the archives of earlier releases stay
mkdir -p "$rel/_Phone" "$rel/games/N70/bin" "$rel/games/N70/firmware" "$rel/games/N70/memcard"
cp "$rbf" "$rel/_Phone/N70_$date.rbf"
cp "$here/build/MiSTer_n70" "$rel/"
for f in n70mon.bin n70ctl n70aud n70vid n70midid n70net; do cp "$here/build/$f" "$rel/games/N70/bin/"; done
for f in n70fw.py fpsx.py xzip.py mkpatch.py; do cp "$root/tools/$f" "$rel/games/N70/bin/"; done
: >"$rel/games/N70/memcard/.keep"  # the memory card folder (dot files are not on the card)
: >"$rel/games/N70/firmware/.keep" # where the RM84 package files go
# the notices and license texts travel with the binaries (NOTICE.md links into LICENSES/)
mkdir -p "$rel/games/N70/licenses"
cp "$root/LICENSE" "$root/NOTICE.md" "$rel/games/N70/licenses/"
cp -r "$root/LICENSES" "$rel/games/N70/licenses/"
(cd "$rel" && find _* MiSTer_* games -type f ! -name .keep | sort | xargs md5sum)
# the release archive: unpacked onto the SD card as it is
zip=$rel/N70_MiSTer_$date.zip
py=$(command -v python || command -v python3) || die "python is needed to pack $zip"
(cd "$rel" && "$py" -m zipfile -c "$zip" _Phone MiSTer_n70 games)
ls -l "$zip"
