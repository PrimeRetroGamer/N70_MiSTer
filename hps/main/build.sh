#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build MiSTer_n70: Main_MiSTer at the commit in UPSTREAM, plus n70.patch and support/n70.
# Needs git, make and the toolchain Main is built with (Arm GNU 10.2, arm-none-linux-gnueabihf-gcc) on PATH,
# or its bin directory in N70_MAIN_TC. N70_MAIN_GIT can name a local clone of Main_MiSTer to fetch from.
# On Windows: run in WSL.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_OUT:-$(cd "$here/.." && pwd)/build}
work=${N70_MAIN_WORK:-$out/main}
url=$(sed -n 's/^URL=//p' "$here/UPSTREAM")
pin=$(sed -n 's/^COMMIT=//p' "$here/UPSTREAM")
src=${N70_MAIN_GIT:-$url}
[ -n "${N70_MAIN_TC:-}" ] && PATH=$N70_MAIN_TC:$PATH
if ! command -v arm-none-linux-gnueabihf-gcc >/dev/null; then
    echo "build.sh: arm-none-linux-gnueabihf-gcc not found" >&2
    exit 1
fi

case $work in '' | / | *' '*) echo "build.sh: bad work directory '$work'" >&2; exit 1 ;; esac
# Only a work tree this script made is removed: it carries the mark below. Any other directory at that path is
# left alone.
mark=.n70-main-work
if [ -e "$work" ]; then
    [ -f "$work/$mark" ] ||
        { echo "build.sh: $work is not a work tree of this script; choose another N70_MAIN_WORK" >&2; exit 1; }
    rm -rf "$work"
fi
git clone -q --no-checkout "$src" "$work"
touch "$work/$mark"
git -C "$work" -c advice.detachedHead=false checkout -q --detach "$pin"
git -C "$work" apply --unidiff-zero "$here/n70.patch"
mkdir -p "$work/support/n70"
cp "$here/support/n70/n70.h" "$here/support/n70/n70.cpp" "$work/support/n70/"
cp "$here"/../common/n70_{files,keyboard,platform}.h "$work/support/n70/"     # shared with n70ctl and the monitor
make -C "$work" -s -j"$(nproc)"
mkdir -p "$out"
cp "$work/bin/MiSTer" "$out/MiSTer_n70"
ls -l "$out/MiSTer_n70"
