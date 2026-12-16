# SPDX-License-Identifier: GPL-3.0-or-later
# Build n70ctl for MiSTer Linux (armhf). Needs arm-linux-gnueabihf-gcc (on Windows: in WSL).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_OUT:-$(cd "$here/.." && pwd)/build}
cc=${N70_LINUX_CC:-arm-linux-gnueabihf-gcc}
mkdir -p "$out"
$cc -O2 -Wall -Wextra -std=gnu11 -static -o "$out/n70ctl" "$here/n70ctl.c" "$here/cpu1.c" \
    "$here/nand_store.c" "$here/card.c" "$here/card_store.c" "$here/n70_fat.c"
ls -l "$out/n70ctl"
