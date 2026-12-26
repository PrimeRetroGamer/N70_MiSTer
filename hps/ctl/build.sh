# SPDX-License-Identifier: GPL-3.0-or-later
# Build n70ctl for MiSTer Linux (armhf). Needs arm-linux-gnueabihf-gcc (on Windows: in WSL).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_OUT:-$(cd "$here/.." && pwd)/build}
cc=${N70_LINUX_CC:-arm-linux-gnueabihf-gcc}
mkdir -p "$out"
$cc -O2 -Wall -Wextra -Werror -std=gnu11 -static -o "$out/n70ctl" "$here"/*.c
ls -l "$out/n70ctl"
