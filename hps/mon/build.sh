# SPDX-License-Identifier: GPL-3.0-or-later
# Build the N70 monitor (bare metal, A9 core 1). Needs arm-none-eabi-gcc (devkitARM works).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_OUT:-$(cd "$here/.." && pwd)/build}
cc=${N70_CC:-arm-none-eabi-gcc}
objcopy=${N70_OBJCOPY:-arm-none-eabi-objcopy}
# Version (16 characters at most, n70st.version): build date and source commit, '+' for uncommitted changes.
rev=$(git -C "$here" rev-parse --short=6 HEAD 2>/dev/null || echo local)
git -C "$here" diff --quiet HEAD -- . ../common 2>/dev/null || rev=$rev+
ver=$(date +%Y%m%d)-$rev
monva=$(echo '#include "n70_platform.h"
MON_VA' | "$cc" -E -P -I"$here/../common" - | tail -1 | tr -d u)
monva=$(printf '0x%08X' $((monva)))
mkdir -p "$out"
"$cc" -mcpu=cortex-a9 -marm -mfloat-abi=soft -mno-unaligned-access -std=gnu99 -O2 -Wall -Wextra -Werror \
    -ffreestanding -fno-tree-loop-distribute-patterns -nostdlib -static \
    -DMON_VERSION="\"$ver\"" -Wl,-T,"$here/link.ld" -Wl,--defsym=MON_VA="$monva" \
    -Wl,--build-id=none -Wl,--no-warn-rwx-segments \
    -o "$out/n70mon.elf" "$here/start.S" "$here/vectors.S" "$here/main.c" "$here/log.c" "$here/guest.c" "$here/io.c" "$here/dev.c" "$here/lcd.c" "$here/ext.c" "$here/mmc.c" "$here/ssi.c" "$here/dsp.c" "$here/cp15.c" "$here/ldst.c" -lgcc
"$objcopy" -O binary "$out/n70mon.elf" "$out/n70mon.bin"
ls -l "$out/n70mon.bin"
