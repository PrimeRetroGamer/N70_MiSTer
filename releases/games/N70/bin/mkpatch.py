#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the monitor's CP15 patch list from core.rom.

The guest runs at PL1 on the A9, where CP15 instructions would act on the real
MMU and caches. Every MCR/MRC p15 in kernel-side ROM code is listed here; the
monitor replaces each with BKPT #index and emulates the original on the trap.
Only the bootstrap, ekern.exe, epower.dll, ecust.dll and drivers (.pdd, .ldd,
.ext) are scanned: user-side code cannot run CP15 at all, and in user DLLs the
pattern only ever matches data. In those kernel files only operations an
ARM926EJ-S has are taken, plus everything in SecPdd.pdd (it has code paths for
other TI chips: better a visible trap than a native run).

Second kind, after all CP15 entries: every 'mov<cond> pc, Rm' in ROM code
(1878 sites). On the ARM926 (ARMv5) a data-processing write to pc stays in ARM
state; on the A9 (ARMv7) it interworks, so an odd Rm switches to Thumb. EUSER's
floating-point helpers keep a flag in lr bit 0 ('orrne lr, lr, #1') and return
with 'movcc pc, lr': natively that ran ARM code as Thumb. The monitor rewrites
these as 'bic<cond> pc, Rm, #3', the same as ARMv5 on both. Thumb code cannot
match: the low halfword would be a BL prefix followed by a plain branch.

Output (little-endian words): count, then count x {ROM offset, original word},
the offset with bit 31 set for mov-pc entries.
The list carries original ROM words: keep it out of git (hps/build/ is ignored).

usage: mkpatch.py CORE_ROM OUT.bin [--list]
"""
import bisect, re, struct, sys


def rom_files(rom, base=0x50000000):
    """XIP ROM directory entries (address, size, name), found by scanning for
    TRomEntry records (u32 size, u32 address, u8 attributes, u8 name length,
    UTF-16 name) with a 3-letter extension."""
    out = set()
    ext = rb'\.\x00[A-Za-z0-9]\x00[A-Za-z0-9]\x00[A-Za-z0-9]\x00'
    for m in re.finditer(ext, rom):
        end = m.end()
        for n in range(5, 64):
            s = end - 2 * n
            if s < 10:
                break
            if rom[s - 1] == n and s % 2 == 0:
                size, addr = struct.unpack('<II', rom[s - 10:s - 2])
                if base <= addr < base + len(rom) and 0 < size < 0x400000:
                    out.add((addr, size, rom[s:end].decode('utf-16le', 'replace')))
                    break
    return sorted(out)

KERNEL_FILES = {'ekern.exe', 'epower.dll', 'ecust.dll'}
KERNEL_EXT = ('.pdd', '.ldd', '.ext')
C7_OPS = {(0, 4), (5, 0), (5, 1), (5, 2), (5, 4), (5, 6), (5, 7), (6, 0), (6, 1), (6, 2), (7, 0), (7, 1), (7, 2),
          (8, 2), (10, 1), (10, 2), (10, 3), (10, 4), (13, 1), (14, 1), (14, 2), (14, 3)}


def arm926_op(x):
    crn, crm, op2, op1 = x >> 16 & 15, x & 15, x >> 5 & 7, x >> 21 & 7
    if op1:
        return False
    if crn == 0:
        return crm == 0 and op2 in (0, 1, 2)
    if crn in (1, 2, 3, 5, 6, 10, 13):
        return crm == 0 and op2 in (0, 1)
    if crn == 7:
        return (crm, op2) in C7_OPS
    if crn == 8:
        return crm in (5, 6, 7) and op2 in (0, 1)
    if crn == 9:
        return crm in (0, 1) and op2 in (0, 1)
    return crn == 15


def scan(rom):
    files = sorted(rom_files(rom))
    starts = [f[0] for f in files]
    words = struct.unpack('<%dI' % (len(rom) // 4), rom[:len(rom) // 4 * 4])
    out = []
    for i, x in enumerate(words):
        if (x & 0x0F000F10) != 0x0E000F10 or x >> 28 == 0xF:
            continue
        va = 0x50000000 + 4 * i
        k = bisect.bisect_right(starts, va) - 1
        name = '(bootstrap)' if k < 0 or va >= files[k][0] + files[k][1] else files[k][2]
        low = name.lower()
        if not (name == '(bootstrap)' or low in KERNEL_FILES or low.endswith(KERNEL_EXT)):
            continue
        if arm926_op(x) or low == 'secpdd.pdd':
            out.append((4 * i, x, name))
    return out


MOVPC = 0x80000000


def scan_movpc(rom):
    files = sorted(rom_files(rom))
    starts = [f[0] for f in files]
    words = struct.unpack('<%dI' % (len(rom) // 4), rom[:len(rom) // 4 * 4])
    out = []
    for i, x in enumerate(words):
        if (x & 0x0FFFFFF0) != 0x01A0F000 or x >> 28 == 0xF or (x & 0xF) == 15:
            continue
        va = 0x50000000 + 4 * i
        k = bisect.bisect_right(starts, va) - 1
        if k >= 0 and va >= files[k][0] + files[k][1]:
            continue    # between files: data
        out.append((MOVPC | 4 * i, x, '(bootstrap)' if k < 0 else files[k][2]))
    return out


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    rom = open(sys.argv[1], 'rb').read()
    sites = scan(rom)
    ncp15 = len(sites)
    sites += scan_movpc(rom)
    with open(sys.argv[2], 'wb') as f:
        f.write(struct.pack('<I', len(sites)))
        for off, x, _ in sites:
            f.write(struct.pack('<II', off, x))
    if '--list' in sys.argv:
        for i, (off, x, name) in enumerate(sites):
            print(f'{i:4} {0x50000000 + (off & ~MOVPC):08x} {x:08x} {name}')
    print(f'{ncp15} CP15 sites, {len(sites) - ncp15} mov-pc sites -> {sys.argv[2]}')


if __name__ == '__main__':
    main()
