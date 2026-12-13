#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unpack the Nokia BB5 "SOS+XZIP" compressed Symbian core image (N70, RM-84).

How the phone does it (XZIP code at APE flash 0x50400, Thumb routine at +0x7E8,
zlib 1.2.1 inside): the stream starts at the SOS*CORE certificate (APE flash
0x70000). Its first 0x3D0 bytes are copied to the output unchanged, then
inflateInit2(windowBits = -15): a raw deflate stream follows directly.
Output = 0x3D0 stored bytes + inflated data; the certificate field at +0x20
holds (output size - 1). The EKA1 ROM image starts at output offset 0x400
(right after the 0x400-byte certificate) and is linked at iRomBase (0x50000000).

usage:
  xzip.py unpack APE_BIN OUT_ROM [--cert 0x70000]   write the ROM image
  xzip.py ls     ROM                                  list the ROM file tree
"""
import struct, zlib, argparse, hashlib

STORED = 0x3D0
ROM_OFFSET = 0x400


def unpack(ape, cert):
    expect = struct.unpack_from('<I', ape, cert + 0x20)[0] + 1
    z = zlib.decompressobj(-15)
    out = ape[cert:cert + STORED] + z.decompress(ape[cert + STORED:]) + z.flush()
    if not z.eof:
        raise ValueError('deflate stream did not end')
    end = len(ape) - len(z.unused_data)
    if len(out) != expect:
        raise ValueError(f'size {len(out):#x}, certificate says {expect:#x}')
    return out[ROM_OFFSET:], end


HDR = ['iRestartVector', 'pad', 'iTimeLo', 'iTimeHi', 'iRomBase', 'iRomSize', 'iRomRootDirectoryList',
       'iKernDataAddress', 'iKernelLimit', 'iPrimaryFile', 'iSecondaryFile', 'iCheckSum']


def header(rom):
    return {n: struct.unpack_from('<I', rom, 0x7C + 4 * i)[0] for i, n in enumerate(HDR)}


def walk(rom, base):
    u = lambda a: struct.unpack_from('<I', rom, a - base)[0]
    h = header(rom)
    rdl = h['iRomRootDirectoryList']
    for i in range(u(rdl)):
        hw, d = u(rdl + 4 + 8 * i), u(rdl + 8 + 8 * i)
        yield from _dir(rom, base, d, f'[hw {hw:#010x}]', set())


def _dir(rom, base, addr, path, seen):
    if addr in seen:
        return
    seen.add(addr)
    o = addr - base
    size = struct.unpack_from('<I', rom, o)[0]
    p, end = o + 4, o + 4 + size
    while p < end:
        sz, lin = struct.unpack_from('<II', rom, p)
        att, nl = rom[p + 8], rom[p + 9]
        name = rom[p + 10:p + 10 + 2 * nl].decode('utf-16le')
        p = (p + 10 + 2 * nl + 3) & ~3
        full = f'{path}\\{name}'
        if att & 0x10:
            yield full + '\\', att, 0, lin
            yield from _dir(rom, base, lin, full, seen)
        else:
            yield full, att, sz, lin


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest='cmd', required=True)
    p = sp.add_parser('unpack'); p.add_argument('ape'); p.add_argument('out')
    p.add_argument('--cert', default='0x70000', help='SOS*CORE certificate address in the APE image')
    p = sp.add_parser('ls'); p.add_argument('rom')
    a = ap.parse_args()
    if a.cmd == 'unpack':
        ape = open(a.ape, 'rb').read()
        rom, end = unpack(ape, int(a.cert, 0))
        open(a.out, 'wb').write(rom)
        h = header(rom)
        files = [e for e in walk(rom, h['iRomBase']) if not e[0].endswith('\\')]
        print(f'stream {int(a.cert, 0):#x}-{end:#x} -> ROM {len(rom):#x} bytes, md5 {hashlib.md5(rom).hexdigest()}')
        for k, v in h.items():
            if k != 'pad':
                print(f'  {k:24} {v:#010x}')
        print(f'  files                    {len(files)}')
    else:
        rom = open(a.rom, 'rb').read()
        base = header(rom)['iRomBase']
        for name, att, sz, lin in walk(rom, base):
            print(f'{lin:#010x} {sz:9} {att:#04x} {name}')


if __name__ == '__main__':
    main()
