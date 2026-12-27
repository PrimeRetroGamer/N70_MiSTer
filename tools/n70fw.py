#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Make the files the N70 core boots from out of two RM-84 V 5.1003.3.0.1 package files.

Reads DIR/RM84_51003301.C0 and a language pack, DIR/RM84_51003301.V01 to .V29, checks them, runs fpsx.py, xzip.py and
mkpatch.py (next to this script) in DIR/.n70fw, checks the results, sets keypad tones off in the factory General
profile and moves ape.bin, core.rom and n70patch.bin into DIR. n70ctl runs it on the MiSTer the first time the core is
loaded; on a PC it does the same.

usage: n70fw.py DIR
exit: 0 done, 2 package files missing, 3 package files are not the expected ones, 4 a step failed
"""
import glob, hashlib, mmap, os, shutil, signal, subprocess, sys

C0 = ('RM84_51003301.C0', 30833821, 'b74582bd8052906ae9d7b22a53b6b01a86b574fb11493da70a3099bc4776af4f')
PACK = 'RM84_51003301.V[0-9][0-9]'  # the language pack: any of this version's, the first by name if there are several
OUTPUTS = {  # the same with every pack; ape.bin holds the pack
    'core.rom': (11014144, '406f529127b9398ca9a34866fa19e5d4331adf3b9e13dac197e1e1ced749e3d0'),
    'n70patch.bin': (17220, 'bd1bd83e9b27e2402856437019cbcfb0b77b4d4b168ad7cf05bdef21ce213ac9'),
}
FPSX_DAMAGED = 3                    # fpsx.py's exit code

# Z:\System\Data\Profiles\Profile0.dat, the factory General profile, in ape.bin: the tone settings block follows
# its third tone name (ringing type u32, keypad volume u32 at +0x10C: 0 off, 1-3 levels), and the file ends in
# a CRC-CCITT (Mem::Crc) of the bytes before it, little endian. Z:\System\shareddata\100058FA.ini, the profile
# engine's shared data (UTF-16), copies the active profile's tones; the key sounds follow its KeyVolume until a
# profile is activated. Both get keypad tones off, so a new phone starts without them.
GENERAL_SIZE = 0x204
GENERAL_KEYPAD = 0x10C
GENERAL_AFTER = 0x22F2             # where it starts, from the shared data's KeyVolume on: the same in every pack
KEYVOLUME = 'KeyVolume='.encode('utf-16le')

def crc_ccitt(data):
    c = 0
    for x in data:
        c ^= x << 8
        for _ in range(8):
            c = (c << 1 ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c

def keypad_tones_off(ape):
    with open(ape, 'r+b') as f:
        with mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as m:
            keyvolume = m.find(KEYVOLUME + '2'.encode('utf-16le'))
        if keyvolume < 0:
            raise OSError('ape.bin: the profile shared data is not the factory one')
        general = keyvolume + GENERAL_AFTER
        f.seek(general)
        p = bytearray(f.read(GENERAL_SIZE))
        if p[GENERAL_KEYPAD:GENERAL_KEYPAD + 4] != b'\x02\0\0\0' or \
                crc_ccitt(p[:-2]) != int.from_bytes(p[-2:], 'little'):
            raise OSError('ape.bin: the General profile is not the factory one')
        p[GENERAL_KEYPAD:GENERAL_KEYPAD + 4] = bytes(4)
        p[-2:] = crc_ccitt(p[:-2]).to_bytes(2, 'little')
        f.seek(general)
        f.write(p)
        f.seek(keyvolume + len(KEYVOLUME))
        f.write('0'.encode('utf-16le'))

def matches(path, size, sha):
    if os.path.getsize(path) != size:
        return False
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest() == sha

def step(*args):
    tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), args[0])
    print('>', args[0], *args[1:], flush=True)
    subprocess.run([sys.executable, tool] + list(args[1:]), check=True, stdout=subprocess.DEVNULL)

# exFAT keeps folder entries in memory for a while after fsync. Windows has no sync.
sync = getattr(os, 'sync', lambda: None)

def main():
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))   # n70ctl stops: end the running step and clean up
    if len(sys.argv) != 2:
        print(__doc__)
        return 1
    d = sys.argv[1]
    c0 = os.path.join(d, C0[0])
    pack = min(glob.glob(os.path.join(glob.escape(d), PACK)), default=None)
    if not pack or not os.path.isfile(c0):
        print(f'{d}: {C0[0]} or the language pack ({PACK}) is missing')
        return 2
    if not matches(c0, *C0[1:]):
        print(f'{c0}: not the V 5.1003.3.0.1 file (size or SHA-256 differs)')
        return 3
    work = os.path.join(d, '.n70fw')
    shutil.rmtree(work, ignore_errors=True)
    try:
        step('fpsx.py', 'extract', work, c0, pack)
        step('xzip.py', 'unpack', os.path.join(work, 'ape.bin'), os.path.join(work, 'core.rom'))
        step('mkpatch.py', os.path.join(work, 'core.rom'), os.path.join(work, 'n70patch.bin'))
        for name, (size, sha) in OUTPUTS.items():
            if not matches(os.path.join(work, name), size, sha):
                print(f'{name}: result differs from the expected file')
                return 4
        keypad_tones_off(os.path.join(work, 'ape.bin'))
        outputs = ('ape.bin', *OUTPUTS)
        for name in outputs:    # on the card before it has its name: a later start only looks for the names
            with open(os.path.join(work, name), 'rb+') as f:
                os.fsync(f.fileno())
        sync()
        for name in outputs:    # the old one goes first: renamed over it, the MiSTer's exFAT would lose its room
            path = os.path.join(d, name)
            if os.path.exists(path):
                os.remove(path)
            os.replace(os.path.join(work, name), path)
        sync()
    except (OSError, subprocess.CalledProcessError) as e:
        print(f'failed: {e}')
        return 3 if getattr(e, 'returncode', 0) == FPSX_DAMAGED else 4
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print('ape.bin, core.rom and n70patch.bin ready in', d)
    return 0

if __name__ == '__main__':
    sys.exit(main())
