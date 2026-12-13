#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Make the files the N70 core boots from out of two RM-84 V 5.1003.3.0.1 package files.

Reads DIR/RM84_51003301.C0 and DIR/RM84_51003301.V04 or .V05, checks them, runs fpsx.py, xzip.py and mkpatch.py
(next to this script) in DIR/.n70fw, checks the results, sets keypad tones off in the factory General
profile and moves ape.bin, core.rom and n70patch.bin into DIR. n70ctl runs it on the MiSTer the first time the core is loaded; on a PC it does the same.

usage: n70fw.py DIR
exit: 0 done, 2 package files missing, 3 package files are not the expected ones, 4 a step failed
"""
import hashlib, os, shutil, subprocess, sys

C0 = ('RM84_51003301.C0', 30833821, 'b74582bd8052906ae9d7b22a53b6b01a86b574fb11493da70a3099bc4776af4f')
# The variant file holds the languages and regional content, and where two of its files land in ape.bin (below)
# depends on it. V04 (Baltic) is taken if both are there.
VARIANTS = {
    'RM84_51003301.V04': {
        'input': (11386933, '17d69d4c799773afd91464a19ca8c37bd367dcca7b2a2bb6a5d1be0f6f3d70eb'),
        'ape': (39540736, 'a855a47723a76b3db5cfb50e6a9fea0a3fd64caa6b784f1ad8b4ef0bdd6dc728'),
        'general': 0x21BA4D0, 'shared': 0x21B8194,
    },
    'RM84_51003301.V05': {
        'input': (12224455, 'e6893e9f19fd1a93e0b36136fa89d61c174233bb29328fe1f6cd15051337e190'),
        'ape': (40376320, '368a442dcae20e08c21489ae960627d77fde9b1f56d11ca5cc17fce9c8ef3362'),
        'general': 0x2270C00, 'shared': 0x226E8C4,
    },
}
OUTPUTS = {  # the same for both variants; ape.bin is in VARIANTS
    'core.rom': (11014144, '406f529127b9398ca9a34866fa19e5d4331adf3b9e13dac197e1e1ced749e3d0'),
    'n70patch.bin': (17220, 'bd1bd83e9b27e2402856437019cbcfb0b77b4d4b168ad7cf05bdef21ce213ac9'),
}
# Z:\System\Data\Profiles\Profile0.dat, the factory General profile, in ape.bin: the tone settings block follows
# its third tone name (ringing type u32, keypad volume u32 at +0x10C: 0 off, 1-3 levels), and the file ends in
# a CRC-CCITT (Mem::Crc) of the bytes before it, little endian. Z:\System\shareddata\100058FA.ini, the profile
# engine's shared data (UTF-16), copies the active profile's tones; the key sounds follow its KeyVolume until a
# profile is activated. Both get keypad tones off, so a new phone starts without them.
GENERAL_SIZE = 0x204
GENERAL_KEYPAD = 0x10C
SHARED_KEYVOLUME = 0x4A            # offset of the value's line in the shared data file
KEYVOLUME = 'KeyVolume='.encode('utf-16le')


def crc_ccitt(data):
    c = 0
    for x in data:
        c ^= x << 8
        for _ in range(8):
            c = (c << 1 ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def keypad_tones_off(ape, general, shared):
    with open(ape, 'r+b') as f:
        f.seek(general)
        p = bytearray(f.read(GENERAL_SIZE))
        if p[GENERAL_KEYPAD:GENERAL_KEYPAD + 4] != b'\x02\0\0\0' or \
                crc_ccitt(p[:-2]) != int.from_bytes(p[-2:], 'little'):
            raise OSError('ape.bin: the General profile is not the factory one')
        p[GENERAL_KEYPAD:GENERAL_KEYPAD + 4] = bytes(4)
        p[-2:] = crc_ccitt(p[:-2]).to_bytes(2, 'little')
        f.seek(shared + SHARED_KEYVOLUME)
        if f.read(len(KEYVOLUME) + 2) != KEYVOLUME + '2'.encode('utf-16le'):
            raise OSError('ape.bin: the profile shared data is not the factory one')
        f.seek(general)
        f.write(p)
        f.seek(shared + SHARED_KEYVOLUME + len(KEYVOLUME))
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


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 1
    d = sys.argv[1]
    pack = next((n for n in VARIANTS if os.path.isfile(os.path.join(d, n))), None)
    if pack is None:
        print(f'{d}: no variant file ({" or ".join(VARIANTS)})')
        return 2
    variant = VARIANTS[pack]
    for name, size, sha in (C0, (pack, *variant['input'])):
        path = os.path.join(d, name)
        if not os.path.isfile(path):
            print(f'{path}: missing')
            return 2
        if not matches(path, size, sha):
            print(f'{path}: not the V 5.1003.3.0.1 file (size or SHA-256 differs)')
            return 3
    work = os.path.join(d, '.n70fw')
    shutil.rmtree(work, ignore_errors=True)
    try:
        step('fpsx.py', 'extract', work, os.path.join(d, C0[0]), os.path.join(d, pack))
        step('xzip.py', 'unpack', os.path.join(work, 'ape.bin'), os.path.join(work, 'core.rom'))
        step('mkpatch.py', os.path.join(work, 'core.rom'), os.path.join(work, 'n70patch.bin'))
        outputs = {'ape.bin': variant['ape'], **OUTPUTS}
        for name, (size, sha) in outputs.items():
            if not matches(os.path.join(work, name), size, sha):
                print(f'{name}: result differs from the expected file')
                return 4
        keypad_tones_off(os.path.join(work, 'ape.bin'), variant['general'], variant['shared'])
        for name in outputs:
            os.replace(os.path.join(work, name), os.path.join(d, name))
    except (OSError, subprocess.CalledProcessError) as e:
        print(f'failed: {e}')
        return 4
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print('ape.bin, core.rom and n70patch.bin ready in', d)
    return 0


if __name__ == '__main__':
    sys.exit(main())
