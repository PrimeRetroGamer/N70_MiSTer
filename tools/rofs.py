#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Symbian ROFS / ROFx (extension ROFS) reader for raw flash images.

Header (little endian, 0x30 bytes):
  char id[4] ("ROFS" core / "ROFx" extension), u8 header_size, u8 reserved,
  u16 format_version, u32 dir_tree_offset, u32 dir_tree_size,
  u32 dir_file_entries_offset, u32 dir_file_entries_size, i64 time,
  u8 ver_major, u8 ver_minor, u16 ver_build, u32 image_size, u32 checksum,
  u32 max_image_size
All offsets are relative to the core ROFS start, also in the ROFx header
(the extension sits at core + 0x13F0000 on the N70).

Directory: u16 struct_size, u8 pad, u8 first_entry_offset,
           u32 file_block_offset, u32 file_block_size, then subdirectory entries
           (struct_size covers them); the files are in the file block.
Entry:     u16 struct_size, u8 uids[16], u8 name_offset, u8 att, u32 size,
           u32 offset, u8 att_extra, u8 name_len, u16 name[name_len]
           (att 0x10 = directory: size/offset point to its directory struct)

The ROFx directory tree is the merged Z: drive: it repeats every core entry
(pointing at core data) and adds the variant's files.

Entry size is the file's logical size. E32 executables compressed with Symbian
deflate (UID 0x101F7AFC at header +0x1C) store fewer bytes: the stored length is
taken as the distance to the next file's data (or the image end).

usage:
  rofs.py ls      IMAGE [--core 0x6F0000] [--ext 0x1AE0000]
  rofs.py extract IMAGE OUTDIR [--core ...] [--ext ...]
     writes OUTDIR/z/... (merged view: the ROFx tree, or the core tree with
     --ext none) and OUTDIR/rofs_files.txt (both trees, with source and flags)
"""
import sys, os, struct, argparse

HDR = struct.Struct('<4sBBHIIIIqBBHIII')


def header(img, at):
    f = HDR.unpack_from(img, at)
    keys = ['id', 'header_size', 'reserved', 'format', 'dir_tree_off', 'dir_tree_size', 'files_off',
            'files_size', 'time', 'ver_major', 'ver_minor', 'ver_build', 'image_size', 'checksum', 'max_size']
    h = dict(zip(keys, f))
    if h['id'] not in (b'ROFS', b'ROFx'):
        raise ValueError(f'no ROFS header at {at:#x}')
    return h


def entries(img, base, start, end):
    p = start
    while p < end:
        size = struct.unpack_from('<H', img, base + p)[0]
        if size == 0 or size == 0xFFFF:
            break
        name_off, att = img[base + p + 18], img[base + p + 19]
        fsize, faddr = struct.unpack_from('<II', img, base + p + 20)
        att_x, nlen = img[base + p + 28], img[base + p + 29]
        n0 = base + p + name_off
        name = img[n0:n0 + 2 * nlen].decode('utf-16le')
        uids = struct.unpack_from('<4I', img, base + p + 2)
        yield dict(name=name, att=att, att_x=att_x, size=fsize, off=faddr, uids=uids)
        p += size


def walk(img, base, dir_off, path=''):
    sz, _pad, first = struct.unpack_from('<HBB', img, base + dir_off)
    fb_off, fb_size = struct.unpack_from('<II', img, base + dir_off + 4)
    for e in entries(img, base, dir_off + first, dir_off + sz):
        if e['att'] & 0x10:
            yield dict(e, path=f'{path}\\{e["name"]}\\', dir=True)
            yield from walk(img, base, e['off'], f'{path}\\{e["name"]}')
    if fb_size:
        for e in entries(img, base, fb_off, fb_off + fb_size):
            yield dict(e, path=f'{path}\\{e["name"]}', dir=False)


def images(img, core, ext):
    out = []
    for tag, at in (('core', core), ('ext', ext)):
        if at is None:
            continue
        h = header(img, at)
        out.append((tag, h, list(walk(img, core, h['dir_tree_off']))))
    return out


def stored_lengths(img, core, imgs):
    """Stored byte count per data offset: min(logical size, gap to next data, image end)."""
    ends = []
    for tag, h, _ in imgs:
        start = core if tag == 'core' else core + h['dir_tree_off'] - h['header_size']
        ends.append((start, start + h['image_size']))
    offs = sorted({e['off'] for _, _, ents in imgs for e in ents if not e['dir']})
    out = {}
    for i, o in enumerate(offs):
        a = core + o
        lim = next((e for s, e in ends if s <= a < e), len(img))
        nxt = core + offs[i + 1] if i + 1 < len(offs) else lim
        out[o] = min(nxt, lim) - a
    return out


def compressed(img, a):
    return img[a + 16:a + 20] == b'EPOC' and struct.unpack_from('<I', img, a + 0x1C)[0] == 0x101F7AFC


def describe(e, img=None, core=0):
    flags = []
    if img is not None and compressed(img, core + e['off']):
        flags.append('deflate')
    if e['att'] & 0x01: flags.append('ro')
    if e['att'] & 0x02: flags.append('hidden')
    if e['att'] & 0x04: flags.append('sys')
    if e['att_x'] != 0xFF: flags.append(f'x{e["att_x"]:02x}')
    return ','.join(flags)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['ls', 'extract'])
    ap.add_argument('image')
    ap.add_argument('outdir', nargs='?')
    ap.add_argument('--core', default='0x6F0000')
    ap.add_argument('--ext', default='0x1AE0000', help="'none' to skip the extension")
    a = ap.parse_args()
    img = open(a.image, 'rb').read()
    core = int(a.core, 0)
    ext = None if a.ext == 'none' else int(a.ext, 0)
    imgs = images(img, core, ext)
    stored = stored_lengths(img, core, imgs)
    lines = []
    for tag, h, ents in imgs:
        files = [e for e in ents if not e['dir']]
        lines.append(f"# {tag}: {h['id'].decode()} format {h['format']:#x}, image size {h['image_size']:#x}, "
                     f"{len(files)} files, logical {sum(e['size'] for e in files)} bytes")
        lines.append('# tree data_addr   logical    stored uid1:uid2:uid3              flags              path')
        for e in files:
            lines.append(f"{tag:4} {e['off'] + core:#010x} {e['size']:9} {stored[e['off']]:9} "
                         f"{e['uids'][0]:08x}:{e['uids'][1]:08x}:{e['uids'][2]:08x} "
                         f"{describe(e, img, core):18} {e['path']}")
    if a.cmd == 'extract':
        tag, h, ents = imgs[-1]                     # merged view: the last (extension) tree
        n = 0
        for e in ents:
            if e['dir']:
                continue
            rel = e['path'].lstrip('\\').replace('\\', os.sep)
            dst = os.path.join(a.outdir, 'z', rel)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            with open(dst, 'wb') as f:
                f.write(img[core + e['off']:core + e['off'] + stored[e['off']]])
            n += 1
        lines.append(f'# extracted {n} files of the {tag} tree to z/')
    text = '\n'.join(lines) + '\n'
    if a.cmd == 'extract':
        os.makedirs(a.outdir, exist_ok=True)
        open(os.path.join(a.outdir, 'rofs_files.txt'), 'w', encoding='utf-8').write(text)
        print('\n'.join(l for l in lines if l.startswith('#')))
    else:
        sys.stdout.write(text)


if __name__ == '__main__':
    main()
