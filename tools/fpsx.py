#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Nokia BB5 flash file (.C0 / .Vxx / .UDA, "FPSX") parser.

Layout (reverse engineered from the RM-84 files, big endian):
  0xB2, u32 header_len, header (u32 tlv_count, TLVs), then blocks until EOF.
  Header TLV: u8 type, u8 len (type 0xEE: u16 len), value.
  Block: u8 marker (0x54 / 0x5D), u8 sub, u8 type, u8 desc_len, desc,
         u8 header_cs (= ~sum8 of sub..desc), data[len].
  Block types:
    0x17 code  desc = target[3] xor16[2] flag[1] len[4] addr[4]
    0x2E part  desc = target[3] xor16[2] name[12] len[4] addr[4]   (addr relative to the partition)
    0x27 cert  desc = keyhash[20] name[12] pad[3] xor16[2] len[4] addr[4]
    0x28 keys  desc = keyhash[20] name[12] pad[3] xor16[2] len[4] addr[4] (0xFFFFFFFF) extra[22]
  Data checksum: XOR of big endian 16-bit words.
  Code target[0..2]: 00 00 00 = CMT (cellular modem) flash, 01 01 00 = APE (Symbian) flash.
  Certificates come in two sets per flash (one per signing key); the phone uses
  the set matching its keys. Pick one with --certs.

usage:
  fpsx.py info    FILE...
  fpsx.py extract OUTDIR FILE... [--certs 0|1|none]
     writes per-target raw images (0xFF filled, file offset = flash address
     unless noted in manifest.json), certificates and keys, and manifest.json.
     Several files are merged per target (e.g. .C0 + .V01 -> one APE image).
exit: 0 done, 3 a file is damaged or not an FPSX file
"""
import os, sys, json, struct, argparse, hashlib
from collections import defaultdict, OrderedDict

DAMAGED = 3
TARGETS = {b'\x00\x00\x00': 'cmt', b'\x01\x01\x00': 'ape'}

def xor16(data):
    if len(data) % 2:
        data += b'\0'
    x = 0
    for (w,) in struct.iter_unpack('>H', data):
        x ^= w
    return x

def parse(path):
    d = open(path, 'rb').read()
    if d[0] != 0xB2:
        raise ValueError(f'{path}: not a BB5 flash file (magic {d[0]:#x})')
    hlen = struct.unpack_from('>I', d, 1)[0]
    hdr = d[5:5 + hlen]
    count = struct.unpack_from('>I', hdr, 0)[0]
    tlvs, p = [], 4
    for _ in range(count):
        t = hdr[p]
        if t == 0xEE:
            n = struct.unpack_from('>H', hdr, p + 1)[0]; p += 3
        else:
            n = hdr[p + 1]; p += 2
        tlvs.append((t, hdr[p:p + n])); p += n
    hdr_ok = p == hlen

    blocks, o = [], 5 + hlen
    while o < len(d):
        marker, sub, t, dl = d[o:o + 4]
        if marker not in (0x54, 0x5D):
            raise ValueError(f'{path}: lost block sync at {o:#x}')
        desc = d[o + 4:o + 4 + dl]
        hcs = d[o + 4 + dl]
        b = dict(off=o, marker=marker, sub=sub, type=t, hcs_ok=(~sum(d[o + 1:o + 4 + dl]) & 0xFF) == hcs)
        if t in (0x17, 0x2E):
            b['target'] = TARGETS.get(desc[0:3], desc[0:3].hex())
            b['cs'] = struct.unpack_from('>H', desc, 3)[0]
            b['name'] = desc[5:17].rstrip(b'\0').decode('latin1') if t == 0x2E else None
            b['flag'] = desc[5] if t == 0x17 else None
            b['len'], b['addr'] = struct.unpack_from('>II', desc, dl - 8)
        elif t in (0x27, 0x28):
            b['keyhash'] = desc[0:20].hex()
            b['name'] = desc[20:32].rstrip(b'\0').decode('latin1')
            b['cs'] = struct.unpack_from('>H', desc, 35)[0]
            b['len'], b['addr'] = struct.unpack_from('>II', desc, 37)
            b['extra'] = desc[45:].hex()
        else:
            raise ValueError(f'{path}: unknown block type {t:#x} at {o:#x}')
        start = o + 4 + dl + 1
        b['data'] = d[start:start + b['len']]
        b['cs_ok'] = xor16(b['data']) == b['cs']
        blocks.append(b)
        o = start + b['len']
    return dict(path=path, header_ok=hdr_ok, tlvs=tlvs, blocks=blocks, size=len(d))

def tlv_text(v):
    s = v.rstrip(b'\0')
    if s and all(32 <= c < 127 or c in (9, 10, 13) for c in s):
        return repr(s.decode())
    return v.hex()

def info(f):
    print(f"== {f['path']}  ({f['size']} bytes, header {'ok' if f['header_ok'] else 'BAD'})")
    for t, v in f['tlvs']:
        print(f'   tlv {t:#04x} [{len(v):3}] {tlv_text(v)[:90]}')
    bad = [b for b in f['blocks'] if not (b['cs_ok'] and b['hcs_ok'])]
    print(f"   blocks {len(f['blocks'])}, checksum errors {len(bad)}")
    regions = OrderedDict()
    for b in f['blocks']:
        if b['type'] == 0x17:
            k = ('code', b['target'], f"flag {b['flag']}")
        elif b['type'] == 0x2E:
            k = ('part', b['target'], b['name'])
        else:
            k = ('cert' if b['type'] == 0x27 else 'keys', b['keyhash'][:8], b['name'])
        r = regions.setdefault(k, [1 << 40, 0, 0, 0])
        if b['addr'] != 0xFFFFFFFF:
            r[0] = min(r[0], b['addr']); r[1] = max(r[1], b['addr'] + b['len'])
        r[2] += b['len']; r[3] += 1
    for k, (a, e, n, c) in regions.items():
        rng = f'{a:#010x}-{e:#010x}' if e else '(no address)'
        print(f'   {k[0]:4} {k[1]:8} {k[2]:12} {rng}  {n:#x} bytes in {c} blocks')

def extract(outdir, files, certs):
    os.makedirs(outdir, exist_ok=True)
    images = defaultdict(list)       # target -> [(addr, data, src)]
    manifest = OrderedDict(sources=[], images={}, certs=[], keys=[], warnings=[])
    for f in files:
        bad = sum(1 for b in f['blocks'] if not (b['cs_ok'] and b['hcs_ok']))
        manifest['sources'].append(dict(file=os.path.basename(f['path']), blocks=len(f['blocks'])))
        if bad:
            raise ValueError(f"{f['path']}: {bad} blocks with checksum errors")
        for b in f['blocks']:
            src = os.path.basename(f['path'])
            if b['type'] == 0x17:
                images[b['target']].append((b['addr'], b['data'], src))
            elif b['type'] == 0x2E:
                images[f"{b['target']}_part_{b['name']}"].append((b['addr'], b['data'], src))
            else:
                kind = 'certs' if b['type'] == 0x27 else 'keys'
                sub = os.path.join(outdir, kind, b['keyhash'][:8])
                os.makedirs(sub, exist_ok=True)
                fn = os.path.join(sub, f"{b['name'].replace('*', '_').replace('+', '_')}_{b['addr']:08x}.bin")
                open(fn, 'wb').write(b['data'])
                manifest[kind].append(dict(name=b['name'], keyhash=b['keyhash'], addr=b['addr'], len=b['len'],
                                           file=os.path.relpath(fn, outdir), source=src))
        # certificates live in flash next to the code: place the chosen set
        if certs is not None:
            chosen = choose_cert_set(f['blocks'], certs)
            for b in f['blocks']:
                if b['type'] == 0x27 and b['keyhash'] in chosen:
                    tgt = cert_target(b, f['blocks'])
                    images[tgt].append((b['addr'], b['data'], os.path.basename(f['path']) + f":cert {b['name']}"))

    for tgt, parts in images.items():
        parts.sort(key=lambda p: p[0])
        lo = 0 if tgt in ('cmt', 'ape') else parts[0][0]
        hi = max(a + len(dat) for a, dat, _ in parts)
        img = bytearray(b'\xFF' * (hi - lo))
        overlaps = 0
        prev_end, prev_src = -1, None
        for a, dat, src in parts:
            if a < prev_end:
                overlaps += 1
                manifest['warnings'].append(f'{tgt}: {src} at {a:#x} overlaps {prev_src} (ends {prev_end:#x})')
            img[a - lo:a - lo + len(dat)] = dat
            if a + len(dat) > prev_end:
                prev_end, prev_src = a + len(dat), src
        fn = os.path.join(outdir, f'{tgt}.bin')
        open(fn, 'wb').write(img)
        spans = merge_spans([(a, a + len(dat), src.split(':')[0]) for a, dat, src in parts])
        manifest['images'][tgt] = dict(file=f'{tgt}.bin', base=lo, size=len(img),
                                       md5=hashlib.md5(img).hexdigest(), overlaps=overlaps,
                                       spans=[dict(start=s, end=e, source=src) for s, e, src in spans])
    json.dump(manifest, open(os.path.join(outdir, 'manifest.json'), 'w'), indent=1)
    for tgt, m in manifest['images'].items():
        print(f"{m['file']:28} base {m['base']:#010x} size {m['size']:#010x} md5 {m['md5']} overlaps {m['overlaps']}")
        for s in m['spans']:
            print(f"    {s['start']:#010x}-{s['end']:#010x}  {s['source']}")
    print(f"certs {len(manifest['certs'])}, keys {len(manifest['keys'])}, warnings {len(manifest['warnings'])}")
    for w in manifest['warnings'][:20]:
        print('  !', w)

APE_CERTS = ('X-LOADER', 'SOS')     # components signed for the OMAP (APE) side

def key_targets(blocks):
    """Each signing key signs components of one flash only: APE if it signs the
    OMAP X-Loader or a Symbian (SOS*) component, CMT otherwise."""
    names = defaultdict(set)
    for b in blocks:
        if b['type'] == 0x27:
            names[b['keyhash']].add(b['name'])
    return {k: 'ape' if any(n.startswith(APE_CERTS) for n in ns) else 'cmt' for k, ns in names.items()}

def cert_target(cert, blocks):
    return key_targets(blocks)[cert['keyhash']]

def choose_cert_set(blocks, idx):
    """Per flash target, the idx-th signing key (file order) of its certificates."""
    per = defaultdict(list)
    kt = key_targets(blocks)
    for b in blocks:
        if b['type'] == 0x27 and b['keyhash'] not in per[kt[b['keyhash']]]:
            per[kt[b['keyhash']]].append(b['keyhash'])
    return {hs[idx] for hs in per.values() if idx < len(hs)}

def merge_spans(spans):
    out = []
    for s, e, src in sorted(spans):
        if out and s <= out[-1][1] and out[-1][2] == src:
            out[-1][1] = max(out[-1][1], e)
        else:
            out.append([s, e, src])
    return out

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest='cmd', required=True)
    p = sp.add_parser('info'); p.add_argument('files', nargs='+')
    p = sp.add_parser('extract'); p.add_argument('outdir'); p.add_argument('files', nargs='+')
    p.add_argument('--certs', default='0', help='certificate set to place in the images: 0, 1 or none')
    a = ap.parse_args()
    try:
        files = [parse(x) for x in a.files]
        if a.cmd == 'info':
            for f in files:
                info(f)
        else:
            extract(a.outdir, files, None if a.certs == 'none' else int(a.certs))
    except (ValueError, IndexError, struct.error) as e:     # the last two: it ends in the middle of a block's head
        print(f'damaged, or not a flash file: {e}', file=sys.stderr)
        return DAMAGED
    return 0

if __name__ == '__main__':
    sys.exit(main())
