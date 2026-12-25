// SPDX-License-Identifier: GPL-3.0-or-later
// The modem's secure storage for the phone's wallet (resource 0x41), in shared memory; n70ctl keeps it in a file.
//
// WALLETSECURESTORAGE.DLL (UNIPERTAR via WalletServer) lists the storage at boot (msg 0x08, id 0xFFFFFFFF)
// and, when it is empty, writes a new "DRM entry" (msg 0x04). The store keeps each write request; the list
// reply is the layout of the DLL's parser (0xFF802488 / 0xFF802288 / 0xFF80232C): +0x0A status, +0x0C segment
// count, +0x0D this segment, +0x0F attribute (kept in each entry), +0x10 entry count (u32), then per entry a
// 16-byte header (byte 0 = 0, +4 id, +0x0A name length in bytes) and the UTF-16 name, padded to 4.
// Write request (from +0x0A), as far as known: +0x0E record length (BE u16), +0x10 0xFFFF, +0x12 entry length
// (BE u16), +0x14 the entry as the ROM's decoder (0x50A57DD4) reads it: s8, s8, name length in characters
// (LE u16, at most 25), TTime, UTF-16 name; then the secret (u32 length and data). List entries carry that
// entry.
// The write reply carries the entry's id (u32 at +0x0C, parser 0xFF800F3E), which the phone keeps and looks
// for in later lists; ids are the slot numbers from 0.
#include "mon.h"
#include "modem.h"

enum { WALLET_WRITE = 0x04, WALLET_READ = 0x06, WALLET_LIST = 0x08 };
enum { WALLET_FAILED = 2 };                 // a reply's status (0: done): KErrGeneral in the phone

#define WAL ((volatile struct n70wallet *)MON_VA_OF(PL_WALLET_BASE))

static void put32be(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

// name of a stored write (bytes, UTF-16), 0 if the record is too short
static uint32_t wal_name(volatile const uint8_t *p, uint32_t len, uint32_t *at)
{
    uint32_t nc = (uint32_t)p[0x0C] | (uint32_t)p[0x0D] << 8;

    *at = 0x16u;
    if (len < 0x16u || !nc || 0x16u + 2u * nc > len)
        return 0;
    return 2u * nc;
}

// bytes stored in slot k; 0 if a damaged wallet.bin says more than it holds
static uint32_t slot_len(volatile const struct n70wallet *w, uint32_t k)
{
    uint32_t len = w->slot[k].len;

    return len <= sizeof w->slot[k].d ? len : 0;
}

// replaces the entry of the same name, else adds one
static void wallet_write(volatile struct n70wallet *w, const uint8_t *d, uint32_t n)
{
    uint32_t pl = n - ISI_HEADER, nat, nn, s = w->n, k, j, len, nl, at;
    const uint8_t *record = d + ISI_HEADER;
    uint8_t p[16];

    memset(p, 0, sizeof p);
    nn = wal_name(record, pl, &nat);
    for (k = 0; nn && k < w->n; k++) {
        len = slot_len(w, k);
        nl = wal_name(w->slot[k].d, len, &at);
        if (nl != nn)
            continue;
        for (j = 0; j < nn && w->slot[k].d[at + j] == record[nat + j]; j++)
            ;
        if (j == nn) {
            s = k;
            break;
        }
    }
    if (s < N70WALLET_SLOTS && pl <= sizeof w->slot[0].d) {
        for (j = 0; j < pl; j++)
            w->slot[s].d[j] = record[j];
        w->slot[s].len = pl;
        if (s == w->n)
            w->n = s + 1u;
        w->gen++;
        mlog("ssi: wallet stored entry %u (%u bytes, %u entries)", s, pl, w->n);
    } else {
        p[0] = WALLET_FAILED;
        mlog("ssi: wallet full or record too long (%u bytes)", pl);
    }
    put32be(p + 2, s);
    isi_send(d, ISI_NEXT, p, 16);
}

// one segment with every stored entry's id and name
static void wallet_list(volatile struct n70wallet *w, const uint8_t *d, uint32_t n)
{
    uint8_t p[FRAME_MAX - 16u];
    uint32_t k, j, len, nl, at, o, cnt;

    memset(p, 0, sizeof p);
    p[2] = 1;
    p[3] = 1;
    p[5] = n > 15u ? d[15] : 0;
    o = 10u;
    cnt = 0;
    for (k = 0; k < w->n; k++) {
        len = slot_len(w, k);
        at = 10u;
        nl = len >= 10u ? (uint32_t)w->slot[k].d[8] << 8 | w->slot[k].d[9] : 0;
        if (!nl || at + nl > len || o + 16u + nl + 3u > sizeof p)
            continue;
        put32be(p + o + 4u, k);
        p[o + 10u] = (uint8_t)(nl >> 8);
        p[o + 11u] = (uint8_t)nl;
        for (j = 0; j < nl; j++)
            p[o + 16u + j] = w->slot[k].d[at + j];
        o = 10u + ((o - 10u + 16u + nl + 3u) & ~3u);    // aligned from the first entry (frame +0x14)
        cnt++;
    }
    put32be(p + 6, cnt);
    isi_send(d, ISI_NEXT, p, o < 12u ? 12u : o);
    mlog("ssi: wallet list: %u entries", cnt);
    guest_svc_wallet();
}

// One entry (u32 id at +0x0C): status, the id, then the sub-blocks as written (1: the entry, 2: the secret; parser
// 0xFF8037CC)
static void wallet_read(volatile struct n70wallet *w, const uint8_t *d)
{
    uint32_t id = (uint32_t)d[12] << 24 | (uint32_t)d[13] << 16 | (uint32_t)d[14] << 8 | d[15], j;
    uint32_t len = id < w->n ? slot_len(w, id) : 0;
    uint8_t p[FRAME_MAX - 16u];

    memset(p, 0, sizeof p);
    if (len > 2u) {
        put32be(p + 2, id);
        for (j = 2; j < len; j++)
            p[4u + j] = w->slot[id].d[j];
        isi_send(d, ISI_NEXT, p, 4u + len);
        mlog("ssi: wallet read entry %u (%u bytes)", id, len);
    } else {
        p[0] = WALLET_FAILED;
        isi_send(d, ISI_NEXT, p, 16);
        mlog("ssi: wallet read entry %u: none", id);
    }
}

int wallet_message(const uint8_t *d, uint32_t n)
{
    static const uint8_t ok[16];
    volatile struct n70wallet *w = WAL;
    uint32_t msg = d[9];

    if (w->magic != N70WALLET_MAGIC || w->n > N70WALLET_SLOTS) {
        w->n = 0;
        w->gen = 0;
        w->magic = N70WALLET_MAGIC;
    }
    if (msg == WALLET_WRITE && n > ISI_HEADER) {
        wallet_write(w, d, n);
    } else if (msg == WALLET_LIST) {
        wallet_list(w, d, n);
    } else if (msg == WALLET_READ && n >= 16u) {
        wallet_read(w, d);
    } else {
        // not known yet (0x1A seen): status OK
        isi_dump("wallet req", d, n, msg);
        isi_send(d, ISI_NEXT, ok, sizeof ok);
        mlog("ssi: wallet msg %02x answered with zeros", msg);
    }
    return 1;
}
