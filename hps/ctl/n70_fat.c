// SPDX-License-Identifier: GPL-3.0-or-later
// FAT16 metadata (boot sector, tables, directories) of the memory card image, built from a folder listing.
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "n70_fat.h"

#define CL_BYTES   (N70_CLUSTER_SECTORS * N70CARD_SECTOR)
#define FAT_BYTES  (N70_FAT_SECTORS * N70CARD_SECTOR)
#define FAT_OFF    (N70_FAT_LBA * N70CARD_SECTOR)
#define ROOT_OFF   (N70_ROOT_LBA * N70CARD_SECTOR)
#define ROOT_SLOTS (N70_ROOT_SECTORS * N70CARD_SECTOR / 32u)
#define DATA_OFF   (N70_DATA_LBA * N70CARD_SECTOR)
#define STAMP_DATE 0x2F47u
#define DIR_CHUNK  2048u
#define VOL_LABEL  "N70 CARD   "

// boot code bytes from FreeBSD newfs_msdos, BSD-2-Clause, see LICENSES/BSD-2-Clause-newfs_msdos.txt
static const uint8_t g_boot_head[145] = {
    0xEB, 0x3C, 0x90, 0x42, 0x53, 0x44, 0x20, 0x20, 0x34, 0x2E, 0x34, 0x00, 0x02, 0x04, 0x01, 0x00,
    0x02, 0x00, 0x02, 0x00, 0x00, 0xF0, 0x80, 0x00, 0x20, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x29, 0xF5, 0x14, 0xB4, 0xC4, 0x4E, 0x47, 0x41, 0x47, 0x45,
    0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x46, 0x41, 0x54, 0x31, 0x36, 0x20, 0x20, 0x20, 0xFA, 0x31,
    0xC0, 0x8E, 0xD0, 0xBC, 0x00, 0x7C, 0xFB, 0x8E, 0xD8, 0xE8, 0x00, 0x00, 0x5E, 0x83, 0xC6, 0x19,
    0xBB, 0x07, 0x00, 0xFC, 0xAC, 0x84, 0xC0, 0x74, 0x06, 0xB4, 0x0E, 0xCD, 0x10, 0xEB, 0xF5, 0x30,
    0xE4, 0xCD, 0x16, 0xCD, 0x19, 0x0D, 0x0A, 0x4E, 0x6F, 0x6E, 0x2D, 0x73, 0x79, 0x73, 0x74, 0x65,
    0x6D, 0x20, 0x64, 0x69, 0x73, 0x6B, 0x0D, 0x0A, 0x50, 0x72, 0x65, 0x73, 0x73, 0x20, 0x61, 0x6E,
    0x79, 0x20, 0x6B, 0x65, 0x79, 0x20, 0x74, 0x6F, 0x20, 0x72, 0x65, 0x62, 0x6F, 0x6F, 0x74, 0x0D,
    0x0A,
};

struct node {
    int32_t parent, next, child, last;
    uint32_t cluster, nclus, slots;
    const char *name;
    uint16_t nlen;
    uint8_t u16, is_dir, lfn, sset;
    uint8_t sn[11];
};

struct ctx {
    const struct n70_src_ops *ops;
    void *src;
    const struct n70_sink *sink;
    struct n70_report *rep;
    int n;
    struct node *nd;
    uint8_t *fat;
};

struct dw {
    const struct n70_sink *sink;
    uint64_t off;
    uint64_t left;
    uint32_t fill;
    int err;
    uint8_t buf[DIR_CHUNK];
};

static int fail(struct ctx *c, const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(c->rep->err, sizeof c->rep->err, fmt, ap);
    va_end(ap);
    return -1;
}

uint8_t n70_fat_lfn_sum(const uint8_t name11[11])
{
    uint8_t sum = 0;

    for (int i = 0; i < 11; i++)
        sum = (uint8_t)(((sum & 1) << 7) + (sum >> 1) + name11[i]);
    return sum;
}

static void put16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, v);
    put16(p + 2, v >> 16);
}

static int u8next(const uint8_t *s, size_t n, uint32_t *cp)
{
    uint32_t c = s[0];
    int len, i;

    if (c < 0x80) {
        *cp = c;
        return 1;
    }
    if (c >= 0xC2 && c < 0xE0) {
        len = 2;
        c &= 0x1F;
    } else if (c >= 0xE0 && c < 0xF0) {
        len = 3;
        c &= 0x0F;
    } else if (c >= 0xF0 && c < 0xF5) {
        len = 4;
        c &= 0x07;
    } else {
        return 0;
    }
    if ((size_t)len > n)
        return 0;
    for (i = 1; i < len; i++) {
        if ((s[i] & 0xC0) != 0x80)
            return 0;
        c = (c << 6) | (s[i] & 0x3F);
    }
    if ((len == 3 && (c < 0x800 || (c >= 0xD800 && c < 0xE000))) || (len == 4 && (c < 0x10000 || c > 0x10FFFF)))
        return 0;
    *cp = c;
    return len;
}

static int name_u16(const char *name, size_t len)
{
    size_t i = 0;
    int n = 0;

    if (len == 0 || (len == 1 && name[0] == '.') || (len == 2 && name[0] == '.' && name[1] == '.'))
        return -1;
    while (i < len) {
        uint32_t cp;
        int k = u8next((const uint8_t *)name + i, len - i, &cp);
        if (!k || cp < 0x20 || cp == 0x7F || (cp < 0x80 && strchr("\"*:<>?\\|", (int)cp)))
            return -1;
        n += cp >= 0x10000 ? 2 : 1;
        i += (size_t)k;
    }
    return n > 255 ? -1 : n;
}

int n70_fat_name_ok(const char *name) { return name_u16(name, strlen(name)) >= 0; }

static int to_u16(const char *name, size_t len, uint16_t *out)
{
    size_t i = 0;
    int n = 0;

    while (i < len) {
        uint32_t cp;
        int k = u8next((const uint8_t *)name + i, len - i, &cp);
        i += (size_t)k;
        if (cp >= 0x10000) {
            cp -= 0x10000;
            out[n++] = (uint16_t)(0xD800 + (cp >> 10));
            out[n++] = (uint16_t)(0xDC00 + (cp & 0x3FF));
        } else {
            out[n++] = (uint16_t)cp;
        }
    }
    return n;
}

static int short_char(int c)
{
    return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || (c > 0 && strchr("$%'-_@~!(){}^#&", c));
}

static int up(int c)
{
    return c >= 'a' && c <= 'z' ? c - 32 : c;
}

static int plain83(const char *name, size_t len)
{
    size_t dot = len, ext;

    for (size_t i = 0; i < len; i++)
        if (name[i] == '.') {
            if (dot != len)
                return 0;
            dot = i;
        }
    ext = dot == len ? 0 : len - dot - 1;
    if (dot == 0 || dot > 8 || ext > 3 || (dot != len && ext == 0))
        return 0;
    for (size_t i = 0; i < len; i++)
        if (i != dot && !short_char((unsigned char)name[i]))
            return 0;
    return 1;
}

static void plain_short(const char *name, size_t len, uint8_t sn[11])
{
    size_t dot = len, i;

    memset(sn, ' ', 11);
    for (i = 0; i < len; i++)
        if (name[i] == '.')
            dot = i;
    for (i = 0; i < dot; i++)
        sn[i] = (uint8_t)up((unsigned char)name[i]);
    for (i = dot + 1; i < len; i++)
        sn[8 + i - dot - 1] = (uint8_t)up((unsigned char)name[i]);
}

static void tail_short(const char *name, size_t len, int tail, uint8_t sn[11])
{
    char base[8], ext[3], t[8];
    int nb = 0, ne = 0, tl, keep;
    size_t start = 0, dot = len, i = 0;

    while (start < len && (name[start] == '.' || name[start] == ' '))
        start++;
    for (i = start; i < len; i++)
        if (name[i] == '.')
            dot = i;
    for (i = start; i < len;) {
        uint32_t cp;
        size_t pos = i;
        int k = u8next((const uint8_t *)name + i, len - i, &cp);
        char ch;
        i += (size_t)k;
        if (pos == dot || cp == ' ' || cp == '.')
            continue;
        ch = cp < 0x80 && short_char(up((int)cp)) ? (char)up((int)cp) : '_';
        if (dot != len && pos > dot) {
            if (ne < 3)
                ext[ne++] = ch;
        } else if (nb < 8) {
            base[nb++] = ch;
        }
    }
    if (!nb) {
        base[0] = '_';
        nb = 1;
    }
    tl = snprintf(t, sizeof t, "~%d", tail);
    keep = 8 - tl;
    memset(sn, ' ', 11);
    memcpy(sn, base, (size_t)(nb < keep ? nb : keep));
    memcpy(sn + (nb < keep ? nb : keep), t, (size_t)tl);
    memcpy(sn + 8, ext, (size_t)ne);
}

static void link_child(struct ctx *c, int parent, int node)
{
    struct node *p = &c->nd[parent], *n = &c->nd[node];

    n->parent = parent;
    if (p->last < 0)
        p->child = node;
    else
        c->nd[p->last].next = node;
    p->last = node;
}

static void init_node(struct ctx *c, int node, int parent, const char *name, size_t len, int u16, int is_dir)
{
    struct node *n = &c->nd[node];

    memset(n, 0, sizeof *n);
    n->child = n->last = n->next = -1;
    n->name = name;
    n->nlen = (uint16_t)len;
    n->u16 = (uint8_t)u16;
    n->is_dir = (uint8_t)is_dir;
    n->lfn = !plain83(name, len);      // any lowercase keeps a long name, so the card keeps the folder's case
    link_child(c, parent, node);
}

static int find_entry(struct ctx *c, const char *path)
{
    int lo = 0, hi = c->n - 1;

    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        int d = strcmp(c->ops->entry(c->src, mid)->path, path);
        if (d == 0)
            return mid;
        if (d < 0)
            lo = mid + 1;
        else
            hi = mid - 1;
    }
    return -1;
}

// The tree of the source's entries: sorted, each folder among them and so before what is in it
static int link_all(struct ctx *c)
{
    c->nd[0].child = c->nd[0].last = c->nd[0].next = c->nd[0].parent = -1;
    c->nd[0].is_dir = 1;
    for (int i = 0; i < c->n; i++) {
        const struct n70_entry *e = c->ops->entry(c->src, i);
        int parent = 0;

        if (!memchr(e->path, 0, sizeof e->path) || (i && strcmp(c->ops->entry(c->src, i - 1)->path, e->path) >= 0))
            return fail(c, "source not sorted: %.60s", e->path);
        const char *slash = strrchr(e->path, '/'), *name = slash ? slash + 1 : e->path;
        if (slash) {
            char folder[sizeof e->path];
            memcpy(folder, e->path, (size_t)(slash - e->path));
            folder[slash - e->path] = 0;
            int at = find_entry(c, folder);
            if (at < 0 || at >= i || !c->ops->entry(c->src, at)->is_dir)
                return fail(c, "no folder for: %.60s", e->path);
            parent = 1 + at;
        }
        int u16 = name_u16(name, strlen(name));
        if (u16 < 0)
            return fail(c, "bad name: %.60s", e->path);
        init_node(c, 1 + i, parent, name, strlen(name), u16, e->is_dir);
    }
    return 0;
}

static void emit_short(uint8_t *e, const uint8_t sn[11], int is_dir, uint32_t cluster, uint32_t size)
{
    memset(e, 0, 32);
    memcpy(e, sn, 11);
    e[11] = is_dir ? 0x10 : 0x20;
    put16(e + 16, STAMP_DATE);
    put16(e + 18, STAMP_DATE);
    put16(e + 24, STAMP_DATE);
    put16(e + 26, cluster);
    put32(e + 28, size);
}

static void dw_flush(struct dw *w)
{
    uint32_t bytes = w->left < DIR_CHUNK ? (uint32_t)w->left : DIR_CHUNK;
    if (!w->err && w->sink->write(w->sink->ctx, w->off, w->buf, bytes))
        w->err = 1;
    w->off += bytes;
    w->left -= bytes;
    w->fill = 0;
    memset(w->buf, 0, sizeof w->buf);
}

static void dw_init(struct dw *w, const struct n70_sink *sink, uint64_t off, uint64_t total)
{
    memset(w, 0, sizeof *w);
    w->sink = sink;
    w->off = off;
    w->left = total;
}

static void dw_put(struct dw *w, const uint8_t *e)
{
    memcpy(w->buf + w->fill, e, 32);
    w->fill += 32;
    if (w->fill == sizeof w->buf)
        dw_flush(w);
}

static int dw_end(struct dw *w)
{
    if (w->fill)
        dw_flush(w);
    return w->err ? -1 : 0;
}

static int sn_taken(struct ctx *c, int dir, const uint8_t sn[11])
{
    for (int k = c->nd[dir].child; k >= 0; k = c->nd[k].next)
        if (c->nd[k].sset && memcmp(c->nd[k].sn, sn, 11) == 0)
            return 1;
    return 0;
}

static int assign_shorts(struct ctx *c, int dir)
{
    for (int k = c->nd[dir].child; k >= 0; k = c->nd[k].next) {
        struct node *n = &c->nd[k];
        if (n->lfn)
            continue;
        plain_short(n->name, n->nlen, n->sn);
        if (sn_taken(c, dir, n->sn))
            n->lfn = 1;
        else
            n->sset = 1;
    }
    for (int k = c->nd[dir].child; k >= 0; k = c->nd[k].next) {
        struct node *n = &c->nd[k];
        if (n->sset)
            continue;
        for (int t = 1; t < 1000000; t++) {
            tail_short(n->name, n->nlen, t, n->sn);
            if (!sn_taken(c, dir, n->sn)) {
                n->sset = 1;
                break;
            }
        }
        if (!n->sset)
            return fail(c, "no short name: %.60s", n->name);
    }
    return 0;
}

static int settle_dirs(struct ctx *c)
{
    for (int k = 0; k <= c->n; k++) {
        struct node *d = &c->nd[k];
        if (!d->is_dir)
            continue;
        if (assign_shorts(c, k))
            return -1;
        d->slots = 0;
        for (int q = d->child; q >= 0; q = c->nd[q].next) {
            const struct node *n = &c->nd[q];
            d->slots += 1u + (n->lfn ? ((uint32_t)n->u16 + 12u) / 13u : 0u);
        }
    }
    return 0;
}

static int emit_dir(struct ctx *c, int dir)
{
    struct node *d = &c->nd[dir];
    struct dw w;
    uint8_t e[32];

    if (dir == 0) {
        dw_init(&w, c->sink, ROOT_OFF, ROOT_SLOTS * 32u);
        emit_short(e, (const uint8_t *)VOL_LABEL, 0, 0, 0);
        e[11] = 0x08;
        dw_put(&w, e);
    } else {
        uint32_t up_cl = d->parent == 0 ? 0 : c->nd[d->parent].cluster;
        dw_init(&w, c->sink, DATA_OFF + (uint64_t)(d->cluster - 2) * CL_BYTES, (uint64_t)d->nclus * CL_BYTES);
        emit_short(e, (const uint8_t *)".          ", 1, d->cluster, 0);
        dw_put(&w, e);
        emit_short(e, (const uint8_t *)"..         ", 1, up_cl, 0);
        dw_put(&w, e);
    }
    for (int k = d->child; k >= 0; k = c->nd[k].next) {
        struct node *n = &c->nd[k];
        uint32_t size = n->is_dir ? 0 : c->ops->entry(c->src, k - 1)->size;
        if (n->lfn) {
            uint16_t u[260];
            int len = to_u16(n->name, n->nlen, u);
            int cnt = (len + 12) / 13;
            uint8_t sum = n70_fat_lfn_sum(n->sn);
            static const int pos[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
            for (int q = cnt; q >= 1; q--) {
                memset(e, 0, 32);
                e[0] = (uint8_t)(q | (q == cnt ? 0x40 : 0));
                e[11] = 0x0F;
                e[13] = sum;
                for (int j = 0; j < 13; j++) {
                    int idx = (q - 1) * 13 + j;
                    put16(e + pos[j], idx < len ? u[idx] : idx == len ? 0x0000u : 0xFFFFu);
                }
                dw_put(&w, e);
            }
        }
        emit_short(e, n->sn, n->is_dir, n->cluster, size);
        if (c->ops->entry(c->src, k - 1)->read_only)
            e[11] |= 1;
        dw_put(&w, e);
    }
    return dw_end(&w) ? fail(c, "sink write failed") : 0;
}

static int layout(struct ctx *c)
{
    uint32_t next = 2;
    uint64_t total = 0;

    if (c->nd[0].slots + 1 > ROOT_SLOTS)
        return fail(c, "root directory full");
    for (int k = 1; k <= c->n; k++) {
        struct node *n = &c->nd[k];
        if (!n->is_dir)
            continue;
        n->nclus = ((n->slots + 2) * 32u + CL_BYTES - 1u) / CL_BYTES;
        n->cluster = next;
        next += n->nclus;
        total += n->nclus;
        c->rep->dirs++;
    }
    for (int i = 0; i < c->n; i++) {
        struct node *n = &c->nd[1 + i];
        uint32_t size;
        if (n->is_dir)
            continue;
        size = c->ops->entry(c->src, i)->size;
        n->nclus = (uint32_t)(((uint64_t)size + CL_BYTES - 1u) / CL_BYTES);
        n->cluster = n->nclus ? next : 0;
        next += n->nclus;
        total += n->nclus;
        c->rep->files++;
    }
    const uint32_t capacity = (N70CARD_SECTORS - N70_DATA_LBA) / N70_CLUSTER_SECTORS;
    if (total > capacity)
        return fail(c, "does not fit (%llu KiB over)",
                    (unsigned long long)(total - capacity) * (CL_BYTES / 1024u));
    return 0;
}

static void fill_fat(struct ctx *c)
{
    put16(c->fat, 0xFFF0);
    put16(c->fat + 2, 0xFFFF);
    for (int k = 1; k <= c->n; k++) {
        const struct node *n = &c->nd[k];
        for (uint32_t q = 0; q < n->nclus; q++)
            put16(c->fat + (n->cluster + q) * 2, q + 1 == n->nclus ? 0xFFFFu : n->cluster + q + 1);
    }
}

int n70_fat_folder(const struct n70_src_ops *ops, void *src, const struct n70_sink *sink,
                   int (*map_file)(void *, int, uint64_t), uint32_t volume_id, struct n70_report *rep)
{
    struct ctx c;
    uint8_t *block;
    uint8_t boot[512];
    int rc = -1;

    memset(rep, 0, sizeof *rep);
    memset(&c, 0, sizeof c);
    c.ops = ops;
    c.src = src;
    c.sink = sink;
    c.rep = rep;
    c.n = ops->count(src);
    block = calloc(1, (size_t)(1 + c.n) * sizeof(struct node) + FAT_BYTES);
    if (!block)
        return fail(&c, "out of memory");
    c.nd = (struct node *)block;
    c.fat = block + (size_t)(1 + c.n) * sizeof(struct node);
    if (link_all(&c) || settle_dirs(&c) || layout(&c))
        goto out;
    fill_fat(&c);
    memset(boot, 0, sizeof boot);
    memcpy(boot, g_boot_head, sizeof g_boot_head);
    boot[13] = N70_CLUSTER_SECTORS;
    put32(boot + 32, N70CARD_SECTORS);
    put32(boot + 39, volume_id);
    memcpy(boot + 43, VOL_LABEL, 11);
    boot[510] = 0x55;
    boot[511] = 0xAA;
    if (sink->write(sink->ctx, 0, boot, sizeof boot)) {
        fail(&c, "sink write failed");
        goto out;
    }
    for (int k = 0; k <= c.n; k++)
        if (c.nd[k].is_dir && emit_dir(&c, k))
            goto out;
    for (int i = 0; i < c.n; i++) {
        const struct node *n = &c.nd[1 + i];
        if (!n->is_dir && n->nclus && map_file(src, i, DATA_OFF + (uint64_t)(n->cluster - 2u) * CL_BYTES))
            goto out;
    }
    if (sink->write(sink->ctx, FAT_OFF, c.fat, FAT_BYTES) ||
        sink->write(sink->ctx, FAT_OFF + FAT_BYTES, c.fat, FAT_BYTES)) {
        fail(&c, "sink write failed");
        goto out;
    }
    rc = 0;
out:
    free(block);
    return rc;
}
