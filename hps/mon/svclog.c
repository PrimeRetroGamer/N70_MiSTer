// SPDX-License-Identifier: GPL-3.0-or-later
// The log of executive calls, for diagnostics.
#include "guest.h"

extern uint32_t svc_vec;
extern uint32_t fwd_svc;
extern char svc_stub[];
// EUSER's executive calls
enum { SVC_SEND_RECEIVE = 0xC000BF, SVC_SEND = 0xC00031, SVC_PRINT = 0xC00097 };
static int is_send(uint32_t num) { return num == SVC_SEND_RECEIVE || num == SVC_SEND; }
static uint32_t g_svc_left, g_svc_all, g_svc_armed, g_svc_quiet;

// bit 30 of N70CMD_SVCLOG: start the log (every process) at the next wallet list reply (wallet.c)
void guest_svc_wallet(void)
{
    uint32_t n = g_svc_armed;

    if (!n)
        return;
    g_svc_armed = 0;
    g_svc_left = n;
    g_svc_all = 2u;
    svc_vec = (uint32_t)svc_stub;
    dsb();
    mlog("svc log: armed log starts, %u calls, every process", n);
}

// the guest's SVC vector moved: its calls go there, or past the log first
void svc_log_vector(void)
{
    svc_vec = g_svc_left ? (uint32_t)svc_stub : fwd_svc;
}

// executive-call log (N70CMD_SVCLOG): calls whose caller is RAM-loaded code
// (0xF0000000 up: midp2.exe, DLLs from ROFS) directly or one level up (the user lr past an EUSER stub)
void guest_svc_log(uint32_t n)
{
    if (n & 0x40000000u) {
        g_svc_armed = n & 0x3FFFFFFFu;
        mlog("svc log: armed for the next wallet list reply");
        return;
    }
    g_svc_all = n >> 31;            // bit 31: every caller, not only RAM-loaded code (instruction-memory barriers
    g_svc_left = n & 0x7FFFFFFFu;   // still only from RAM code: the JIT makes thousands)
    g_svc_quiet = 0;
    if (g_svc_all && (n & 0x10000000u)) {  // bit 28 (with 31): also skip 0x80, 0x81, 0x4D, ~75% of all calls
        g_svc_quiet = 1;
        g_svc_left = n & 0x0FFFFFFFu;
    }
    if (n & 0x20000000u) {          // bit 29: only Send/SendReceive (any process) with a path or file name argument
        g_svc_all = 3u;
        g_svc_left = n & 0x1FFFFFFFu;
    }
    n = g_svc_left;
    svc_vec = n ? (uint32_t)svc_stub : fwd_svc;
    dsb();
    mlog("svc log: next %u calls from RAM code", n);
}

// An EKA1 descriptor (word 0: length | type << 28): where its *n characters are, 0 if it isn't one
static uint32_t desc_text(uint32_t va, uint32_t *n)
{
    int ok = 1;
    uint32_t w0 = gva_rd32(va, &ok), data = 0;

    *n = w0 & 0x0FFFFFFFu;
    switch (w0 >> 28) {
    case 0:                                 // TBufC
        data = va + 4u;
        break;
    case 1:                                 // TPtrC
        data = gva_rd32(va + 4u, &ok);
        break;
    case 2:                                 // TPtr
        data = gva_rd32(va + 8u, &ok);
        break;
    case 3:                                 // TBuf
        data = va + 8u;
        break;
    case 4:                                 // TPtr to an HBufC
        data = gva_rd32(va + 8u, &ok) + 4u;
        break;
    }
    return ok ? data : 0;
}

// character i of 8 or 16 bit text
static uint32_t guest_char(uint32_t data, uint32_t i, int wide, int *ok)
{
    uint32_t at = data + (wide ? 2u * i : i);

    return gva_rd32(at & ~3u, ok) >> ((at & 3u) * 8u) & (wide ? 0xFFFFu : 0xFFu);
}

static void printable(char *out, uint32_t size, uint32_t data, uint32_t n, int wide)
{
    uint32_t i, c;
    int ok = 1;

    for (i = 0; i < n && i < size - 1u && ok; i++) {
        c = guest_char(data, i, wide, &ok);
        out[i] = c >= 0x20u && c < 0x7Fu ? (char)c : '.';
    }
    out[i] = 0;
}

// RDebug::Print's text
static void log_desc(uint32_t va)
{
    char out[161];
    uint32_t n, data = desc_text(va, &n);

    if (!data) {
        mlog("rdebug: <desc at %08x>", va);
        return;
    }
    printable(out, sizeof out, data, n, 1);
    mlog("rdebug: %s", out);
}

// a client-server message's four argument words; those that look like descriptors are shown as text, 8 and 16 bit
static void log_msg_args(uint32_t pa)
{
    uint32_t a[4], k, n, data, i;
    char t8[65], t16[65];
    int ok = 1;

    for (k = 0; k < 4u; k++)
        a[k] = gva_rd32(pa + 4u * k, &ok);
    if (!ok)
        return;
    mlog("  args %08x %08x %08x %08x", a[0], a[1], a[2], a[3]);
    for (k = 0; k < 4u; k++) {
        if ((a[k] & 3u) || a[k] < 0x00400000u)
            continue;
        data = desc_text(a[k], &n);
        if (!data || !n || n > 0x10000u)
            continue;
        printable(t8, sizeof t8, data, n, 0);
        printable(t16, sizeof t16, data, n, 1);
        mlog("  arg%u len %u: \"%s\" / \"%s\"", k, n, t8, t16);
        if (n <= 64u) {
            uint32_t v[12];

            for (i = 0; i < 12u; i++)
                v[i] = gva_rd32(((data + 3u) & ~3u) + 4u * i, &ok);
            mlog("  arg%u words: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", k, v[0], v[1], v[2],
                 v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11]);
        }
    }
}

// a message argument block holds a descriptor whose 8 or 16 bit text looks like a path or file name ('\' or '/',
// or a '.' followed by a letter)
static int msg_has_path(uint32_t pa)
{
    uint32_t a, k, n, data, i, c, prev;
    int ok, wide;

    for (k = 0; k < 4u; k++) {
        ok = 1;
        a = gva_rd32(pa + 4u * k, &ok);
        if (!ok)
            return 0;
        if ((a & 3u) || a < 0x00400000u)
            continue;
        data = desc_text(a, &n);
        if (!data || n < 3u || n > 0x400u)
            continue;
        for (wide = 0; wide < 2; wide++) {
            ok = 1;
            prev = 0;
            for (i = 0; i < n && i < 128u && ok; i++) {
                c = guest_char(data, i, wide, &ok);
                if (c == '\\' || c == '/' || (prev == '.' && (c | 0x20u) >= 'a' && (c | 0x20u) <= 'z' && i > 1u))
                    return 1;
                prev = c;
            }
        }
    }
    return 0;
}

// after the last call asked for, calls go straight to the phone again
static void log_ends(void)
{
    if (g_svc_left)
        return;
    svc_vec = fwd_svc;
    mlog("svc log: done");
}

uint32_t trap_svc_c(struct frame *f)
{
    int thumb = (f->spsr & PSR_T) != 0, ok;
    uint32_t ret = f->lr, num, ulr, usp, gm = f->spsr & PSR_MODE;

    g_f = f;
    num = guest_fetch(ret - (thumb ? 2u : 4u), thumb, &ok) & (thumb ? 0xFFu : 0xFFFFFFu);
    ulr = gr_get(MODE_USR, 14);
    usp = gr_get(MODE_USR, 13);
    if (num == SVC_PRINT)
        log_desc(f->r[1]);          // RDebug::Print, from anyone, while the log is on
    if (g_svc_all == 3u) {
        if (g_svc_left && is_send(num) && msg_has_path(f->r[2])) {
            g_svc_left--;
            mlog("svc %06x r0 %08x r1 %08x ret %08x ulr %08x usp %08x", num, f->r[0], f->r[1], ret, ulr, usp);
            log_msg_args(f->r[2]);
            log_ends();
        }
        return 1;
    }
    // all mode: calls from moving processes (EKA1 runs them at low addresses: apps, midp2; the fixed servers
    // live at 0x8xxxxxxx), without the busiest trivial ones
    if (g_svc_left && (ret >= 0xF0000000u || ulr >= 0xF0000000u ||
                       (g_svc_all && (g_svc_all == 2u || usp < 0x40000000u) && num != 0x8000CCu && num != 0x6Cu &&
                        num != 0x8Du && num != 0x8Eu &&
                        num != 0x72u && num != 0x73u &&
                        num != 0x80006Eu &&     // the time read: Java's idle loop makes one every few us
                        (!g_svc_quiet || (num != 0x80u && num != 0x81u && num != 0x4Du))))) {
        int pok = 1;
        // pt: the guest L1 entry for usp's megabyte. Moving processes all run at the same low VAs; this tells
        // them apart (each has its own coarse table there)
        uint32_t pt = gpa_rd32((g_cp.ttbr & 0xFFFFC000u) + (usp >> 20) * 4u, &pok);

        g_svc_left--;
        mlog("svc %06x r0 %08x r1 %08x r2 %08x r3 %08x ret %08x ulr %08x usp %08x m %x pt %08x", num, f->r[0],
             f->r[1], f->r[2], f->r[3], ret, ulr, usp, gm, pok ? pt : 0u);
        if (g_svc_all && is_send(num))
            log_msg_args(f->r[2]);      // SendReceive / Send: r1 function, r2 the argument block
        log_ends();
    }
    return 1;
}
