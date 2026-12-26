// SPDX-License-Identifier: GPL-3.0-or-later
// The SSI at guest PA 0x30000000, the link between the phone's processor (APE) and its cellular modem: registers, wake
// lines and frames. The modem itself is modem.c.
#include "mon.h"
#include "dev.h"
#include "ssi.h"
#include "modem.h"

// Registers: the transmitter, the receiver (8 channels each) and the GDD, their DMA (8 channels, GDD_STEP apart)
#define SST             0x0000u
#define SST_BUFSTATE    (SST + 0x10u)
#define SST_LINK_ON     (SST + 0x20u)       // ssi.pdd writes 1 here once the link is configured
#define SST_BUFFERS     (SST + 0x80u)
#define SSR             0x0800u
#define SSR_BUFSTATE    (SSR + 0x10u)
#define SSR_BUFFERS     (SSR + 0x80u)
#define BUFFERS_SIZE    0x20u
#define GDD             0x1800u
#define GDD_STEP        0x40u
#define GDD_SIZE        (8u * GDD_STEP)
enum { GDD_CCR = 0x2, GDD_CICR = 0x4, GDD_CSR = 0x6, GDD_CSSA = 0x8, GDD_CDSA = 0xC, GDD_CEN = 0x10 };
#define CCR_ENABLE      0x80u
#define CSR_BLOCK       0x20u               // block complete
#define IRQ_SSR_CH0     29u                 // IH1
#define IRQ_GDD_CH0     (32u + 95u)         // IH2 95 + n
#define RXN             512u                // words per receive channel
#define OUTQ_N          16u
#define MSG_N           8u
#define EV_N            32u

// The wake lines
#define CAWAKE_BANK     0u                  // to the APE: GPIO1 bit 12, active low
#define CAWAKE_BIT      12u
#define ACWAKE_BANK     3u                  // from it: GPIO4 bit 3
#define ACWAKE_BIT      3u

// Words on channel 0, which run the link: the type is in the top 4 bits. Frames go over channel 3
#define LINK_UP         0x00000000u
#define MODEM_READY     0x10000000u
#define FRAME_WAITS     0x73000000u         // with its length in words and a checksum
#define FRAME_WANTED    0x83000000u         // its receiver is ready
#define FRAME_TAKEN     0xC3000000u
#define FRAME_CHANNEL   3u
#define SETUP_WAIT      8192u               // 250 ms for the APE to ask for the link's setup
#define TYPE(w)         ((w) >> 28)
#define FRAME_CHECK(n)  ((0x73u ^ (n) >> 8 ^ (n)) & 0xFFu)

enum { EV_TO_APE, EV_CAWAKE, EV_NEXT, EV_MESSAGE, EV_SETUP_CHECK, EV_MODEM };

struct ev {
    uint32_t t, kind, a, b;
};

struct sframe {
    uint32_t n;
    uint8_t d[FRAME_MAX];
};

static struct {
    uint32_t r[0x1000];                     // registers, by halfword offset
    uint32_t rx[8][RXN], rx_r[8], rx_w[8];
    uint32_t gdd_csr[8];
    struct { uint32_t on, ch, dst, count; } wait[8];
    uint32_t now, cawake;
    struct ev ev[EV_N];
    uint32_t nev;
    struct sframe outq[OUTQ_N];
    uint32_t oq_r, oq_w;
    struct sframe sending;
    uint32_t has_sending;
    struct sframe msg[MSG_N];                // frames from the APE waiting for the modem
    uint32_t msg_w;
    uint32_t lost;
    uint32_t setup, setup_tries;            // the APE's link setup request came; "modem ready" resends
} g_s;

static void at(uint32_t delay, uint32_t kind, uint32_t a, uint32_t b)
{
    if (g_s.nev >= EV_N) {
        if (!g_s.lost++)
            mlog("ssi: event queue full");
        return;
    }
    g_s.ev[g_s.nev].t = g_s.now + delay;
    g_s.ev[g_s.nev].kind = kind;
    g_s.ev[g_s.nev].a = a;
    g_s.ev[g_s.nev].b = b;
    g_s.nev++;
}

static uint32_t reg(uint32_t off)
{
    return g_s.r[(off >> 1) & 0xFFFu];
}

static uint32_t gdd(uint32_t n, uint32_t k)
{
    return reg(GDD + GDD_STEP * n + k) & 0xFFFFu;
}

static void gdd_done(uint32_t n)
{
    g_s.r[(GDD + GDD_STEP * n + GDD_CCR) >> 1] &= ~CCR_ENABLE;
    g_s.gdd_csr[n] |= CSR_BLOCK;
}

static void gdd_fill(void)
{
    uint32_t n, k, ch;
    uint8_t *p;

    for (n = 0; n < 8; n++) {
        if (!g_s.wait[n].on)
            continue;
        ch = g_s.wait[n].ch;
        if (g_s.rx_w[ch] - g_s.rx_r[ch] < g_s.wait[n].count)
            continue;
        p = guest_pa_ptr(g_s.wait[n].dst, g_s.wait[n].count * 4u);
        for (k = 0; k < g_s.wait[n].count; k++) {
            uint32_t w = g_s.rx[ch][g_s.rx_r[ch]++ % RXN];
            if (p) {
                p[4 * k] = (uint8_t)w;
                p[4 * k + 1] = (uint8_t)(w >> 8);
                p[4 * k + 2] = (uint8_t)(w >> 16);
                p[4 * k + 3] = (uint8_t)(w >> 24);
            }
        }
        if (!p)
            mlog("ssi: gdd%u receive to %08x not in guest RAM", n, g_s.wait[n].dst);
        g_s.wait[n].on = 0;
        gdd_done(n);
    }
}

static void receive(uint32_t ch, uint32_t w)
{
    if (g_s.rx_w[ch] - g_s.rx_r[ch] >= RXN) {
        if (!g_s.lost++)
            mlog("ssi: rx%u overflow", ch);
        return;
    }
    g_s.rx[ch][g_s.rx_w[ch]++ % RXN] = w;
    if (ch)
        gdd_fill();
}

static void set_cawake(uint32_t on)
{
    g_s.cawake = on;
    gpio_input(CAWAKE_BANK, CAWAKE_BIT, on ? 0 : 1);
}

static void next_frame(void)
{
    uint32_t n;

    if (g_s.has_sending || g_s.oq_r == g_s.oq_w)
        return;
    g_s.sending = g_s.outq[g_s.oq_r++ % OUTQ_N];
    g_s.has_sending = 1;
    n = g_s.sending.n / 4u;
    receive(0, FRAME_WAITS | n << 8 | FRAME_CHECK(n));
}

void link_send(const uint8_t *d, uint32_t n)
{
    struct sframe *f;

    if (g_s.oq_w - g_s.oq_r >= OUTQ_N || n > FRAME_MAX - 4u) {
        if (!g_s.lost++)
            mlog("ssi: modem output queue full");
        return;
    }
    f = &g_s.outq[g_s.oq_w++ % OUTQ_N];
    memcpy(f->d, d, n);
    while (n & 3u)
        f->d[n++] = 0;
    f->n = n;
    if (!g_s.has_sending && g_s.oq_w - g_s.oq_r == 1u)
        at(1, EV_NEXT, 0, 0);
}

uint32_t link_room(void)
{
    return OUTQ_N - (g_s.oq_w - g_s.oq_r);
}

uint32_t link_now(void)
{
    return g_s.now;
}

void link_later(uint32_t delay, uint32_t a)
{
    at(delay, EV_MODEM, a, 0);
}

void link_is_set_up(void)
{
    g_s.setup = 1;
}

static void from_ape(uint32_t ch, uint32_t w)
{
    uint32_t type = TYPE(w), n, k;

    if (ch == 0 && type == TYPE(FRAME_WAITS)) {
        n = w >> 8 & 0xFFFFu;
        if ((w & 0xFFu) == FRAME_CHECK(n))
            at(1, EV_TO_APE, 0, FRAME_WANTED);
    } else if (ch == 0 && type == TYPE(FRAME_WANTED) && g_s.has_sending) {
        g_s.has_sending = 0;                        // the APE armed its receive DMA
        for (k = 0; k < g_s.sending.n; k += 4u)
            receive(FRAME_CHANNEL, (uint32_t)g_s.sending.d[k] | (uint32_t)g_s.sending.d[k + 1] << 8 |
                       (uint32_t)g_s.sending.d[k + 2] << 16 | (uint32_t)g_s.sending.d[k + 3] << 24);
        at(2, EV_NEXT, 0, 0);
    } else if (ch == 0 && type == TYPE(FRAME_TAKEN)) {
        at(1, EV_NEXT, 0, 0);
    }
}

static void from_ape_data(const uint8_t *d, uint32_t n)
{
    struct sframe *f = &g_s.msg[g_s.msg_w % MSG_N];

    if (n > FRAME_MAX)
        n = FRAME_MAX;
    memcpy(f->d, d, n);
    f->n = n;
    at(1, EV_TO_APE, 0, FRAME_TAKEN);
    at(3, EV_MESSAGE, g_s.msg_w % MSG_N, 0);
    g_s.msg_w++;
}

static void gdd_start(uint32_t n)
{
    uint32_t src = gdd(n, GDD_CSSA) | gdd(n, GDD_CSSA + 2u) << 16;
    uint32_t dst = gdd(n, GDD_CDSA) | gdd(n, GDD_CDSA + 2u) << 16;
    uint32_t count = gdd(n, GDD_CEN);

    if (dst - (SSI_BASE + SST_BUFFERS) < BUFFERS_SIZE) {
        const uint8_t *p = guest_pa_ptr(src, count * 4u);
        if (p)
            from_ape_data(p, count * 4u);
        else
            mlog("ssi: gdd%u send from %08x not in guest RAM", n, src);
        gdd_done(n);
    } else if (src - (SSI_BASE + SSR_BUFFERS) < BUFFERS_SIZE) {
        g_s.wait[n].on = 1;
        g_s.wait[n].ch = (src - SSI_BASE - SSR_BUFFERS) >> 2;
        g_s.wait[n].dst = dst;
        g_s.wait[n].count = count;
        gdd_fill();
    }
}

void ssi_reset(void)
{
    memset(&g_s, 0, sizeof g_s);
    modem_reset();
    gpio_input(CAWAKE_BANK, CAWAKE_BIT, 1);
}

void ssi_tick(uint32_t n)
{
    struct ev due[EV_N];
    uint32_t nd = 0, i, k = 0;

    g_s.now += n;
    modem_tick();
    for (i = 0; i < g_s.nev; i++) {
        if ((int32_t)(g_s.ev[i].t - g_s.now) <= 0)
            due[nd++] = g_s.ev[i];
        else
            g_s.ev[k++] = g_s.ev[i];
    }
    g_s.nev = k;
    for (i = 0; i < nd; i++) {
        switch (due[i].kind) {
        case EV_TO_APE: receive(due[i].a, due[i].b); break;
        case EV_CAWAKE: set_cawake(due[i].a); break;
        case EV_NEXT: next_frame(); break;
        case EV_MESSAGE: modem_message(g_s.msg[due[i].a].d, g_s.msg[due[i].a].n); break;
        case EV_MODEM: modem_event(due[i].a); break;
        case EV_SETUP_CHECK:
            // the APE answers "modem ready" with its link setup request within ms: if it has not, say it
            // again, a few times
            if (!g_s.setup && g_s.setup_tries++ < 5u) {
                mlog("ssi: no link setup request yet, modem ready again (#%u)", g_s.setup_tries);
                receive(0, LINK_UP);
                at(2, EV_TO_APE, 0, MODEM_READY);
                at(SETUP_WAIT, EV_SETUP_CHECK, 0, 0);
            }
            break;
        }
    }
}

uint64_t ssi_next(void)
{
    uint32_t i, best = 0xFFFFFFFFu, d;

    for (i = 0; i < g_s.nev; i++) {
        d = (int32_t)(g_s.ev[i].t - g_s.now) > 0 ? g_s.ev[i].t - g_s.now : 1u;
        if (d < best)
            best = d;
    }
    return g_s.nev ? best : ~0ull;
}

// interrupt levels, ORed into m[line >> 5] (line: IH1 0-31, 32 + IH2 line)
void ssi_levels(uint32_t *m)
{
    uint32_t n, line;

    if (g_s.rx_w[0] != g_s.rx_r[0])
        m[IRQ_SSR_CH0 >> 5] |= 1u << (IRQ_SSR_CH0 & 31u);
    for (n = 0; n < 8; n++) {
        line = IRQ_GDD_CH0 + n;
        if (g_s.gdd_csr[n] & reg(GDD + GDD_STEP * n + GDD_CICR))
            m[line >> 5] |= 1u << (line & 31u);
    }
}

void ssi_gpio(uint32_t bank, uint32_t old, uint32_t now)
{
    if (bank == ACWAKE_BANK && ((old ^ now) >> ACWAKE_BIT & 1u)) {
        if ((now >> ACWAKE_BIT & 1u) && !g_s.cawake)
            at(2, EV_CAWAKE, 1, 0);                 // stays awake once the APE has called it
    }
}

uint32_t ssi_read(uint32_t off)
{
    uint32_t n, v, ch;

    if (off == SST_BUFSTATE)
        return 0;                               // transmit buffers always drained
    if (off == SSR_BUFSTATE) {
        for (v = 0, n = 0; n < 8; n++)
            if (g_s.rx_w[n] != g_s.rx_r[n])
                v |= 1u << n;
        return v;
    }
    if (off - SSR_BUFFERS < BUFFERS_SIZE) {
        ch = (off - SSR_BUFFERS) >> 2;
        return g_s.rx_w[ch] != g_s.rx_r[ch] ? g_s.rx[ch][g_s.rx_r[ch]++ % RXN] : 0;
    }
    if (off - GDD < GDD_SIZE && (off - GDD) % GDD_STEP == GDD_CSR) {
        n = (off - GDD) / GDD_STEP;
        v = g_s.gdd_csr[n];
        g_s.gdd_csr[n] = 0;
        return v;
    }
    return reg(off);
}

void ssi_write(uint32_t off, uint32_t v)
{
    g_s.r[(off >> 1) & 0xFFFu] = v;
    if (off - GDD < GDD_SIZE && (off - GDD) % GDD_STEP == GDD_CCR && (v & CCR_ENABLE))
        gdd_start((off - GDD) / GDD_STEP);
    if (off - SST_BUFFERS < BUFFERS_SIZE) {
        from_ape((off - SST_BUFFERS) >> 2, v);
    } else if (off == SST_LINK_ON && (v & 1u)) {
        at(4, EV_TO_APE, 0, LINK_UP);
        at(6, EV_TO_APE, 0, MODEM_READY);
        at(SETUP_WAIT, EV_SETUP_CHECK, 0, 0);
        mlog("ssi: link enabled");
    }
}
