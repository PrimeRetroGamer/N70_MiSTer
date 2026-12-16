// SPDX-License-Identifier: GPL-3.0-or-later
// Nokia SSI (APE <-> cellular modem link) at guest PA 0x30000000 and a scripted fake modem: register layout,
// wake lines, frame protocol and the ISI reply tables.
#include "mon.h"
#include "dev.h"
#include "ssi.h"
#include "dsp.h"
#include "../common/n70_net.h"

#define SST             0x0000u
#define SSR             0x0800u
#define GDD             0x1000u
#define IRQ_SSR_CH0     29u                 // IH1
#define IRQ_GDD_CH0     (32u + 95u)         // IH2 95 + n
#define RXN             512u                // words per receive channel
#define FRAME_MAX       1536u
#define OUTQ_N          16u
#define MSG_N           8u
#define EV_N            32u
#define CTRL_OBJ        0x01u
#define PN_LIGHT        0x3Au
#define LIGHT_BRIGHTNESS_SB   0x10u
#define LIGHT_BRIGHTNESS_MASK 0x40u
#define LIGHT_LEVEL_MIN       0xA3u
#define LIGHT_LEVEL_DEFAULT   0xA5u
#define LIGHT_LEVEL_MAX       0xA7u
#define LIGHT_MAIN_DISPLAY    0x03u
#define LIGHT_CONTROL_OFF     0x02u
#define LIGHT_CONTROL_ON      0x05u

static const char g_carrier[] = "MiSTer";
static const uint8_t g_home_plmn[] = {0x00, 0xF1, 0x10}; // test network 001/01
static const uint8_t g_sim_imsi[] = {8, 0x09, 0x10, 0x10, 0, 0, 0, 0, 0x10}; // 001010000000001

enum { MTC_NORMAL = 1u, MTC_RF_INACTIVE = 0x0Au };

enum { EV_TO_APE, EV_CAWAKE, EV_NEXT, EV_MESSAGE, EV_SETUP_CHECK, EV_TONE_DONE };

struct ev {
    uint32_t t, kind, a, b;
};

struct sframe {
    uint32_t n;
    uint8_t d[FRAME_MAX];
};

struct isi_subscription {
    uint8_t events, receiver, sender;
};

static struct {
    uint32_t r[0x1000];                     // registers, by halfword offset
    uint32_t rx[8][RXN], rx_r[8], rx_w[8];
    uint32_t gdd_csr[8];
    struct { uint32_t on, ch, dst, count; } wait[8];
    // modem
    uint32_t now, cawake;
    uint8_t sim_present, network_registered, network_subscription_seen, mtc_state;
    uint8_t signal[2]; // percent and dBm magnitude
    uint8_t battery_bars, charger;
    uint8_t display_brightness;
    uint8_t display_dimmed;
    uint8_t packet_attached, packet_cid, packet_pipe;
    uint8_t packet_device, packet_object;
    uint8_t packet_apn_len, packet_apn[104];
    uint8_t packet_active;
    uint8_t packet_data_header[10];
    uint8_t sms_route[10], provision_sent, provision_auto_tries;
    uint32_t provision_retry_at;
    struct isi_subscription subscriptions[256];
    struct ev ev[EV_N];
    uint32_t nev;
    struct sframe outq[OUTQ_N];
    uint32_t oq_r, oq_w;
    struct sframe sending;
    uint32_t has_sending;
    struct sframe msg[MSG_N];                // frames from the APE waiting for on_message
    uint32_t msg_w;
    uint32_t lost;
    uint32_t setup, setup_tries;            // the APE's link setup request came; "modem ready" resends
    uint8_t tone_req[10];                   // the last tone request's header, for its end message
    uint32_t tone_gen;
    uint8_t clock_req[10], clock_none;      // the boot clock request's header; clock reads answered without a time
} g_s;

// ---------------------------------------------------------------- ISI reply tables

struct reply {
    uint8_t res, msg, sub;                  // sub: request byte 10 for SUB_REPLIES
    uint8_t len;                            // payload length (zero padded past pn)
    int16_t msgid;                          // -1: request + 1
    const uint8_t *p;
    uint8_t pn;                             // bytes at p
};

#define LIT(...) (const uint8_t[]){ __VA_ARGS__ }
#define NLIT(...) sizeof(LIT(__VA_ARGS__))
#define R(res, msg, id, ...) { res, msg, 0, NLIT(__VA_ARGS__), id, LIT(__VA_ARGS__), NLIT(__VA_ARGS__) }
#define Z(res, msg, n) { res, msg, 0, n, -1, g_zero, 0 }

static const uint8_t g_zero[80];
static uint64_t g_clk_gt;   // global timer at the first reset: the moment of ST->clock_unix

// (res, msg) -> reply payload
static const struct reply g_replies[] = {
    Z(0x35, 0x00, 4),
    Z(0x35, 0x02, 4),
    R(0x02, 0x14, -1, 1, 0, 0, 0, 0, 0),                       // no stored SMS parameters
    Z(0x02, 0x16, 16),                                          // cell-broadcast routing: OK
    R(0x02, 0x06, -1, 0, 0),                                   // SMS routing: OK
    Z(0x31, 0x19, 12),
    R(0x1C, 0x2D, -1, 1, 1, 0, 0, 0, 1, 1, 6, 0, 0, 0, 0),
    R(0x59, 0x42, -1, 0, 0),                                   // self-test passed
    R(0x15, 0x04, 0x67, 0, 0),
    R(0x15, 0x0B, 0x6E, 0, 0),
    R(0x15, 0x12, 0x75, 0, 0),
    R(0x53, 0x00, -1, 1, 0),
    R(0x0B, 0x00, -1, 1, 0),
};

// (res, msg) -> request byte 10 (service type), then these bytes (zero padded to len)
#define SV(msg, n, ...) { 0x09, msg, 0, n, -1, LIT(__VA_ARGS__), NLIT(__VA_ARGS__) }
static const uint8_t g_emerg[41] = { 1, '1', '1', '2', 0, 0, 0, 0, 0, '9', '1', '1' };
static const struct reply g_service[] = {
    SV(0x62, 1, 0x24),                                         // optional SIM data unavailable
    SV(0xBC, 29, 0x24),                                         // SIM SMS store unavailable
    SV(0x60, 1, 0x31),
    SV(0x3B, 1, 0x2A),
    { 0x09, 0x3D, 0, 41, -1, g_emerg, 41 },
    SV(0x21, 37, 1),
    SV(0x33, 51, 1),
    SV(0x31, 69, 1),
    SV(0x13, 6, 1),
    SV(0x2D, 2, 0x01, 0x00),
    SV(0x2B, 15, 1, 0),
    SV(0x29, 2, 0xFF, 0x00),
    SV(0x23, 2, 0x01, 0x00),
    SV(0x09, 1, 0x01),
    SV(0x0F, 12, 0),
};

// (res, msg, request byte 10) -> whole payload
#define SB(sub, ...) { 0x0B, 0x11, sub, NLIT(__VA_ARGS__), -1, LIT(__VA_ARGS__), NLIT(__VA_ARGS__) }
static const struct reply g_sub[] = {
    { 0x09, 0x2D, 0x04, 6, -1, LIT(0x04, 0x24, 0, 0, 0, 0), 6 },
    { 0x09, 0x21, 0x01, 2, -1, LIT(0x01, 0x24), 2 },
    SB(0x06, 0x06, 0x01, 0x06, 0x08, 0, 0, 0, 0, 0, 0),
    SB(0x05, 0x05, 0x01, 0x02, 0x08, 0x08, 0, 0, 0, 0, 0, 0),
    SB(0x01, 0x01, 0x01, 0x02, 0x08, 0, 0, 0, 0, 0, 0),
};

// ---------------------------------------------------------------- helpers

static void at(uint32_t delay, uint32_t kind, uint32_t a, uint32_t b)
{
    if (g_s.nev >= EV_N) {
        if (!g_s.lost++)
            logf("ssi: event queue full");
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
    return reg(GDD + 0x800u + 0x40u * n + k) & 0xFFFFu;
}

static void gdd_done(uint32_t n)
{
    g_s.r[(GDD + 0x802u + 0x40u * n) >> 1] &= ~0x80u;
    g_s.gdd_csr[n] |= 0x20u;                // block complete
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
            logf("ssi: gdd%u receive to %08x not in guest RAM", n, g_s.wait[n].dst);
        g_s.wait[n].on = 0;
        gdd_done(n);
    }
}

static void receive(uint32_t ch, uint32_t w)
{
    if (g_s.rx_w[ch] - g_s.rx_r[ch] >= RXN) {
        if (!g_s.lost++)
            logf("ssi: rx%u overflow", ch);
        return;
    }
    g_s.rx[ch][g_s.rx_w[ch]++ % RXN] = w;
    if (ch)
        gdd_fill();
}

static void to_ape(uint32_t ch, uint32_t w)
{
    receive(ch, w);
}

static void set_cawake(uint32_t on)
{
    g_s.cawake = on;
    dev_gpio_input(0, 12, on ? 0 : 1);      // GPIO1 bit 12, active low
}

// ---------------------------------------------------------------- fake modem

static void next_frame(void)
{
    uint32_t n;

    if (g_s.has_sending || g_s.oq_r == g_s.oq_w)
        return;
    g_s.sending = g_s.outq[g_s.oq_r++ % OUTQ_N];
    g_s.has_sending = 1;
    n = g_s.sending.n / 4u;
    to_ape(0, 0x73000000u | n << 8 | ((0x73u ^ n >> 8 ^ n) & 0xFFu));
}

static void send_frame(const uint8_t *d, uint32_t n)
{
    struct sframe *f;
    uint32_t k;

    if (g_s.oq_w - g_s.oq_r >= OUTQ_N || n > FRAME_MAX - 4u) {
        if (!g_s.lost++)
            logf("ssi: modem output queue full");
        return;
    }
    f = &g_s.outq[g_s.oq_w++ % OUTQ_N];
    for (k = 0; k < n; k++)
        f->d[k] = d[k];
    while (n & 3u)
        f->d[n++] = 0;
    f->n = n;
    if (!g_s.has_sending && g_s.oq_w - g_s.oq_r == 1u)
        at(1, EV_NEXT, 0, 0);
}

// an ISI reply: swap devices and objects, message id + 1 (or msgid), then the payload (zero padded to plen)
static void reply(const uint8_t *d, const uint8_t *pay, uint32_t pn, uint32_t plen, int media, int msgid)
{
    uint8_t r[FRAME_MAX];
    uint32_t n = 10u + plen, k;

    if (n > FRAME_MAX - 4u)
        return;
    for (k = 0; k < 10u; k++)
        r[k] = d[k];
    for (k = 0; k < plen; k++)
        r[10u + k] = k < pn && pay ? pay[k] : 0;
    if (media >= 0)
        r[0] = (uint8_t)media;
    r[1] = d[2];
    r[2] = d[1];
    r[6] = d[7];
    r[7] = d[6];
    r[9] = msgid >= 0 ? (uint8_t)msgid : (uint8_t)(d[9] + 1u);
    r[4] = (uint8_t)(n - 6u);
    r[5] = (uint8_t)((n - 6u) >> 8);
    send_frame(r, n);
}

// ---------------------------------------------------------------- IPv4 packet data (GPDS and Phonet pipe)

#define PN_GPDS 0x31u
#define PN_PIPE 0xD9u
#define PN_NAME 0xDBu
#define PIPE_DATA 0x20u
#define PIPE_DATA_ALIGNED 0x21u
#define PROVISION_RETRY_DELAY (15u * 32768u)
#define PROVISION_RETRY_LIMIT 12u

static void packet_indication(const uint8_t *d, uint8_t msg, const uint8_t *payload, uint32_t n)
{
    uint8_t hdr[10];
    for (unsigned i = 0; i < sizeof hdr; i++)
        hdr[i] = d[i];
    hdr[8] = 0;
    reply(hdr, payload, n, n, -1, msg);
}

static void packet_endpoint(const uint8_t *d, uint8_t msg, const uint8_t *payload, uint32_t n)
{
    uint8_t hdr[10];
    for (unsigned i = 0; i < sizeof hdr; i++)
        hdr[i] = d[i];
    hdr[2] = g_s.packet_device;
    hdr[7] = g_s.packet_object;
    packet_indication(hdr, msg, payload, n);
}

#define NET ((volatile struct n70_net *)MON_VA_OF(PL_NET_BASE))
_Static_assert(sizeof(struct n70_net) <= PL_NET_SIZE, "packet queues exceed the reserved memory");

static void packet_state(uint8_t active)
{
    if (g_s.packet_active == active)
        return;
    g_s.packet_active = active;
    dsb();
    NET->connection = ((NET->connection + 2u) & ~1u) | active;
}

static void packet_transmit(const uint8_t *d, uint32_t len)
{
    const uint32_t offset = d[9] == PIPE_DATA_ALIGNED ? 12u : 11u;
    if (!g_s.packet_active || NET->magic != N70_NET_MAGIC || len < offset + 20u ||
        d[10] != g_s.packet_pipe || d[7] != g_s.packet_object)
        return;
    const uint8_t *ip = d + offset;
    const uint32_t size = ((uint32_t)ip[2] << 8) | ip[3];
    if (ip[0] >> 4 != 4u || size < 20u || size > len - offset || size > N70_NET_MTU)
        return;
    volatile struct n70_net_ring *ring = &NET->from_guest;
    const uint32_t wr = ring->write;
    if (wr - ring->read >= N70_NET_SLOTS)
        return;
    volatile struct n70_net_packet *slot = &ring->packets[wr % N70_NET_SLOTS];
    slot->generation = NET->connection;
    slot->len = size;
    for (uint32_t i = 0; i < size; i++)
        slot->ip[i] = ip[i];
    for (uint32_t i = 0; i < sizeof g_s.packet_data_header; i++)
        g_s.packet_data_header[i] = d[i];
    dsb();
    ring->write = wr + 1u;
}

static void packet_receive(void)
{
    volatile struct n70_net_ring *ring = &NET->to_guest;
    const uint32_t rd = ring->read, wr = ring->write;
    if (rd == wr || !g_s.packet_object || g_s.oq_w - g_s.oq_r >= OUTQ_N - 2u)
        return;
    dsb();
    volatile const struct n70_net_packet *slot = &ring->packets[rd % N70_NET_SLOTS];
    const uint32_t size = slot->len;
    if (slot->generation == NET->connection && size >= 20u && size <= N70_NET_MTU) {
        uint8_t payload[2 + N70_NET_MTU];
        const uint32_t header = g_s.packet_data_header[9] == PIPE_DATA_ALIGNED ? 2u : 1u;
        payload[0] = g_s.packet_pipe;
        payload[1] = 0;
        for (uint32_t i = 0; i < size; i++)
            payload[header + i] = slot->ip[i];
        packet_endpoint(g_s.packet_data_header, g_s.packet_data_header[9], payload, size + header);
    }
    dsb();
    ring->read = rd + 1u;
}

static int packet_request(const uint8_t *d, uint32_t len)
{
    const uint8_t msg = d[9];
    const uint8_t cid = len > 10u ? d[10] : 0u;
    if (d[3] == PN_NAME && msg == 0x01 && len >= 18u &&
        d[14] == 0 && d[15] == 0 && d[16] == 0 && d[17] == PN_GPDS) {
        static const uint8_t name[] = {0, 1, 0, 1, 0, 0, 0, 0, 0, PN_GPDS, 0, 0, 0, 0};
        reply(d, name, sizeof name, sizeof name, -1, -1);
        return 1;
    }
    if (!g_s.sim_present || g_s.mtc_state == MTC_RF_INACTIVE)
        return 0;
    if (d[3] == PN_PIPE) {
        switch (msg) {
        case 0x00: { // PIPE_CREATE_REQ
            if (len < 20u)
                return 0;
            if (g_s.packet_pipe) {
                const uint8_t busy[] = {0xFF, 5, 0, 0};
                reply(d, busy, sizeof busy, sizeof busy, -1, -1);
                return 1;
            }
            const uint8_t p[] = {1, 0, 0, 0};
            g_s.packet_pipe = p[0];
            g_s.packet_device = d[12];
            g_s.packet_object = d[13];
            reply(d, p, sizeof p, sizeof p, -1, -1);
            const uint8_t endpoint[] = {1, d[10], d[18], 0, 0, 0};
            packet_endpoint(d, 0x40, endpoint, sizeof endpoint);
            return 1;
        }
        case 0x02:
        case 0x04:
        case 0x06:
        case 0x0A: {
            const uint8_t p[] = {cid, cid == g_s.packet_pipe ? 0 : 1};
            reply(d, p, sizeof p, sizeof p, -1, -1);
            if (p[1] == 0 && msg != 0x04) {
                packet_endpoint(d, msg == 0x02 ? 0x42 : msg == 0x06 ? 0x46 : 0x4C, p, sizeof p);
                if (msg == 0x02) {
                    packet_state(0);
                    g_s.packet_pipe = 0;
                    g_s.packet_cid = 0;
                }
            }
            return 1;
        }
        case 0x41: {
            const uint8_t created[] = {cid, 1, 3, 4, 1, 1};
            if (cid == g_s.packet_pipe && len >= 12u && d[11] == 0)
                packet_endpoint(d, 0x61, created, sizeof created);
            return 1;
        }
        case 0x47: {
            const uint8_t enabled[] = {cid, 0}, ready[] = {cid, 0, 0, 0, 0, 2};
            if (cid == g_s.packet_pipe && len >= 12u && d[11] == 0) {
                packet_endpoint(d, 0x64, enabled, sizeof enabled);
                packet_endpoint(d, 0x60, ready, sizeof ready);
            }
            return 1;
        }
        case 0x43:
        case 0x4D:
        case 0x60:
            return 1;
        case PIPE_DATA:
        case PIPE_DATA_ALIGNED:
            packet_transmit(d, len);
            return 1;
        default:
            return 0;
        }
    }
    if (d[3] != PN_GPDS)
        return 0;
    switch (msg) {
    case 0x19: {
        const uint8_t p[12] = {g_s.packet_attached, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                               g_s.packet_attached, g_s.packet_attached ? 2 : 3};
        reply(d, p, sizeof p, sizeof p, -1, -1);
        return 1;
    }
    case 0x30: {
        static const uint8_t p[] = {0, 0, 1, 0, 0x55, 0x55};
        reply(d, p, sizeof p, sizeof p, -1, -1);
        return 1;
    }
    case 0x11: {
        static const uint8_t p[] = {1};
        reply(d, p, sizeof p, sizeof p, -1, -1);
        return 1;
    }
    case 0x13: {
        static const uint8_t p[] = {1, 1, 0}, attached[] = {1, 0};
        g_s.packet_attached = 1;
        reply(d, p, sizeof p, sizeof p, -1, -1);
        packet_indication(d, 0x15, attached, sizeof attached);
        return 1;
    }
    case 0x16: {
        static const uint8_t p[] = {1, 0}, detached[] = {0, 0};
        g_s.packet_attached = g_s.packet_cid = 0;
        packet_state(0);
        reply(d, p, sizeof p, sizeof p, -1, -1);
        packet_indication(d, 0x18, detached, sizeof detached);
        return 1;
    }
    case 0x02: {
        static const uint8_t p[] = {1, 1};
        g_s.packet_cid = p[0];
        g_s.packet_apn_len = 0;
        reply(d, p, sizeof p, sizeof p, -1, -1);
        packet_indication(d, 0x04, p, 1);
        return 1;
    }
    case 0x00:
    case 0x06: // GPDS_CONTEXT_CONFIGURE_REQ
    case 0x20: {
        const uint8_t p[] = {cid, cid == g_s.packet_cid || (msg == 6u && cid == 0xFE) ? 1 : 2};
        if (msg == 6u && cid == g_s.packet_cid && len >= 16u) {
            for (uint32_t offset = 16; offset + 2u <= len;) {
                const uint32_t size = d[offset + 1u];
                if (size < 2u || size > len - offset)
                    break;
                if (d[offset] == 5u && size >= 4u && size <= sizeof g_s.packet_apn &&
                    d[offset + 2u] != 0 && d[offset + 2u] <= size - 3u) {
                    for (uint32_t i = 0; i < size; i++)
                        g_s.packet_apn[i] = d[offset + i];
                    g_s.packet_apn_len = (uint8_t)size;
                }
                offset += size;
            }
        }
        reply(d, p, sizeof p, sizeof p, -1, -1);
        return 1;
    }
    case 0x08: { // GPDS_CONTEXT_ACTIVATE_REQ
        const uint8_t r[] = {cid, cid && cid == g_s.packet_cid && NET->magic == N70_NET_MAGIC ? 1 : 2, 0};
        reply(d, r, sizeof r, sizeof r, -1, -1);
        if (r[1] == 1) {
            const uint8_t active[] = {cid, 3, 4, 8, 0, 4, 10, 0, 2, 15,
                0x0D, 8, 0, 4, 10, 0, 2, 3, 0x0E, 8, 0, 4, 10, 0, 2, 3};
            // NOKIATSY requires an APN sub-block, even with no APN in Settings.
            static const uint8_t fallback[] = {5, 12, 6, 'm', 'i', 's', 't', 'e', 'r', 0, 0, 0};
            uint8_t activating[6 + sizeof g_s.packet_apn] = {cid, 0, 0x21, 0, 0, 1};
            const uint8_t apn_n = g_s.packet_apn_len ? g_s.packet_apn_len : sizeof fallback;
            const uint8_t *apn = g_s.packet_apn_len ? g_s.packet_apn : fallback;
            for (uint32_t i = 0; i < apn_n; i++)
                activating[i + 6] = apn[i];
            const uint8_t transfer[] = {1, 2};
            packet_state(1);
            packet_indication(d, 0x25, activating, 6u + apn_n);
            packet_indication(d, 0x0A, active, sizeof active);
            packet_indication(d, 0x1E, transfer, sizeof transfer);
        }
        return 1;
    }
    case 0x0B: {
        const uint8_t p[] = {cid, 1}, down[] = {cid, 0};
        packet_state(0);
        reply(d, p, sizeof p, sizeof p, -1, -1);
        packet_indication(d, 0x0D, down, sizeof down);
        return 1;
    }
    default:
        return 0;
    }
}

// ---------------------------------------------------------------- wallet secure storage (resource 0x41)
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

static void frame_dump(const char *what, const uint8_t *d, uint32_t n, uint32_t msg)
{
    uint32_t j, m;
    char h[3 * 32 + 1];

    logt("ssi: %s msg %02x frame %u bytes", what, msg, n);
    for (j = 0; j < n && j < 1024u; j += 32u) {
        for (m = 0; m < 32u && j + m < n; m++) {
            h[3 * m] = "0123456789abcdef"[d[j + m] >> 4];
            h[3 * m + 1] = "0123456789abcdef"[d[j + m] & 15u];
            h[3 * m + 2] = ' ';
        }
        h[3 * m] = 0;
        logt("ssi:   %03x: %s", j, h);
    }
}

static void wallet(const uint8_t *d, uint32_t n, uint32_t msg)
{
    volatile struct n70wallet *w = WAL;
    uint8_t p[FRAME_MAX - 16u];
    uint32_t k, j, len, nl, at, o, cnt;

    if (w->magic != N70WALLET_MAGIC || w->n > N70WALLET_SLOTS) {
        w->n = 0;
        w->gen = 0;
        w->magic = N70WALLET_MAGIC;
    }
    if (msg == 0x04u && n > 10u) {
        // write: replace the entry of the same name, else add one
        uint32_t pl = n - 10u, nat, nn, s = w->n;
        uint8_t tmp[FRAME_MAX];
        for (j = 0; j < pl && j < sizeof tmp; j++)
            tmp[j] = d[10u + j];
        nn = wal_name(tmp, pl, &nat);
        for (k = 0; nn && k < w->n; k++) {
            len = w->slot[k].len;
            nl = wal_name(w->slot[k].d, len, &at);
            if (nl != nn)
                continue;
            for (j = 0; j < nn && w->slot[k].d[at + j] == tmp[nat + j]; j++)
                ;
            if (j == nn) {
                s = k;
                break;
            }
        }
        if (s < N70WALLET_SLOTS && pl <= sizeof w->slot[0].d) {
            for (j = 0; j < pl; j++)
                w->slot[s].d[j] = tmp[j];
            w->slot[s].len = pl;
            if (s == w->n)
                w->n = s + 1u;
            w->gen++;
            logf("ssi: wallet stored entry %u (%u bytes, %u entries)", s, pl, w->n);
        } else {
            logf("ssi: wallet full or record too long (%u bytes)", pl);
        }
        for (j = 0; j < 16u; j++)
            p[j] = 0;
        put32be(p + 2, s);
        reply(d, p, 16, 16, -1, -1);
        return;
    }
    if (msg == 0x08u) {
        // list: one segment with every stored entry's id and name
        for (j = 0; j < sizeof p; j++)
            p[j] = 0;
        p[2] = 1;
        p[3] = 1;
        p[5] = n > 15u ? d[15] : 0;
        o = 10u;
        cnt = 0;
        for (k = 0; k < w->n; k++) {
            len = w->slot[k].len;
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
        reply(d, p, o, o < 12u ? 12u : o, -1, -1);
        logf("ssi: wallet list: %u entries", cnt);
        guest_svc_wallet();
        return;
    }
    if (msg == 0x06u && n >= 16u) {
        // read one entry (u32 id at +0x0C): status, the id, then the sub-blocks as written (1: the entry,
        // 2: the secret; parser 0xFF8037CC)
        uint32_t id = (uint32_t)d[12] << 24 | (uint32_t)d[13] << 16 | (uint32_t)d[14] << 8 | d[15];
        for (j = 0; j < sizeof p; j++)
            p[j] = 0;
        if (id < w->n && w->slot[id].len > 2u && w->slot[id].len - 2u + 6u <= sizeof p) {
            len = w->slot[id].len;
            put32be(p + 2, id);
            for (j = 2; j < len; j++)
                p[4u + j] = w->slot[id].d[j];
            reply(d, p, 4u + len, 4u + len, -1, -1);
            logf("ssi: wallet read entry %u (%u bytes)", id, len);
        } else {
            p[0] = 2;                       // -> KErrNotFound-like failure (-2)
            reply(d, p, 16, 16, -1, -1);
            logf("ssi: wallet read entry %u: none", id);
        }
        return;
    }
    // not known yet (0x1A seen): status OK
    frame_dump("wallet req", d, n, msg);
    reply(d, 0, 0, 16, -1, -1);
    logf("ssi: wallet msg %02x answered with zeros", msg);
}

// ---------------------------------------------------------------- clock (resource 0x19)
// The phone's battery-backed clock is the modem's, in UTC (the phone adds its time zone). custom.ldd asks for
// it at boot (msg 0x0A, payload 00 00) and sets it when the user does (msg 0x01):
// after 00 01 (one block), the block 01 0c 01 03 (type 3: date and time), year (BE u16), month, day, hour,
// minute, second, 00. The read reply (msg 0x0B) carries that block and a status block 04 04 <status> 00:
// - asked at boot (0x50153DF8), it goes to custom.ldd's indication handler (0x50153F24), which wants payload
//   byte 0 = 1 and sets the system time from the first block (0x50153FF4);
// - asked for the RTC's state (request 3, 0x50152B54), the reply is parsed at 0x50152F30: more than 17 bytes,
//   byte 0 = 1, more than one block, a type 4 block at +0x0E; status 2 there reads as not valid, and Startup
//   then asks the user for the time.
// The set reply is msg 0x02. The time is MiSTer's UTC (n70ctl, at boot) plus the offset the phone last set,
// kept by n70ctl in clock.txt.
// Without an RTC board MiSTer's time comes from the network, often after the phone started. Up to the second read,
// 16 s after the start, n70ctl can still pass it on: the boot read is then answered again, with the time. After a
// second read without a time the user is being asked, and what they enter is not an offset to MiSTer's time: the
// phone keeps its own time until the next start.
#define CLK_GT_HZ 200000000ull

static uint32_t days_from_civil(uint32_t y, uint32_t m, uint32_t d)
{
    uint32_t era, yoe, doy, doe;

    y -= m <= 2u;
    era = y / 400u;
    yoe = y - era * 400u;
    doy = (153u * (m > 2u ? m - 3u : m + 9u) + 2u) / 5u + d - 1u;
    doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return era * 146097u + doe - 719468u;
}

static void civil_from_days(uint32_t z, uint32_t *y, uint32_t *m, uint32_t *d)
{
    uint32_t era, doe, yoe, doy, mp;

    z += 719468u;
    era = z / 146097u;
    doe = z - era * 146097u;
    yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    mp = (5u * doy + 2u) / 153u;
    *d = doy - (153u * mp + 2u) / 5u + 1u;
    *m = mp < 10u ? mp + 3u : mp - 9u;
    *y = yoe + era * 400u + (*m <= 2u);
}

// MiSTer's UTC now, s since 1970 (0: n70ctl gave none, or too late)
static uint32_t clk_mister(void)
{
    if (!ST->clock_unix || g_s.clock_none > 1u)
        return 0;
    return ST->clock_unix + (uint32_t)((gtime() - g_clk_gt) / CLK_GT_HZ);
}

static uint8_t sms_bcd(uint32_t number)
{
    return (uint8_t)((number % 10u) << 4 | (number / 10u));
}

uint32_t ssi_internet_setup(void)
{
    // OMA Client Provisioning WBXML: browser application w2 and a linked
    // GSM-GPRS access point with APN "mister". WSP Push carries it over SMS.
    #define CP_DISPLAY_NAME "\x87\x07\x06\x03" "MiSTer Internet" "\x00\x01"
    static const uint8_t push[] =
        "\x01\x06\x01\xB6"              // WSP Push, connectivity-wbxml
        "\x03\x0B\x6A\x00\xC5\x46\x01" // WBXML header and document
        "\x00\x01\xC6\x55\x01"          // application characteristic
        "\x87\x36\x06\x03" "w2" "\x00\x01"
        CP_DISPLAY_NAME
        "\x87\x22\x06\x03" "NAP1" "\x00\x01\x01"
        "\x00\x00\xC6\x55\x01"          // NAPDEF characteristic
        "\x87\x11\x06\x03" "NAP1" "\x00\x01"
        CP_DISPLAY_NAME
        "\x87\x14\x01"                  // INTERNET
        "\x87\x10\x06\xAB\x01"          // BEARER GSM-GPRS
        "\x87\x08\x06\x03" "mister" "\x00\x01"
        "\x87\x09\x06\x89\x01\x01\x01"; // NAP-ADDRTYPE APN and closing tags
    #undef CP_DISPLAY_NAME
    enum { push_size = sizeof push - 1u, user_data_size = 7u + push_size, tpdu_size = 15u + user_data_size,
           tpdu_block = (tpdu_size + 7u) & ~3u };
    _Static_assert(user_data_size <= 140, "Internet settings must fit one binary SMS");
    uint8_t payload[2u + 4u + 12u + tpdu_block] = {
        0, 1, 0x11, 4u + 12u + tpdu_block, 0, 2,  // GSM_DELIVER with two nested sub-blocks
        0x82, 12, 2, 8, 7, 0x91, 0x53, 0x85, 0, 0, 0, 0, // simulated SMS center
        0x80, tpdu_block, tpdu_size, 0,
        0x44, 3, 0x81, 0x01, 0xF0, 0, 4, // SMS-DELIVER from "100", 8-bit with user-data header
        0, 0, 0, 0, 0, 0, 0,             // service-center timestamp
        user_data_size, 6, 5, 4, 0x0B, 0x84, 0x23, 0xF0, // WAP Push port 2948
    };
    if (NET->magic != N70_NET_MAGIC || !g_s.sim_present || g_s.mtc_state == MTC_RF_INACTIVE)
        return N70PROV_DISABLED;
    if (g_s.provision_sent)
        return N70PROV_ALREADY_SENT;
    if (!g_s.network_registered || !g_s.sms_route[7] || g_s.oq_w - g_s.oq_r >= OUTQ_N)
        return N70PROV_WAIT;

    const uint32_t t = clk_mister();
    uint32_t year, month, day;
    civil_from_days(t / 86400u, &year, &month, &day);
    uint8_t *const stamp = payload + 22u + 7u;
    stamp[0] = sms_bcd(year % 100u);
    stamp[1] = sms_bcd(month);
    stamp[2] = sms_bcd(day);
    stamp[3] = sms_bcd(t / 3600u % 24u);
    stamp[4] = sms_bcd(t / 60u % 60u);
    stamp[5] = sms_bcd(t % 60u);
    for (uint32_t i = 0; i < push_size; i++)
        payload[22u + 15u + 7u + i] = push[i];
    g_s.provision_sent = 1;
    g_s.provision_retry_at = g_s.now + PROVISION_RETRY_DELAY;
    packet_indication(g_s.sms_route, 8, payload, sizeof payload);
    return N70PROV_SENT;
}

static int clock_msg(const uint8_t *d, uint32_t n, uint32_t msg)
{
    uint8_t p[18];
    uint32_t t = clk_mister(), y, mo, dd, k;

    if (msg == 0x0Au && !t && g_s.clock_none < 2u) {
        for (k = 0; k < sizeof g_s.clock_req; k++)
            g_s.clock_req[k] = d[k];
        g_s.clock_none++;
    }
    if (msg == 0x0Au && t) {
        t += (uint32_t)ST->clock_off;
        civil_from_days(t / 86400u, &y, &mo, &dd);
        for (k = 0; k < 18u; k++)
            p[k] = 0;
        p[0] = 0x01;
        p[1] = 0x02;
        p[2] = 0x01;
        p[3] = 0x0C;
        p[4] = 0x01;
        p[5] = 0x03;
        p[6] = (uint8_t)(y >> 8);
        p[7] = (uint8_t)y;
        p[8] = (uint8_t)mo;
        p[9] = (uint8_t)dd;
        p[10] = (uint8_t)(t % 86400u / 3600u);
        p[11] = (uint8_t)(t % 3600u / 60u);
        p[12] = (uint8_t)(t % 60u);
        p[14] = 0x04;
        p[15] = 0x04;
        p[16] = 0x01;       // valid
        reply(d, p, 18, 18, -1, -1);
        logf("ssi: clock read: %04u-%02u-%02u %02u:%02u:%02u (offset %d s)", y, mo, dd, p[10], p[11], p[12],
             (int)ST->clock_off);
        return 1;
    }
    if (msg == 0x01u && n >= 22u && t) {
        // set: the same block from +0x10 (seconds at +0x16 when sent)
        y = (uint32_t)d[16] << 8 | d[17];
        mo = d[18];
        dd = d[19];
        if (y >= 1980u && y < 2100u && mo >= 1u && mo <= 12u && dd >= 1u && dd <= 31u && d[20] < 24u &&
            d[21] < 60u) {
            uint32_t s = n > 22u && d[22] < 60u ? d[22] : 0u;
            uint32_t set = days_from_civil(y, mo, dd) * 86400u + d[20] * 3600u + d[21] * 60u + s;
            ST->clock_off = (int32_t)(set - t);
            ST->clock_gen++;
            logf("ssi: clock set: %04u-%02u-%02u %02u:%02u:%02u (offset %d s)", y, mo, dd, d[20], d[21], s,
                 (int)ST->clock_off);
        }
        for (k = 0; k < 16u; k++)
            p[k] = 0;
        reply(d, p, 16, 16, -1, -1);
        return 1;
    }
    return 0;
}

// ---------------------------------------------------------------- virtual SIM and local network

#define CARRIER_CHARS (sizeof g_carrier - 1u)
#define NETWORK_NAME_SIZE ((6u + 2u * CARRIER_CHARS + 3u) & ~3u)

static void carrier_ucs2(uint8_t *p)
{
    for (unsigned i = 0; i < CARRIER_CHARS; ++i) {
        p[2 * i] = 0;
        p[2 * i + 1] = (uint8_t)g_carrier[i];
    }
}

static void network_register(void);

static int sim_reply(const uint8_t *d, uint32_t len)
{
    if (len <= 10u)
        return 0;
    uint8_t p[52] = {d[10], g_s.sim_present ? 1 : 0x06}; // OK or SIM disconnected
    uint32_t size;

    switch (d[9]) {
    case 0xC0: // SIM_STATUS: card state and lock state have different layouts
        if (d[10] > 1u)
            return 0;
        size = d[10] ? 2u : 6u;
        p[2] = g_s.sim_present;
        break;
    case 0x19: // home PLMN
        if (d[10] != 0x2Fu)
            return 0;
        size = 2u + sizeof g_home_plmn;
        if (g_s.sim_present)
            for (unsigned i = 0; i < sizeof g_home_plmn; ++i)
                p[2 + i] = g_home_plmn[i];
        break;
    case 0x1D: // subscriber identity
        if (d[10] != 0x2Du)
            return 0;
        size = 2u + sizeof g_sim_imsi;
        if (g_s.sim_present)
            for (unsigned i = 0; i < sizeof g_sim_imsi; ++i)
                p[2 + i] = g_sim_imsi[i];
        break;
    case 0x21: // service provider name, 17 UCS-2 code units including terminator
        if (d[10] != 0x2Cu)
            return 0;
        size = 38;
        if (g_s.sim_present)
            carrier_ucs2(p + 2);
        break;
    case 0x33: // SIM alphanumeric operator name, 25 fixed-width UCS-2 code units
        if (d[10] != 0x3Eu)
            return 0;
        size = sizeof p;
        if (g_s.sim_present)
            carrier_ucs2(p + 2);
        break;
    default:
        return 0;
    }
    reply(d, p, size, size, -1, -1);
    // With subscriptions, allow a real searching-to-home transition after the SIM
    // name becomes available. The standby listeners are active by this exchange.
    if (d[9] == 0x33u && g_s.sim_present && !g_s.network_registered)
        network_register();
    return 1;
}

static int network_has_service(void)
{
    // Older firmware only polls. Preserve the immediate answer for those clients.
    return g_s.sim_present && g_s.mtc_state != MTC_RF_INACTIVE &&
           (g_s.network_registered || !g_s.network_subscription_seen);
}

// RM-84 NokiaTSY reads the common name plus short and long name subblocks.
// It expects a UCS-2 character count at byte 5 and big-endian text from byte 6.
static void network_registration(const uint8_t *d, uint8_t message)
{
    if (!network_has_service()) {
        uint8_t registration = g_s.sim_present ? 0x05 : 0x06;
        if (g_s.mtc_state == MTC_RF_INACTIVE)
            registration = 0x08; // radio off
        const uint8_t status[] = {0, 1, 0x00, 8, registration, registration == 0x05 ? 0x02 : 0, 0, 0, 0, 0};
        reply(d, status, sizeof status, sizeof status, -1, message);
        return;
    }
    uint8_t p[2u + 3u * NETWORK_NAME_SIZE + 24u] = {0, 4, 0x00, NETWORK_NAME_SIZE, 0x00, 0x02, 0, CARRIER_CHARS};
    uint8_t *cell = p + 2 + NETWORK_NAME_SIZE;

    carrier_ucs2(p + 8);
    cell[0] = 0x09;
    cell[1] = 24;
    cell[3] = 1; // location area
    cell[7] = 1; // cell identity
    for (unsigned i = 0; i < sizeof g_home_plmn; ++i)
        cell[8 + i] = g_home_plmn[i];
    for (unsigned type = 0; type < 2; ++type) {
        uint8_t *name = cell + 24 + type * NETWORK_NAME_SIZE;
        name[0] = 0x0A;
        name[1] = NETWORK_NAME_SIZE;
        name[2] = (uint8_t)type;
        name[5] = CARRIER_CHARS;
        carrier_ucs2(name + 6);
    }
    reply(d, p, sizeof p, sizeof p, -1, message);
}

enum { NET_REGISTRATION = 1u, NET_SIGNAL = 2u, NET_RAT = 4u, SIM_INIT = 8u, MTC_STATE = 16u,
       ENERGY_STATUS = 32u };

// Message 0x0B starts with success and a block count. The 0x21 indication
// starts with the big-endian power-info event (8) and puts the count at frame +0x0F.
// Sub-block 0x15 is battery health. The virtual gauge can show any number of
// bars without reporting the physical low, empty or critical battery states.
enum { ENERGY_BATTERY_NORMAL = 1u, ENERGY_CHARGING_ACTIVE = 2u };

static void energy_status(const uint8_t *address, uint8_t message)
{
    uint8_t p[] = {0, 8, 0, 0, message == 0x0B, 2, 0x15, 4, ENERGY_BATTERY_NORMAL, 0,
                   0x16, 4, 0, g_s.battery_bars};
    unsigned skip = message == 0x21 ? 0u : 4u;
    reply(address, p + skip, sizeof p - skip, sizeof p - skip, -1, message);
}

void ssi_set_battery(uint32_t state)
{
    uint8_t bars = (uint8_t)state, charger = (uint8_t)(state >> 8);
    if (bars > 7 || (state >> 16) || (charger != N70CHARGER_UNPLUGGED &&
        charger != N70CHARGER_CHARGING && charger != N70CHARGER_FULL))
        return;
    if (bars == g_s.battery_bars && charger == g_s.charger)
        return;
    int charger_changed = charger != g_s.charger;
    g_s.battery_bars = bars;
    g_s.charger = charger;
    logf("ssi: battery %u bars, charger %u", bars, charger);
    for (unsigned object = 0; object < sizeof g_s.subscriptions / sizeof g_s.subscriptions[0]; ++object) {
        const struct isi_subscription *s = &g_s.subscriptions[object];
        if (s->events & ENERGY_STATUS) {
            const uint8_t address[10] = {0, s->receiver, s->sender, 0x17, 0, 0, 0, (uint8_t)object};
            energy_status(address, 0x21);
            // Event 4 makes NokiaDSY request the general energy state, which
            // drives the native charging animation independently of the bar count.
            if (charger_changed) {
                const uint8_t state_changed[] = {0, 4, 0, 0, 0, 0};
                reply(address, state_changed, sizeof state_changed, sizeof state_changed, -1, 0x21);
            }
        }
    }
}

static void notify_subscriber(uint8_t object, uint8_t events)
{
    const struct isi_subscription *s = &g_s.subscriptions[object];
    const uint8_t address[10] = {0, s->receiver, s->sender, 0x0A, 0, 0, 0, object};
    const uint8_t gsm[] = {0, 1, 0x2C, 8, 1, 1, 0, 0, 0, 0, 0};

    if (events & SIM_INIT) {
        const uint8_t sim_address[10] = {0, s->receiver, s->sender, 0x09, 0, 0, 0, object};
        const uint8_t ready[] = {0x0D, 0x0B, 8, 0, 0}; // SIM info: initialization complete
        reply(sim_address, ready, sizeof ready, sizeof ready, -1, 0xEF);
        logf("ssi: SIM ready -> %02x", object);
    }
    if ((events & NET_RAT) && network_has_service())
        reply(address, gsm, sizeof gsm, sizeof gsm, -1, 0x35);
    if (events & NET_REGISTRATION)
        network_registration(address, 0x02);
    if (events & NET_SIGNAL) {
        const uint8_t no_signal[] = {0, 0};
        const uint8_t *signal = network_has_service() ? g_s.signal : no_signal;
        reply(address, signal, sizeof g_s.signal, sizeof g_s.signal, -1, 0x1E);
    }
}

void ssi_set_signal(uint32_t signal)
{
    uint8_t percent = (uint8_t)signal, magnitude = (uint8_t)(signal >> 8);
    if (percent > 100 || magnitude > 127 || (signal >> 16))
        return;
    if (g_s.signal[0] == percent && g_s.signal[1] == magnitude)
        return;
    g_s.signal[0] = percent;
    g_s.signal[1] = magnitude;
    logf("ssi: signal level %u/100", percent);
    if (!g_s.network_registered || !network_has_service())
        return;
    for (unsigned object = 0; object < sizeof g_s.subscriptions / sizeof g_s.subscriptions[0]; ++object)
        if (g_s.subscriptions[object].events & NET_SIGNAL)
            notify_subscriber((uint8_t)object, NET_SIGNAL);
}

static void network_register(void)
{
    g_s.network_registered = 1;
    logf("ssi: virtual network registered");
    for (unsigned object = 0; object < sizeof g_s.subscriptions / sizeof g_s.subscriptions[0]; ++object)
        if (g_s.subscriptions[object].events)
            notify_subscriber((uint8_t)object, g_s.subscriptions[object].events);
}

static void update_subscriptions(const uint8_t *d, uint32_t len)
{
    uint8_t events = 0;
    for (uint32_t i = 11; i + 1u < len; i += 2) {
        if (d[i] == 0x09u && d[i + 1] == 0xEFu)
            events |= SIM_INIT;
        if (d[i] == 0x15u && d[i + 1] == 0xC0u)
            events |= MTC_STATE;
        if (d[i] == 0x17u && d[i + 1] == 0x21u)
            events |= ENERGY_STATUS;
        if (d[i] != 0x0Au)
            continue;
        switch (d[i + 1]) {
        case 0x02: events |= NET_REGISTRATION; break;
        case 0x1E: events |= NET_SIGNAL; break;
        case 0x35: events |= NET_RAT; break;
        }
    }
    if (events & (NET_RAT | NET_REGISTRATION | NET_SIGNAL))
        g_s.network_subscription_seen = 1;
    g_s.subscriptions[d[10]] = (struct isi_subscription){events, d[1], d[2]};
    if (g_s.network_registered && (events & ~MTC_STATE))
        notify_subscriber(d[10], events);
}

static void mtc_state_indication(uint8_t old_state)
{
    uint8_t state = g_s.mtc_state;
    const uint8_t payload[] = {state, 0x04}; // MTC_READY
    for (unsigned object = 0; object < sizeof g_s.subscriptions / sizeof g_s.subscriptions[0]; ++object) {
        const struct isi_subscription *s = &g_s.subscriptions[object];
        if (!g_s.sim_present && state == MTC_RF_INACTIVE && (s->events & SIM_INIT)) {
            const uint8_t address[10] = {0, s->receiver, s->sender, 0x09, 0, 0, 0, (uint8_t)object};
            const uint8_t absent[] = {0x0D, 0x06, 5, 0, 0};
            reply(address, absent, sizeof absent, sizeof absent, -1, 0xEF);
        }
        if (s->events & MTC_STATE) {
            const uint8_t address[10] = {0, s->receiver, s->sender, 0x15, 0, 0, 0, (uint8_t)object};
            logf("ssi: MTC state %02x ready -> %02x", state, object);
            reply(address, payload, sizeof payload, sizeof payload, -1, 0xC0);
        }
        if (g_s.network_registered && (state == MTC_RF_INACTIVE) != (old_state == MTC_RF_INACTIVE)) {
            uint8_t events = s->events & (NET_RAT | NET_REGISTRATION | NET_SIGNAL);
            if (events)
                notify_subscriber((uint8_t)object, events);
        }
    }
}

static void light_update_display(void)
{
    // The firmware's slider values count down as the display gets brighter.
    dev_lcd_backlight(g_s.display_dimmed ? 0u : LIGHT_LEVEL_MAX - g_s.display_brightness + 1u);
}

static int light_reply(const uint8_t *d, uint32_t len, uint32_t msg)
{
    if (msg == 0x01u) {
        // DSYExtension's brightness query has four reserved bytes and a 16-bit mask.
        // Its 0x02 parser expects one brightness subblock after the status and count.
        if (len != 16u || d[14] != LIGHT_BRIGHTNESS_MASK || d[15] != 0)
            return 0;
        const uint8_t level[] = {0, 1, LIGHT_BRIGHTNESS_SB, 4, g_s.display_brightness, 0};
        reply(d, level, sizeof level, sizeof level, -1, 0x02);
        logt("ssi: main display brightness read: %02x", g_s.display_brightness);
        return 1;
    }
    if (msg == 0x03u) {
        // The set request can include a spare byte after its single subblock.
        if (len < 16u || d[11] != 1u || d[12] != LIGHT_BRIGHTNESS_SB || d[13] != 4u)
            return 0;
        const int valid = d[14] >= LIGHT_LEVEL_MIN && d[14] <= LIGHT_LEVEL_MAX;
        if (valid && d[14] != g_s.display_brightness) {
            g_s.display_brightness = d[14];
            light_update_display();
        }
        const uint8_t status[] = {!valid, 0};
        reply(d, status, sizeof status, sizeof status, -1, 0x04);
        logt("ssi: main display brightness write: %02x, status %u", d[14], status[0]);
        return 1;
    }
    return 0;
}

static void media_volume(const uint8_t *d, uint32_t len)
{
    if (len < 16u)
        return;
    // PN_AUDIO volume requests carry a subblock list after the six-byte payload header.
    // Music Player and RealPlayer both select media output (0x0200) in subblock 3.
    for (uint32_t i = 16u, count = d[15]; count && i + 2u <= len; --count) {
        uint32_t size = d[i + 1u];

        if (size < 2u || size > len - i)
            return;
        if (d[i] == 3u && size == 8u && d[i + 2u] == 2u && !d[i + 3u])
            dsp_media_volume((uint32_t)d[i + 4u] << 8 | d[i + 5u]);
        i += size;
    }
}

static void on_message(const struct sframe *f)
{
    const uint8_t *d = f->d;
    uint32_t res, msg, k;

    if (f->n < 10u)
        return;
    uint32_t len = 6u + (uint32_t)d[4] + ((uint32_t)d[5] << 8);
    if (len < 10u || len > f->n)
        return;
    res = d[3];
    msg = d[9];
    // The phone ends its own shutdown (Restart, Switch off, a new language) with this MTC message and then waits
    // for the modem to take it down. It gets its table reply below; the watcher then restarts it.
    if (res == 0x15u && msg == 0x12u && !ST->restart_req) {
        ST->restart_req = 1;
        logf("ssi: the phone has shut down, asking for a restart");
    }
    if (d[0] == 0 && (res == PN_GPDS || res == PN_PIPE || res == PN_NAME) && NET->magic == N70_NET_MAGIC) {
        if ((msg != PIPE_DATA && msg != PIPE_DATA_ALIGNED) || res != PN_PIPE)
            logt("ssi: packet data %02x %02x", res, msg);
        if (packet_request(d, len))
            return;
    }
    if (res == 0 && msg == 0x05u) {
        static const uint8_t setup[] = { 0x10, 0x00, 0x00, CTRL_OBJ, 0x01 };
        reply(d, setup, 5, 5, -1, -1);
        g_s.setup = 1;
        logf("ssi: link setup");
        return;
    }
    if (d[0] == 1 && msg == 0x01u && len > 10u) {
        uint8_t p[3] = { d[10], d[10], 0 };
        reply(d, p, 3, 3, 0, -1);
        return;
    }
    // v5.1003's IscIsiMultiplexer tells the modem which indications each client object wants: media 01, msg 00,
    // payload [10] the object, then (resource, message) pairs (e.g. 18: 17 21, 0a 1e, 1c 15, ...). The modem
    // tracks these subscriptions and sends current SIM and network state after startup.
    if (d[0] == 1 && msg == 0u && len > 10u) {
        static const char hx[] = "0123456789abcdef";
        char t[6 * 24 + 1];
        uint32_t m = 0;
        for (uint32_t i = 11; i + 1u < len && m < 24u; i += 2, m++) {
            t[6 * m] = hx[d[i] >> 4];
            t[6 * m + 1] = hx[d[i] & 15u];
            t[6 * m + 2] = ' ';
            t[6 * m + 3] = hx[d[i + 1] >> 4];
            t[6 * m + 4] = hx[d[i + 1] & 15u];
            t[6 * m + 5] = ',';
        }
        t[6 * m] = 0;
        logt("ssi: object %02x subscribes to %u indications: %s", d[10], (len - 11u) / 2u, t);
        update_subscriptions(d, len);
        return;
    }
    if (d[0] != 0) {
        frame_dump("unhandled media", d, f->n, msg);
        return;
    }
    if (res == 2u && msg == 6u) {
        for (unsigned i = 0; i < sizeof g_s.sms_route; i++)
            g_s.sms_route[i] = d[i];
        if (NET->magic == N70_NET_MAGIC) {
            reply(d, NULL, 0, 6, -1, -1);
            return;
        }
    }
    if (res == 2u && msg == 9u && len >= 12u && g_s.provision_sent) {
        if (d[8] == 8u && d[10] == 0u)
            logf("ssi: Internet configuration SMS accepted");
        else {
            g_s.provision_sent = 0;
            // A clean phone can register before its message store is ready.
            // Retry the early, temporary rejection like store-and-forward SMS.
            if (d[11] != 0x6Fu)
                g_s.provision_auto_tries = PROVISION_RETRY_LIMIT;
            logf("ssi: Internet configuration SMS rejected, cause %02x", d[11]);
        }
        reply(d, NULL, 0, 6, -1, -1);
        return;
    }
    if (res == 0x17u && msg == 0x08u) {
        // General energy state is independent of battery health. Charging
        // state 2 starts the native animation. Normal (1) and full (4) stop it.
        uint8_t state = g_s.charger == N70CHARGER_CHARGING ? ENERGY_CHARGING_ACTIVE : g_s.charger;
        const uint8_t p[] = {1, 1, 0x13, 4, state, 0};
        reply(d, p, sizeof p, sizeof p, -1, 0x09);
        return;
    }
    if (res == 0x17u && msg == 0x0Au) {
        energy_status(d, 0x0B);
        return;
    }
    if (res == 0x15u && msg == 0x02u) {
        const uint8_t state[] = {g_s.mtc_state, g_s.mtc_state};
        reply(d, state, sizeof state, sizeof state, -1, 0x65);
        return;
    }
    if (res == 0x15u && msg == 0x01u && len > 10u) {
        const uint8_t success[] = {0, 0};
        uint8_t old_state = g_s.mtc_state;
        reply(d, success, sizeof success, sizeof success, -1, 0x64);
        g_s.mtc_state = d[10];
        if (g_s.mtc_state == MTC_RF_INACTIVE) {
            packet_state(0);
            g_s.packet_attached = g_s.packet_pipe = g_s.packet_cid = 0;
        }
        mtc_state_indication(old_state);
        return;
    }
    // NokiaDSY uses system setting 0x0133 to reflect the MTC radio state.
    if (res == 0x23u && (msg == 0x02u || msg == 0x04u) && len >= 12u && d[10] == 0x01u && d[11] == 0x33u) {
        uint8_t status[16] = {0}; // result byte 0 is success
        if (msg == 0x04u)
            status[14] = g_s.mtc_state == MTC_RF_INACTIVE;
        reply(d, status, sizeof status, sizeof status, -1, -1);
        return;
    }
    if (!g_s.sim_present && res == 0x08u && msg == 0x01u) {
        const uint8_t absent[] = {0x16, 0}; // SEC_CODE_STATE_FAIL_RESP, no SIM
        reply(d, absent, sizeof absent, 16, -1, 0x03);
        return;
    }
    if (res == 0x08u && msg == 0x11u) {
        const uint8_t security[] = {0x05, 0}; // device startup security complete
        reply(d, security, sizeof security, sizeof security, -1, -1);
        return;
    }
    if (!g_s.sim_present && res == 0x09u && msg == 0x09u && len > 10u) {
        const uint8_t absent[] = {d[10], 0x06};
        reply(d, absent, sizeof absent, sizeof absent, -1, -1);
        return;
    }
    if (res == 0x09u && sim_reply(d, len))
        return;
    if (res == 0x0Au) {
        if (msg == 0 || msg == 0xE0u) {
            network_registration(d, (uint8_t)(msg + 1u));
            return;
        }
        if (msg == 0x0Bu) {
            uint8_t strength[] = {0, 1, 0x04, 4, 0, 0};
            if (network_has_service()) {
                strength[4] = g_s.signal[0];
                strength[5] = g_s.signal[1];
            }
            reply(d, strength, sizeof strength, sizeof strength, -1, -1);
            return;
        }
    }
    if (res == 0x41u) {
        wallet(d, f->n, msg);
        return;
    }
    if (f->n > 10u)
        for (k = 0; k < sizeof g_sub / sizeof g_sub[0]; k++)
            if (g_sub[k].res == res && g_sub[k].msg == msg && g_sub[k].sub == d[10]) {
                reply(d, g_sub[k].p, g_sub[k].pn, g_sub[k].len, -1, -1);
                logt("ssi: isi %02x %02x %02x -> sub-type reply", res, msg, d[10]);
                return;
            }
    for (k = 0; k < sizeof g_replies / sizeof g_replies[0]; k++)
        if (g_replies[k].res == res && g_replies[k].msg == msg) {
            reply(d, g_replies[k].p, g_replies[k].pn, g_replies[k].len, -1, g_replies[k].msgid);
            logt("ssi: isi %02x %02x -> table reply", res, msg);
            return;
        }
    for (k = 0; k < sizeof g_service / sizeof g_service[0]; k++)
        if (g_service[k].res == res && g_service[k].msg == msg) {
            uint8_t p[1 + 80];
            uint32_t j, n = g_service[k].len;
            p[0] = f->n > 10u ? d[10] : 0;
            for (j = 0; j < n; j++)
                p[1 + j] = j < g_service[k].pn ? g_service[k].p[j] : 0;
            reply(d, p, 1 + n, 1 + n, -1, -1);
            logt("ssi: isi %02x %02x %02x -> service reply", res, msg, p[0]);
            return;
        }
    if (res == 0x19u) {
        frame_dump("clock req", d, f->n, msg);
        if (clock_msg(d, f->n, msg))
            return;
    }
    if (res == PN_LIGHT && light_reply(d, len, msg))
        return;
    if (res == PN_LIGHT && msg == 0x05u) {
        if (len >= 12u && d[10] == LIGHT_MAIN_DISPLAY &&
            (d[11] == LIGHT_CONTROL_OFF || d[11] == LIGHT_CONTROL_ON)) {
            const uint8_t dimmed = d[11] == LIGHT_CONTROL_OFF;
            if (dimmed != g_s.display_dimmed) {
                g_s.display_dimmed = dimmed;
                light_update_display();
            }
        }
        // light control (DeviceControl.setLights from Java, the backlight at boot): request payload 01|03 05 00 ...
        // Success is an all-zero payload (an echo of the request reads as KErrGeneral).
        uint8_t p[16] = { 0 };
        reply(d, p, 16, 16, -1, -1);
        logt("ssi: isi 3a 05 %02x -> light reply", f->n > 10u ? d[10] : 0);
        frame_mark("L");
        return;
    }
    if (res == 0x77u && msg == 0x01u) {
        // A modem tone (key click, DTMF), played by mon/dsp.c. Payload from byte 10: +0x0F level, +0x1A
        // program length (BE), +0x1C the program. MmfIsaTone (dispatch at 0x504900d4 in v5.1003) takes
        // reply 0x02 status 0 as playing (non-zero ends it with an error) and indication 0x09 as the end, the
        // one its object subscribes to (77 09). Without the end the tone stays playing in the phone's sound
        // policy and holds off other sounds. A tone it stopped itself needs no end (ignored in that state).
        const uint8_t playing[] = {0, 0};
        uint32_t plen = f->n > 38u ? (uint32_t)d[36] << 8 | d[37] : 0, ms;
        if (38u + plen > f->n)
            plen = f->n > 38u ? f->n - 38u : 0;
        // +0x08 (d[18]): the key a keypad tone is for, 0xFF in the frame sent as it comes up
        ms = dsp_tone_play(d + 38, plen, f->n > 25u ? d[25] : 0, f->n > 18u ? d[18] : 0);
        if (!ms || g_logt) {    // dropped, or the event log is on: the whole frame
            static const char hx[] = "0123456789abcdef";
            char t[3 * 96 + 1];
            uint32_t m = f->n < 96u ? f->n : 96u;
            for (k = 0; k < m; k++) {
                t[3 * k] = hx[d[k] >> 4];
                t[3 * k + 1] = hx[d[k] & 15u];
                t[3 * k + 2] = ' ';
            }
            t[3 * m] = 0;
            logf("ssi: tone frame %u: %s", f->n, t);
        }
        reply(d, playing, sizeof playing, sizeof playing, -1, 0x02);
        logt("ssi: isi 77 01 -> tone %u ms", ms);
        for (k = 0; k < 10u; k++)
            g_s.tone_req[k] = d[k];
        at(ms * 32768u / 1000u + 1u, EV_TONE_DONE, ++g_s.tone_gen, 0);
        return;
    }
    if (res == 0x77u && msg == 0x07u) {
        dsp_tone_stop();
        g_s.tone_gen++;                     // no end message for a stopped tone
    }
    if (res == 0x0bu && msg == 0x14u)
        media_volume(d, len);
    if (res) {
        // unmodelled request: msgid + 1 with the request payload echoed, zero padded to 16 bytes
        uint32_t n = ((uint32_t)d[4] | (uint32_t)d[5] << 8) + 6u;
        uint8_t p[16];
        for (k = 0; k < 16u; k++)
            p[k] = 10u + k < n && 10u + k < f->n ? d[10u + k] : 0;
        reply(d, p, 16, 16, -1, -1);
        logt("ssi: isi %02x %02x -> echo reply", res, msg);
        return;
    }
    logf("ssi: unhandled res %02x msg %02x", res, msg);
}

static void from_ape(uint32_t ch, uint32_t w)
{
    uint32_t kind = w >> 28, n, k;

    if (ch == 0 && kind == 7u) {
        n = w >> 8 & 0xFFFFu;
        if ((w & 0xFFu) == ((0x73u ^ n >> 8 ^ n) & 0xFFu))
            at(1, EV_TO_APE, 0, 0x83000000u);       // type 8: ready to receive
    } else if (ch == 0 && kind == 8u && g_s.has_sending) {
        g_s.has_sending = 0;                        // the APE armed its receive DMA
        for (k = 0; k < g_s.sending.n; k += 4u)
            receive(3, (uint32_t)g_s.sending.d[k] | (uint32_t)g_s.sending.d[k + 1] << 8 |
                       (uint32_t)g_s.sending.d[k + 2] << 16 | (uint32_t)g_s.sending.d[k + 3] << 24);
        at(2, EV_NEXT, 0, 0);
    } else if (ch == 0 && kind == 0xCu) {
        at(1, EV_NEXT, 0, 0);
    }
}

static void from_ape_data(const uint8_t *d, uint32_t n)
{
    struct sframe *f = &g_s.msg[g_s.msg_w % MSG_N];
    uint32_t k;

    if (n > FRAME_MAX)
        n = FRAME_MAX;
    for (k = 0; k < n; k++)
        f->d[k] = d[k];
    f->n = n;
    at(1, EV_TO_APE, 0, 0xC3000000u);       // type C: frame received
    at(3, EV_MESSAGE, g_s.msg_w % MSG_N, 0);
    g_s.msg_w++;
}

static void gdd_start(uint32_t n)
{
    uint32_t src = gdd(n, 8) | gdd(n, 0xA) << 16, dst = gdd(n, 0xC) | gdd(n, 0xE) << 16, count = gdd(n, 0x10);
    const uint32_t b = SSI_BASE;

    if (dst - (b + SST + 0x80u) < 0x20u) {
        const uint8_t *p = guest_pa_ptr(src, count * 4u);
        if (p)
            from_ape_data(p, count * 4u);
        else
            logf("ssi: gdd%u send from %08x not in guest RAM", n, src);
        gdd_done(n);
    } else if (src - (b + SSR + 0x80u) < 0x20u) {
        g_s.wait[n].on = 1;
        g_s.wait[n].ch = (src - b - SSR - 0x80u) >> 2;
        g_s.wait[n].dst = dst;
        g_s.wait[n].count = count;
        gdd_fill();
    }
}

// ---------------------------------------------------------------- model interface

void ssi_reset(void)
{
    if (!g_clk_gt)
        g_clk_gt = gtime();
    uint8_t *p = (uint8_t *)&g_s;
    uint32_t i;

    for (i = 0; i < sizeof g_s; i++)
        p[i] = 0;
    g_s.sim_present = !(ST->boot_opts & N70BOOT_NO_SIM);
    g_s.mtc_state = MTC_NORMAL;
    g_s.display_brightness = LIGHT_LEVEL_DEFAULT;
    light_update_display();
    unsigned battery = ST->boot_opts >> N70BOOT_BATTERY_SHIFT & 15u;
    ST->battery_menu = battery;
    g_s.battery_bars = battery <= 7u ? 7u - battery : 7u;
    g_s.charger = battery == N70BAT_CHARGING ? N70CHARGER_FULL : N70CHARGER_UNPLUGGED;
    if (!(ST->boot_opts & N70BOOT_HOST_SIGNAL)) {
        g_s.signal[0] = 100;
        g_s.signal[1] = 65;
    }
    logf("ssi: SIM %s", g_s.sim_present ? "inserted" : "removed");
    dev_gpio_input(0, 12, 1);               // CAWAKE inactive (high)
}

void ssi_tick(uint32_t n)
{
    struct ev due[EV_N];
    uint32_t nd = 0, i, k = 0;

    g_s.now += n;
    if ((ST->boot_opts & N70BOOT_INTERNET_SETUP) && !g_s.provision_sent &&
        g_s.provision_auto_tries < PROVISION_RETRY_LIMIT && g_s.network_registered &&
        (!g_s.provision_auto_tries || (int32_t)(g_s.now - g_s.provision_retry_at) >= 0) &&
        ssi_internet_setup() == N70PROV_SENT)
        g_s.provision_auto_tries++;
    if (g_s.packet_active && NET->magic == N70_NET_MAGIC)
        packet_receive();
    if (g_s.clock_none == 1u && ST->clock_unix) {
        g_s.clock_none = 0;
        clock_msg(g_s.clock_req, sizeof g_s.clock_req, 0x0Au);
    }
    for (i = 0; i < g_s.nev; i++) {
        if ((int32_t)(g_s.ev[i].t - g_s.now) <= 0)
            due[nd++] = g_s.ev[i];
        else
            g_s.ev[k++] = g_s.ev[i];
    }
    g_s.nev = k;
    for (i = 0; i < nd; i++) {
        switch (due[i].kind) {
        case EV_TO_APE: to_ape(due[i].a, due[i].b); break;
        case EV_CAWAKE: set_cawake(due[i].a); break;
        case EV_NEXT: next_frame(); break;
        case EV_MESSAGE: on_message(&g_s.msg[due[i].a]); break;
        case EV_TONE_DONE:
            if (due[i].a == g_s.tone_gen) {
                const uint8_t ended[] = {0, 0};
                reply(g_s.tone_req, ended, sizeof ended, sizeof ended, -1, 0x09);
                logt("ssi: tone ended -> isi 77 09");
            }
            break;
        case EV_SETUP_CHECK:
            // the APE answers "modem ready" with its link setup request within ms: if it has not, say it
            // again, a few times
            if (!g_s.setup && g_s.setup_tries++ < 5u) {
                logf("ssi: no link setup request yet, modem ready again (#%u)", g_s.setup_tries);
                to_ape(0, 0x00000000u);
                at(2, EV_TO_APE, 0, 0x10000000u);
                at(8192, EV_SETUP_CHECK, 0, 0);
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
        if (g_s.gdd_csr[n] & reg(GDD + 0x804u + 0x40u * n))
            m[line >> 5] |= 1u << (line & 31u);
    }
}

void ssi_gpio(uint32_t bank, uint32_t old, uint32_t now)
{
    if (bank == 3 && ((old ^ now) >> 3 & 1u)) {     // ACWAKE: GPIO4 bit 3
        if ((now >> 3 & 1u) && !g_s.cawake)
            at(2, EV_CAWAKE, 1, 0);                 // stays awake once the APE has called it
    }
}

uint32_t ssi_read(uint32_t off, unsigned size)
{
    uint32_t n, v, ch;

    (void)size;
    if (off == SST + 0x10u)
        return 0;                               // transmit buffers always drained
    if (off == SSR + 0x10u) {
        for (v = 0, n = 0; n < 8; n++)
            if (g_s.rx_w[n] != g_s.rx_r[n])
                v |= 1u << n;
        return v;
    }
    if (off - (SSR + 0x80u) < 0x20u) {
        ch = (off - SSR - 0x80u) >> 2;
        return g_s.rx_w[ch] != g_s.rx_r[ch] ? g_s.rx[ch][g_s.rx_r[ch]++ % RXN] : 0;
    }
    if (off >= GDD + 0x800u && off < GDD + 0xA00u && (off - GDD - 0x800u) % 0x40u == 6u) {
        n = (off - GDD - 0x800u) / 0x40u;
        v = g_s.gdd_csr[n];
        g_s.gdd_csr[n] = 0;
        return v;
    }
    return reg(off);
}

void ssi_write(uint32_t off, unsigned size, uint32_t v)
{
    (void)size;
    g_s.r[(off >> 1) & 0xFFFu] = v;
    if (off >= GDD + 0x800u && off < GDD + 0xA00u && (off - GDD - 0x800u) % 0x40u == 2u && (v & 0x80u))
        gdd_start((off - GDD - 0x800u) / 0x40u);
    if (off - (SST + 0x80u) < 0x20u) {
        from_ape((off - SST - 0x80u) >> 2, v);
    } else if (off == SST + 0x20u && (v & 1u)) {
        // ssi.pdd writes SST+0x20 = 1 once the link is configured: link up, then modem ready
        at(4, EV_TO_APE, 0, 0x00000000u);
        at(6, EV_TO_APE, 0, 0x10000000u);
        at(8192, EV_SETUP_CHECK, 0, 0);     // 250 ms
        logf("ssi: link enabled");
    }
}
