// SPDX-License-Identifier: GPL-3.0-or-later
// The modem's packet data: a GPRS context (GPDS) and the Phonet pipe its IPv4 packets go through. n70net has the
// other end of the queues.
#include "mon.h"
#include "modem.h"

enum { GPDS_LL_CONFIGURE_REQ = 0x00, GPDS_CONTEXT_ID_CREATE_REQ = 0x02, GPDS_CONTEXT_ID_CREATE_IND = 0x04,
       GPDS_CONTEXT_CONFIGURE_REQ = 0x06, GPDS_CONTEXT_ACTIVATE_REQ = 0x08, GPDS_CONTEXT_ACTIVATE_IND = 0x0A,
       GPDS_CONTEXT_DEACTIVATE_REQ = 0x0B, GPDS_CONTEXT_DEACTIVATE_IND = 0x0D, GPDS_CONFIGURE_REQ = 0x11,
       GPDS_ATTACH_REQ = 0x13, GPDS_ATTACH_IND = 0x15, GPDS_DETACH_REQ = 0x16, GPDS_DETACH_IND = 0x18,
       GPDS_STATUS_REQ = 0x19, GPDS_TRANSFER_STATUS_IND = 0x1E, GPDS_CONTEXT_AUTH_REQ = 0x20,
       GPDS_CONTEXT_ACTIVATING_IND = 0x25 };
// PIPE: about the pipe as a whole; PEP: to and from one of its ends
enum { PIPE_CREATE_REQ = 0x00, PIPE_REMOVE_REQ = 0x02, PIPE_RESET_REQ = 0x04, PIPE_ENABLE_REQ = 0x06,
       PIPE_DISABLE_REQ = 0x0A, PIPE_DATA = 0x20, PIPE_DATA_ALIGNED = 0x21, PEP_CONNECT_REQ = 0x40,
       PEP_CONNECT_RESP = 0x41, PEP_DISCONNECT_REQ = 0x42, PEP_DISCONNECT_RESP = 0x43, PEP_ENABLE_REQ = 0x46,
       PEP_ENABLE_RESP = 0x47, PEP_DISABLE_REQ = 0x4C, PEP_DISABLE_RESP = 0x4D, PEP_STATUS_IND = 0x60,
       PIPE_CREATED_IND = 0x61, PIPE_ENABLED_IND = 0x64 };
enum { NAME_QUERY_REQ = 0x01 };

static struct {
    uint8_t attached, cid, pipe;
    uint8_t device, object;                 // the pipe's end in the phone
    uint8_t apn_len, apn[104];
    uint8_t active;
    uint8_t header[ISI_HEADER];             // of the last packet from the phone
} g_p;

_Static_assert(sizeof(struct n70_net) <= PL_NET_SIZE, "packet queues exceed the reserved memory");

static void to_endpoint(const uint8_t *d, uint8_t msg, const uint8_t *payload, uint32_t n)
{
    uint8_t hdr[ISI_HEADER];

    memcpy(hdr, d, sizeof hdr);
    hdr[2] = g_p.device;
    hdr[7] = g_p.object;
    isi_indicate(hdr, msg, payload, n);
}

static void set_active(uint8_t active)
{
    if (g_p.active == active)
        return;
    g_p.active = active;
    dsb();
    NET->connection = ((NET->connection + 2u) & ~1u) | active;
}

static void transmit(const uint8_t *d, uint32_t len)
{
    const uint32_t offset = d[9] == PIPE_DATA_ALIGNED ? 12u : 11u;
    if (!g_p.active || NET->magic != N70_NET_MAGIC || len < offset + 20u ||
        d[10] != g_p.pipe || d[7] != g_p.object)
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
    for (uint32_t i = 0; i < sizeof g_p.header; i++)
        g_p.header[i] = d[i];
    dsb();
    ring->write = wr + 1u;
}

static void packet_receive(void)
{
    volatile struct n70_net_ring *ring = &NET->to_guest;
    const uint32_t rd = ring->read, wr = ring->write;
    if (rd == wr || !g_p.object || link_room() <= 2u)
        return;
    dsb();
    volatile const struct n70_net_packet *slot = &ring->packets[rd % N70_NET_SLOTS];
    const uint32_t size = slot->len;
    if (slot->generation == NET->connection && size >= 20u && size <= N70_NET_MTU) {
        uint8_t payload[2 + N70_NET_MTU];
        const uint32_t header = g_p.header[9] == PIPE_DATA_ALIGNED ? 2u : 1u;
        payload[0] = g_p.pipe;
        payload[1] = 0;
        for (uint32_t i = 0; i < size; i++)
            payload[header + i] = slot->ip[i];
        to_endpoint(g_p.header, g_p.header[9], payload, size + header);
    }
    dsb();
    ring->read = rd + 1u;
}

static int pipe_message(const uint8_t *d, uint32_t len)
{
    const uint8_t msg = d[9];
    const uint8_t cid = len > 10u ? d[10] : 0u;

    switch (msg) {
    case PIPE_CREATE_REQ: {
        if (len < 20u)
            return 0;
        if (g_p.pipe) {
            const uint8_t busy[] = {0xFF, 5, 0, 0};
            isi_send(d, ISI_NEXT, busy, sizeof busy);
            return 1;
        }
        const uint8_t p[] = {1, 0, 0, 0};
        g_p.pipe = p[0];
        g_p.device = d[12];
        g_p.object = d[13];
        isi_send(d, ISI_NEXT, p, sizeof p);
        const uint8_t endpoint[] = {1, d[10], d[18], 0, 0, 0};
        to_endpoint(d, PEP_CONNECT_REQ, endpoint, sizeof endpoint);
        return 1;
    }
    case PIPE_REMOVE_REQ:
    case PIPE_RESET_REQ:
    case PIPE_ENABLE_REQ:
    case PIPE_DISABLE_REQ: {
        const uint8_t p[] = {cid, cid == g_p.pipe ? 0 : 1};
        isi_send(d, ISI_NEXT, p, sizeof p);
        if (p[1] == 0 && msg != PIPE_RESET_REQ) {
            to_endpoint(d, msg == PIPE_REMOVE_REQ ? PEP_DISCONNECT_REQ : msg == PIPE_ENABLE_REQ ? PEP_ENABLE_REQ :
                            PEP_DISABLE_REQ, p, sizeof p);
            if (msg == PIPE_REMOVE_REQ) {
                set_active(0);
                g_p.pipe = 0;
                g_p.cid = 0;
            }
        }
        return 1;
    }
    case PEP_CONNECT_RESP: {
        const uint8_t created[] = {cid, 1, 3, 4, 1, 1};
        if (cid == g_p.pipe && len >= 12u && d[11] == 0)
            to_endpoint(d, PIPE_CREATED_IND, created, sizeof created);
        return 1;
    }
    case PEP_ENABLE_RESP: {
        const uint8_t enabled[] = {cid, 0}, ready[] = {cid, 0, 0, 0, 0, 2};
        if (cid == g_p.pipe && len >= 12u && d[11] == 0) {
            to_endpoint(d, PIPE_ENABLED_IND, enabled, sizeof enabled);
            to_endpoint(d, PEP_STATUS_IND, ready, sizeof ready);
        }
        return 1;
    }
    case PEP_DISCONNECT_RESP:
    case PEP_DISABLE_RESP:
    case PEP_STATUS_IND:
        return 1;
    case PIPE_DATA:
    case PIPE_DATA_ALIGNED:
        transmit(d, len);
        return 1;
    default:
        return 0;
    }
}

static void keep_apn(const uint8_t *d, uint32_t len)
{
    for (uint32_t offset = 16; offset + 2u <= len;) {
        const uint32_t size = d[offset + 1u];
        if (size < 2u || size > len - offset)
            break;
        if (d[offset] == 5u && size >= 4u && size <= sizeof g_p.apn &&
            d[offset + 2u] != 0 && d[offset + 2u] <= size - 3u) {
            for (uint32_t i = 0; i < size; i++)
                g_p.apn[i] = d[offset + i];
            g_p.apn_len = (uint8_t)size;
        }
        offset += size;
    }
}

static void activate(const uint8_t *d, uint8_t cid)
{
    const uint8_t r[] = {cid, cid && cid == g_p.cid && NET->magic == N70_NET_MAGIC ? 1 : 2, 0};
    isi_send(d, ISI_NEXT, r, sizeof r);
    if (r[1] == 1) {
        const uint8_t active[] = {cid, 3, 4, 8, 0, 4, 10, 0, 2, 15,
            0x0D, 8, 0, 4, 10, 0, 2, 3, 0x0E, 8, 0, 4, 10, 0, 2, 3};
        // NOKIATSY requires an APN sub-block, even with no APN in Settings.
        static const uint8_t fallback[] = {5, 12, 6, 'm', 'i', 's', 't', 'e', 'r', 0, 0, 0};
        uint8_t activating[6 + sizeof g_p.apn] = {cid, 0, 0x21, 0, 0, 1};
        const uint8_t apn_n = g_p.apn_len ? g_p.apn_len : sizeof fallback;
        const uint8_t *apn = g_p.apn_len ? g_p.apn : fallback;
        for (uint32_t i = 0; i < apn_n; i++)
            activating[i + 6] = apn[i];
        const uint8_t transfer[] = {1, 2};
        set_active(1);
        isi_indicate(d, GPDS_CONTEXT_ACTIVATING_IND, activating, 6u + apn_n);
        isi_indicate(d, GPDS_CONTEXT_ACTIVATE_IND, active, sizeof active);
        isi_indicate(d, GPDS_TRANSFER_STATUS_IND, transfer, sizeof transfer);
    }
}

static int gpds_message(const uint8_t *d, uint32_t len)
{
    const uint8_t msg = d[9];
    const uint8_t cid = len > 10u ? d[10] : 0u;

    switch (msg) {
    case GPDS_STATUS_REQ: {
        const uint8_t p[12] = {g_p.attached, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                               g_p.attached, g_p.attached ? 2 : 3};
        isi_send(d, ISI_NEXT, p, sizeof p);
        return 1;
    }
    case 0x30: {                            // not known by name
        static const uint8_t p[] = {0, 0, 1, 0, 0x55, 0x55};
        isi_send(d, ISI_NEXT, p, sizeof p);
        return 1;
    }
    case GPDS_CONFIGURE_REQ: {
        static const uint8_t p[] = {1};
        isi_send(d, ISI_NEXT, p, sizeof p);
        return 1;
    }
    case GPDS_ATTACH_REQ: {
        static const uint8_t p[] = {1, 1, 0}, attached[] = {1, 0};
        g_p.attached = 1;
        isi_send(d, ISI_NEXT, p, sizeof p);
        isi_indicate(d, GPDS_ATTACH_IND, attached, sizeof attached);
        return 1;
    }
    case GPDS_DETACH_REQ: {
        static const uint8_t p[] = {1, 0}, detached[] = {0, 0};
        g_p.attached = g_p.cid = 0;
        set_active(0);
        isi_send(d, ISI_NEXT, p, sizeof p);
        isi_indicate(d, GPDS_DETACH_IND, detached, sizeof detached);
        return 1;
    }
    case GPDS_CONTEXT_ID_CREATE_REQ: {
        static const uint8_t p[] = {1, 1};
        g_p.cid = p[0];
        g_p.apn_len = 0;
        isi_send(d, ISI_NEXT, p, sizeof p);
        isi_indicate(d, GPDS_CONTEXT_ID_CREATE_IND, p, 1);
        return 1;
    }
    case GPDS_LL_CONFIGURE_REQ:
    case GPDS_CONTEXT_CONFIGURE_REQ:
    case GPDS_CONTEXT_AUTH_REQ: {
        const uint8_t p[] = {cid, cid == g_p.cid || (msg == GPDS_CONTEXT_CONFIGURE_REQ && cid == 0xFE) ? 1 : 2};
        if (msg == GPDS_CONTEXT_CONFIGURE_REQ && cid == g_p.cid && len >= 16u)
            keep_apn(d, len);
        isi_send(d, ISI_NEXT, p, sizeof p);
        return 1;
    }
    case GPDS_CONTEXT_ACTIVATE_REQ:
        activate(d, cid);
        return 1;
    case GPDS_CONTEXT_DEACTIVATE_REQ: {
        const uint8_t p[] = {cid, 1}, down[] = {cid, 0};
        set_active(0);
        isi_send(d, ISI_NEXT, p, sizeof p);
        isi_indicate(d, GPDS_CONTEXT_DEACTIVATE_IND, down, sizeof down);
        return 1;
    }
    default:
        return 0;
    }
}

void packet_reset(void)
{
    memset(&g_p, 0, sizeof g_p);
}

void packet_tick(void)
{
    if (g_p.active && NET->magic == N70_NET_MAGIC)
        packet_receive();
}

void packet_radio_off(void)
{
    set_active(0);
    g_p.attached = g_p.pipe = g_p.cid = 0;
}

int packet_message(const uint8_t *d, uint32_t len)
{
    const uint8_t msg = d[9];

    if (d[3] == PN_NAME && msg == NAME_QUERY_REQ && len >= 18u &&
        d[14] == 0 && d[15] == 0 && d[16] == 0 && d[17] == PN_GPDS) {
        static const uint8_t name[] = {0, 1, 0, 1, 0, 0, 0, 0, 0, PN_GPDS, 0, 0, 0, 0};
        isi_send(d, ISI_NEXT, name, sizeof name);
        return 1;
    }
    if (!g_modem.sim_present || g_modem.mtc_state == MTC_RF_INACTIVE)
        return 0;
    if (d[3] == PN_PIPE)
        return pipe_message(d, len);
    return d[3] == PN_GPDS && gpds_message(d, len);
}
