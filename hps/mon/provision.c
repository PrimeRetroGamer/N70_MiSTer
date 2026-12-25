// SPDX-License-Identifier: GPL-3.0-or-later
// The SMS with the phone's Internet settings, sent once as an operator would.
#include "mon.h"
#include "dev.h"
#include "modem.h"
#include "ssi.h"

#define RETRY_DELAY     (15u * 32768u)
#define RETRY_LIMIT     12u
enum { SMS_ROUTING_REQ = 0x06, SMS_DELIVER_IND = 0x08, SMS_DELIVER_REPORT = 0x09 };
#define CAUSE_NOT_READY 0x6Fu

static struct {
    uint8_t route[ISI_HEADER];              // who takes incoming SMS
    uint8_t started, sent, tries;
    uint32_t retry_at;
} g_p;

static uint8_t bcd(uint32_t number)
{
    return (uint8_t)((number % 10u) << 4 | (number / 10u));
}

uint32_t provision_send(void)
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
    if (NET->magic != N70_NET_MAGIC || !g_modem.sim_present || g_modem.mtc_state == MTC_RF_INACTIVE)
        return N70PROV_DISABLED;
    if (g_p.sent)
        return N70PROV_ALREADY_SENT;
    if (!network_registered() || !g_p.route[7] || !link_room())
        return N70PROV_WAIT;

    const uint32_t t = clock_mister();
    uint32_t year, month, day;
    clock_date(t, &year, &month, &day);
    uint8_t *const stamp = payload + 22u + 7u;
    stamp[0] = bcd(year % 100u);
    stamp[1] = bcd(month);
    stamp[2] = bcd(day);
    stamp[3] = bcd(t / 3600u % 24u);
    stamp[4] = bcd(t / 60u % 60u);
    stamp[5] = bcd(t % 60u);
    for (uint32_t i = 0; i < push_size; i++)
        payload[22u + 15u + 7u + i] = push[i];
    g_p.sent = 1;
    g_p.retry_at = link_now() + RETRY_DELAY;
    isi_indicate(g_p.route, SMS_DELIVER_IND, payload, sizeof payload);
    return N70PROV_SENT;
}

void provision_reset(void)
{
    memset(&g_p, 0, sizeof g_p);
}

// An SMS that comes during the first-time setup screens is taken without its tone.
void provision_phone_started(void)
{
    g_p.started = 1;
}

void provision_tick(void)
{
    if (!(ST->boot_opts & N70BOOT_INTERNET_SETUP) || !g_p.started || g_p.sent || g_p.tries >= RETRY_LIMIT ||
        !network_registered())
        return;
    if (g_p.tries && (int32_t)(link_now() - g_p.retry_at) < 0)
        return;
    if (provision_send() == N70PROV_SENT)
        g_p.tries++;
}

int sms_message(const uint8_t *d, uint32_t len)
{
    static const uint8_t ok[6];

    if (d[9] == SMS_ROUTING_REQ) {
        memcpy(g_p.route, d, sizeof g_p.route);
        if (NET->magic != N70_NET_MAGIC)
            return 0;
        isi_send(d, ISI_NEXT, ok, sizeof ok);
        return 1;
    }
    if (d[9] != SMS_DELIVER_REPORT || len < 12u || !g_p.sent)
        return 0;
    if (d[8] == SMS_DELIVER_IND && d[10] == 0u) {
        mlog("ssi: Internet configuration SMS accepted");
    } else {
        g_p.sent = 0;
        // A clean phone can register before its message store is ready. Only that early rejection is retried, like
        // store-and-forward SMS.
        if (d[11] != CAUSE_NOT_READY)
            g_p.tries = RETRY_LIMIT;
        mlog("ssi: Internet configuration SMS rejected, cause %02x", d[11]);
    }
    isi_send(d, ISI_NEXT, ok, sizeof ok);
    return 1;
}
