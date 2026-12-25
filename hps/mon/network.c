// SPDX-License-Identifier: GPL-3.0-or-later
// What the modem reports about the outside: a made-up SIM, a network called MiSTer, the signal and the battery.
// The phone's objects subscribe to the indications they want.
#include "mon.h"
#include "dev.h"
#include "modem.h"
#include "ssi.h"

enum { SIM_HOME_PLMN = 0x19, SIM_IMSI = 0x1D, SIM_PROVIDER_NAME = 0x21, SIM_OPERATOR_NAME = 0x33,
       SIM_READ_REQ = 0x09, SIM_STATUS_REQ = 0xC0, SIM_IND = 0xEF };
enum { NET_REGISTRATION_REQ = 0x00, NET_REGISTRATION_IND = 0x02, NET_SIGNAL_REQ = 0x0B, NET_SIGNAL_IND = 0x1E,
       NET_RAT_IND = 0x35, NET_REGISTRATION_REQ2 = 0xE0 };
enum { ENERGY_STATE_REQ = 0x08, ENERGY_STATE_RESP = 0x09, ENERGY_BATTERY_REQ = 0x0A, ENERGY_BATTERY_RESP = 0x0B,
       ENERGY_IND = 0x21, MTC_STATE_IND = 0xC0 };
#define SIM_OK          0x01u
#define SIM_ABSENT      0x06u

static const char g_carrier[] = "MiSTer";
static const uint8_t g_home_plmn[] = {0x00, 0xF1, 0x10};    // test network 001/01
static const uint8_t g_sim_imsi[] = {8, 0x09, 0x10, 0x10, 0, 0, 0, 0, 0x10};    // 001010000000001
#define CARRIER_CHARS (sizeof g_carrier - 1u)
#define NETWORK_NAME_SIZE ((6u + 2u * CARRIER_CHARS + 3u) & ~3u)

// what an object subscribed to
enum { NET_REGISTRATION = 1u, NET_SIGNAL = 2u, NET_RAT = 4u, SIM_INIT = 8u, MTC_STATE = 16u,
       ENERGY_STATUS = 32u };
struct subscription {
    uint8_t events, receiver, sender;
};
#define OBJECTS         256u

static struct {
    uint8_t registered;
    uint8_t signal[2];                      // percent and dBm magnitude
    uint8_t battery_bars, charger;
    struct subscription subscriptions[OBJECTS];
} g_n;

static void carrier_ucs2(uint8_t *p)
{
    for (unsigned i = 0; i < CARRIER_CHARS; ++i) {
        p[2 * i] = 0;
        p[2 * i + 1] = (uint8_t)g_carrier[i];
    }
}

static int network_has_service(void)
{
    return g_modem.sim_present && g_modem.mtc_state != MTC_RF_INACTIVE && g_n.registered;
}

// RM-84 NokiaTSY reads the common name plus short and long name subblocks.
// It expects a UCS-2 character count at byte 5 and big-endian text from byte 6.
static void network_registration(const uint8_t *d, uint8_t message)
{
    if (!network_has_service()) {
        uint8_t registration = g_modem.sim_present ? 0x05 : SIM_ABSENT;
        if (g_modem.mtc_state == MTC_RF_INACTIVE)
            registration = 0x08; // radio off
        const uint8_t status[] = {0, 1, 0x00, 8, registration, registration == 0x05 ? 0x02 : 0, 0, 0, 0, 0};
        isi_send(d, message, status, sizeof status);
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
    isi_send(d, message, p, sizeof p);
}

// Message 0x0B starts with success and a block count. The 0x21 indication
// starts with the big-endian power-info event (8) and puts the count at frame +0x0F.
// Sub-block 0x15 is battery health. The virtual gauge can show any number of
// bars without reporting the physical low, empty or critical battery states.
enum { ENERGY_BATTERY_NORMAL = 1u, ENERGY_CHARGING_ACTIVE = 2u };

static void energy_status(const uint8_t *address, uint8_t message)
{
    uint8_t p[] = {0, 8, 0, 0, message == ENERGY_BATTERY_RESP, 2, 0x15, 4, ENERGY_BATTERY_NORMAL, 0,
                   0x16, 4, 0, g_n.battery_bars};
    unsigned skip = message == ENERGY_IND ? 0u : 4u;
    isi_send(address, message, p + skip, sizeof p - skip);
}

void modem_set_battery(uint32_t state)
{
    uint8_t bars = (uint8_t)state, charger = (uint8_t)(state >> 8);
    if (bars > 7 || (state >> 16) || (charger != N70CHARGER_UNPLUGGED &&
        charger != N70CHARGER_CHARGING && charger != N70CHARGER_FULL))
        return;
    if (bars == g_n.battery_bars && charger == g_n.charger)
        return;
    int charger_changed = charger != g_n.charger;
    g_n.battery_bars = bars;
    g_n.charger = charger;
    mlog("ssi: battery %u bars, charger %u", bars, charger);
    for (unsigned object = 0; object < OBJECTS; ++object) {
        const struct subscription *s = &g_n.subscriptions[object];
        if (s->events & ENERGY_STATUS) {
            const uint8_t address[10] = {0, s->receiver, s->sender, PN_ENERGY, 0, 0, 0, (uint8_t)object};
            energy_status(address, ENERGY_IND);
            // Event 4 makes NokiaDSY request the general energy state, which
            // drives the native charging animation independently of the bar count.
            if (charger_changed) {
                const uint8_t state_changed[] = {0, 4, 0, 0, 0, 0};
                isi_send(address, ENERGY_IND, state_changed, sizeof state_changed);
            }
        }
    }
}

static void notify_subscriber(uint8_t object, uint8_t events)
{
    const struct subscription *s = &g_n.subscriptions[object];
    const uint8_t address[10] = {0, s->receiver, s->sender, PN_NETWORK, 0, 0, 0, object};
    const uint8_t gsm[] = {0, 1, 0x2C, 8, 1, 1, 0, 0, 0, 0, 0};

    if (events & SIM_INIT) {
        const uint8_t sim_address[10] = {0, s->receiver, s->sender, PN_SIM, 0, 0, 0, object};
        const uint8_t ready[] = {0x0D, 0x0B, 8, 0, 0}; // SIM info: initialization complete
        isi_send(sim_address, SIM_IND, ready, sizeof ready);
        mlog("ssi: SIM ready -> %02x", object);
    }
    if ((events & NET_RAT) && network_has_service())
        isi_send(address, NET_RAT_IND, gsm, sizeof gsm);
    if (events & NET_REGISTRATION)
        network_registration(address, NET_REGISTRATION_IND);
    if (events & NET_SIGNAL) {
        const uint8_t no_signal[] = {0, 0};
        const uint8_t *signal = network_has_service() ? g_n.signal : no_signal;
        isi_send(address, NET_SIGNAL_IND, signal, sizeof g_n.signal);
    }
}

void modem_set_signal(uint32_t signal)
{
    uint8_t percent = (uint8_t)signal, magnitude = (uint8_t)(signal >> 8);
    if (percent > 100 || magnitude > 127 || (signal >> 16))
        return;
    if (g_n.signal[0] == percent && g_n.signal[1] == magnitude)
        return;
    g_n.signal[0] = percent;
    g_n.signal[1] = magnitude;
    mlog("ssi: signal level %u/100", percent);
    if (!g_n.registered || !network_has_service())
        return;
    for (unsigned object = 0; object < OBJECTS; ++object)
        if (g_n.subscriptions[object].events & NET_SIGNAL)
            notify_subscriber((uint8_t)object, NET_SIGNAL);
}

static void network_register(void)
{
    g_n.registered = 1;
    mlog("ssi: virtual network registered");
    for (unsigned object = 0; object < OBJECTS; ++object)
        if (g_n.subscriptions[object].events)
            notify_subscriber((uint8_t)object, g_n.subscriptions[object].events);
}

void network_subscribe(const uint8_t *d, uint32_t len)
{
    uint8_t events = 0;
    for (uint32_t i = 11; i + 1u < len; i += 2) {
        if (d[i] == PN_SIM && d[i + 1] == SIM_IND)
            events |= SIM_INIT;
        if (d[i] == PN_MTC && d[i + 1] == MTC_STATE_IND)
            events |= MTC_STATE;
        if (d[i] == PN_ENERGY && d[i + 1] == ENERGY_IND)
            events |= ENERGY_STATUS;
        if (d[i] != PN_NETWORK)
            continue;
        switch (d[i + 1]) {
        case NET_REGISTRATION_IND:
            events |= NET_REGISTRATION;
            break;
        case NET_SIGNAL_IND:
            events |= NET_SIGNAL;
            break;
        case NET_RAT_IND:
            events |= NET_RAT;
            break;
        }
    }
    g_n.subscriptions[d[10]] = (struct subscription){events, d[1], d[2]};
    if (g_n.registered && (events & ~MTC_STATE))
        notify_subscriber(d[10], events);
}

void network_mtc_changed(uint8_t old_state)
{
    uint8_t state = g_modem.mtc_state;
    const uint8_t payload[] = {state, 0x04}; // MTC_READY
    for (unsigned object = 0; object < OBJECTS; ++object) {
        const struct subscription *s = &g_n.subscriptions[object];
        if (!g_modem.sim_present && state == MTC_RF_INACTIVE && (s->events & SIM_INIT)) {
            const uint8_t address[10] = {0, s->receiver, s->sender, PN_SIM, 0, 0, 0, (uint8_t)object};
            const uint8_t absent[] = {0x0D, SIM_ABSENT, 5, 0, 0};
            isi_send(address, SIM_IND, absent, sizeof absent);
        }
        if (s->events & MTC_STATE) {
            const uint8_t address[10] = {0, s->receiver, s->sender, PN_MTC, 0, 0, 0, (uint8_t)object};
            mlog("ssi: MTC state %02x ready -> %02x", state, object);
            isi_send(address, MTC_STATE_IND, payload, sizeof payload);
        }
        if (g_n.registered && (state == MTC_RF_INACTIVE) != (old_state == MTC_RF_INACTIVE)) {
            uint8_t events = s->events & (NET_RAT | NET_REGISTRATION | NET_SIGNAL);
            if (events)
                notify_subscriber((uint8_t)object, events);
        }
    }
}

static int sim_data(const uint8_t *d, uint32_t len)
{
    if (len <= 10u)
        return 0;
    uint8_t p[52] = {d[10], g_modem.sim_present ? SIM_OK : SIM_ABSENT};
    uint32_t size;

    switch (d[9]) {
    case SIM_STATUS_REQ: // card state and lock state have different layouts
        if (d[10] > 1u)
            return 0;
        size = d[10] ? 2u : 6u;
        p[2] = g_modem.sim_present;
        break;
    case SIM_HOME_PLMN:
        if (d[10] != 0x2Fu)
            return 0;
        size = 2u + sizeof g_home_plmn;
        if (g_modem.sim_present)
            for (unsigned i = 0; i < sizeof g_home_plmn; ++i)
                p[2 + i] = g_home_plmn[i];
        break;
    case SIM_IMSI:
        if (d[10] != 0x2Du)
            return 0;
        size = 2u + sizeof g_sim_imsi;
        if (g_modem.sim_present)
            for (unsigned i = 0; i < sizeof g_sim_imsi; ++i)
                p[2 + i] = g_sim_imsi[i];
        break;
    case SIM_PROVIDER_NAME: // 17 UCS-2 code units including terminator
        if (d[10] != 0x2Cu)
            return 0;
        size = 38;
        if (g_modem.sim_present)
            carrier_ucs2(p + 2);
        break;
    case SIM_OPERATOR_NAME: // 25 fixed-width UCS-2 code units
        if (d[10] != 0x3Eu)
            return 0;
        size = sizeof p;
        if (g_modem.sim_present)
            carrier_ucs2(p + 2);
        break;
    default:
        return 0;
    }
    isi_send(d, ISI_NEXT, p, size);
    // With subscriptions, allow a real searching-to-home transition after the SIM
    // name becomes available. The standby listeners are active by this exchange.
    if (d[9] == SIM_OPERATOR_NAME && g_modem.sim_present && !g_n.registered)
        network_register();
    return 1;
}

int sim_message(const uint8_t *d, uint32_t len)
{
    if (!g_modem.sim_present && d[9] == SIM_READ_REQ && len > 10u) {
        const uint8_t absent[] = {d[10], SIM_ABSENT};
        isi_send(d, ISI_NEXT, absent, sizeof absent);
        return 1;
    }
    return sim_data(d, len);
}

int network_message(const uint8_t *d)
{
    uint8_t strength[] = {0, 1, 0x04, 4, 0, 0};

    if (d[9] == NET_REGISTRATION_REQ || d[9] == NET_REGISTRATION_REQ2) {
        network_registration(d, (uint8_t)(d[9] + 1u));
        return 1;
    }
    if (d[9] != NET_SIGNAL_REQ)
        return 0;
    if (network_has_service()) {
        strength[4] = g_n.signal[0];
        strength[5] = g_n.signal[1];
    }
    isi_send(d, ISI_NEXT, strength, sizeof strength);
    return 1;
}

int energy_message(const uint8_t *d)
{
    if (d[9] == ENERGY_STATE_REQ) {
        // General energy state is independent of battery health. Charging starts the native animation, normal (1) and
        // full (4) stop it.
        const uint8_t state = g_n.charger == N70CHARGER_CHARGING ? ENERGY_CHARGING_ACTIVE : g_n.charger;
        const uint8_t p[] = {1, 1, 0x13, 4, state, 0};
        isi_send(d, ENERGY_STATE_RESP, p, sizeof p);
        return 1;
    }
    if (d[9] != ENERGY_BATTERY_REQ)
        return 0;
    energy_status(d, ENERGY_BATTERY_RESP);
    return 1;
}

int network_registered(void)
{
    return g_n.registered;
}

void network_reset(void)
{
    unsigned battery = ST->boot_opts >> N70BOOT_BATTERY_SHIFT & 15u;

    memset(&g_n, 0, sizeof g_n);
    ST->battery_menu = battery;
    g_n.battery_bars = battery <= 7u ? 7u - battery : 7u;
    g_n.charger = battery == N70BAT_CHARGING ? N70CHARGER_FULL : N70CHARGER_UNPLUGGED;
    if (!(ST->boot_opts & N70BOOT_HOST_SIGNAL)) {
        g_n.signal[0] = 100;
        g_n.signal[1] = 65;
    }
}
