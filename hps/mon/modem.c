// SPDX-License-Identifier: GPL-3.0-or-later
// The made-up modem's messages: which part answers a request, and the fixed answers. Requests nobody knows are
// echoed, which most of the phone takes as success.
#include "mon.h"
#include "dev.h"
#include "dsp.h"
#include "modem.h"

enum { MEDIA_PHONET = 0, MEDIA_LOCAL = 1 };
enum { CTRL_LINK_SETUP = 0x05, CTRL_OBJ = 0x01 };           // resource 0
enum { LOCAL_SUBSCRIBE = 0x00, LOCAL_ECHO = 0x01 };
enum { MTC_STATE_REQ = 0x01, MTC_STATE_QUERY_REQ = 0x02, MTC_STARTUP_DONE = 0x0B,
       MTC_SHUTDOWN_DONE = 0x12, MTC_STATE_RESP = 0x64, MTC_STATE_QUERY_RESP = 0x65 };
enum { SERVICES_FAILED_RESP = 0x02 };
enum { SECURITY_CODE_REQ = 0x01, SECURITY_CODE_FAIL_RESP = 0x03, SECURITY_STARTUP_REQ = 0x11 };
enum { SETTING_WRITE = 0x02, SETTING_READ = 0x04 };
enum { AUDIO_VOLUME = 0x14 };
enum { TONE_START_REQ = 0x01, TONE_START_RESP = 0x02, TONE_STOP_REQ = 0x07, TONE_ENDED_IND = 0x09 };
enum { LIGHT_BRIGHTNESS_READ_REQ = 0x01, LIGHT_BRIGHTNESS_READ_RESP = 0x02, LIGHT_BRIGHTNESS_WRITE_REQ = 0x03,
       LIGHT_BRIGHTNESS_WRITE_RESP = 0x04, LIGHT_CONTROL_REQ = 0x05 };
enum { VIBRA_REQ = 0x67, VIBRA_ON = 1, VIBRA_START = 3, VIBRA_END = 4 };         // others: off
#define LIGHT_BRIGHTNESS_SB   0x10u
#define LIGHT_BRIGHTNESS_MASK 0x40u
#define LIGHT_LEVEL_MIN       0xA3u
#define LIGHT_LEVEL_DEFAULT   0xA5u
#define LIGHT_LEVEL_MAX       0xA7u
#define LIGHT_MAIN_DISPLAY    0x03u
#define LIGHT_CONTROL_OFF     0x02u
#define LIGHT_CONTROL_ON      0x05u
#define VIBRA_DEFAULT         55u           // per cent

struct modem g_modem;
static struct {
    uint8_t brightness, dimmed;             // the display's light
    uint8_t tone_req[ISI_HEADER];           // the last tone request's header, for its end message
    uint32_t tone_gen;
} g_m;

// ---- fixed answers

struct reply {
    uint8_t res, msg, sub;                  // sub: request byte 10, for g_sub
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

// (res, msg) -> reply payload
static const struct reply g_replies[] = {
    Z(0x35, 0x00, 4),
    Z(0x35, 0x02, 4),
    R(0x02, 0x14, -1, 0, 1, 0x0B, 8, 1, 0xFF, 0, 0, 0, 0),     // SMS settings on the SIM: set 1, all fields empty
    R(0x02, 0x16, -1, 0, 1),                                   // how many sets: 1 (on an error it asks forever)
    R(0x02, 0x06, -1, 0, 0),                                   // SMS routing: OK
    Z(0x31, 0x19, 12),
    R(0x1C, 0x2D, -1, 1, 1, 0, 0, 0, 1, 1, 6, 0, 0, 0, 0),
    R(0x59, 0x42, -1, 0, 0),                                   // self-test passed
    R(0x15, 0x03, 0x66, 0, 0),                              // power off: accepted (unanswered, the phone waits 10.7 s)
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

// ---- sending

static void send_isi(const uint8_t *d, int media, int msgid, const uint8_t *payload, uint32_t n)
{
    uint8_t r[FRAME_MAX];
    uint32_t size = ISI_HEADER + n;

    if (size > FRAME_MAX - 4u)
        return;
    memcpy(r, d, ISI_HEADER);
    memcpy(r + ISI_HEADER, payload, n);
    r[0] = (uint8_t)media;
    r[1] = d[2];
    r[2] = d[1];
    r[6] = d[7];
    r[7] = d[6];
    r[9] = msgid >= 0 ? (uint8_t)msgid : (uint8_t)(d[9] + 1u);
    r[4] = (uint8_t)(size - 6u);
    r[5] = (uint8_t)((size - 6u) >> 8);
    link_send(r, size);
}

void isi_send(const uint8_t *d, int msgid, const uint8_t *payload, uint32_t n)
{
    send_isi(d, d[0], msgid, payload, n);
}

void isi_indicate(const uint8_t *d, uint8_t msg, const uint8_t *payload, uint32_t n)
{
    uint8_t hdr[ISI_HEADER];

    memcpy(hdr, d, sizeof hdr);
    hdr[8] = 0;                             // no transaction
    isi_send(hdr, msg, payload, n);
}

void isi_dump(const char *what, const uint8_t *d, uint32_t n, uint32_t msg)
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

// ---- the display's light

static void light_update_display(void)
{
    // The firmware's slider values count down as the display gets brighter.
    present_backlight(g_m.dimmed ? 0u : LIGHT_LEVEL_MAX - g_m.brightness + 1u);
}

static int brightness_message(const uint8_t *d, uint32_t len)
{
    if (d[9] == LIGHT_BRIGHTNESS_READ_REQ) {
        // DSYExtension's brightness query has four reserved bytes and a 16-bit mask.
        // Its 0x02 parser expects one brightness subblock after the status and count.
        if (len != 16u || d[14] != LIGHT_BRIGHTNESS_MASK || d[15] != 0)
            return 0;
        const uint8_t level[] = {0, 1, LIGHT_BRIGHTNESS_SB, 4, g_m.brightness, 0};
        isi_send(d, LIGHT_BRIGHTNESS_READ_RESP, level, sizeof level);
        logt("ssi: main display brightness read: %02x", g_m.brightness);
        return 1;
    }
    if (d[9] == LIGHT_BRIGHTNESS_WRITE_REQ) {
        // The set request can include a spare byte after its single subblock.
        if (len < 16u || d[11] != 1u || d[12] != LIGHT_BRIGHTNESS_SB || d[13] != 4u)
            return 0;
        const int valid = d[14] >= LIGHT_LEVEL_MIN && d[14] <= LIGHT_LEVEL_MAX;
        if (valid && d[14] != g_m.brightness) {
            g_m.brightness = d[14];
            light_update_display();
        }
        const uint8_t status[] = {!valid, 0};
        isi_send(d, LIGHT_BRIGHTNESS_WRITE_RESP, status, sizeof status);
        logt("ssi: main display brightness write: %02x, status %u", d[14], status[0]);
        return 1;
    }
    return 0;
}

static int light_message(const uint8_t *d, uint32_t len)
{
    static const uint8_t ok[16];            // an echo of the request reads as KErrGeneral

    if (brightness_message(d, len))
        return 1;
    if (d[9] != LIGHT_CONTROL_REQ)
        return 0;
    // from Java's DeviceControl.setLights, and the backlight at boot
    if (len >= 12u && d[10] == LIGHT_MAIN_DISPLAY && (d[11] == LIGHT_CONTROL_OFF || d[11] == LIGHT_CONTROL_ON)) {
        const uint8_t dimmed = d[11] == LIGHT_CONTROL_OFF;
        if (dimmed != g_m.dimmed) {
            g_m.dimmed = dimmed;
            light_update_display();
        }
    }
    isi_send(d, ISI_NEXT, ok, sizeof ok);
    logt("ssi: isi 3a 05 %02x -> light reply", len > 10u ? d[10] : 0);
    return 1;
}

// ---- the vibrating motor

// Byte 11: the strength, -100 to 100 per cent (below 0 the motor turns the other way), 0 for the modem's own choice
static int vibra_message(const uint8_t *d, uint32_t len)
{
    uint32_t strength;
    int on;

    if (d[9] != VIBRA_REQ || len < 13u)
        return 0;
    on = d[12] == VIBRA_ON || d[12] == VIBRA_START;
    strength = d[11] < 0x80u ? d[11] : 0x100u - d[11];
    if (!strength)
        strength = VIBRA_DEFAULT;
    if (strength > 100u)
        strength = 100u;
    FPGA_REG(N70C_VIBRA) = on ? strength * 0xFFu / 100u : 0u;
    // success, and who uses the motor now. An echo reads as an error: the phone would not start it
    const uint8_t done[] = {0, d[12] == VIBRA_END ? 0 : d[10]};
    isi_send(d, ISI_NEXT, done, sizeof done);
    logt("ssi: vibra %02x mode %u", d[11], d[12]);
    return 1;
}

// ---- sound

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
            aud_media_volume((uint32_t)d[i + 4u] << 8 | d[i + 5u]);
        i += size;
    }
}

// A modem tone (key click, DTMF), played by tone.c. Payload from byte 10: +0x08 the key a keypad tone is for (0xFF in
// the frame sent as it comes up), +0x0F level, +0x1A program length (BE), +0x1C the program. MmfIsaTone (dispatch at
// 0x504900D4) takes status 0 as playing (non-zero ends it with an error) and the indication as the end. Without the end
// the tone stays playing in the phone's sound policy and holds off other sounds. A tone it stopped itself needs no end.
static void tone_start(const uint8_t *d, uint32_t size)
{
    static const uint8_t playing[2];
    uint32_t n = size > 38u ? (uint32_t)d[36] << 8 | d[37] : 0, ms;

    if (38u + n > size)
        n = size > 38u ? size - 38u : 0;
    ms = tone_play(d + 38, n, size > 25u ? d[25] : 0, size > 18u ? d[18] : 0);
    if (!ms || g_logt)
        isi_dump("tone", d, size, d[9]);
    isi_send(d, TONE_START_RESP, playing, sizeof playing);
    logt("ssi: isi 77 01 -> tone %u ms", ms);
    memcpy(g_m.tone_req, d, sizeof g_m.tone_req);
    link_later((uint32_t)((uint64_t)ms * 32768u / 1000u) + 1u, ++g_m.tone_gen);
}

void modem_event(uint32_t a)
{
    static const uint8_t ended[2];

    if (a != g_m.tone_gen)
        return;
    isi_send(g_m.tone_req, TONE_ENDED_IND, ended, sizeof ended);
    logt("ssi: tone ended -> isi 77 09");
}

static int tone_message(const uint8_t *d, uint32_t size)
{
    if (d[9] == TONE_START_REQ) {
        tone_start(d, size);
        return 1;
    }
    if (d[9] == TONE_STOP_REQ) {
        tone_stop();
        g_m.tone_gen++;                     // no end message for a stopped tone
    }
    return 0;
}

// ---- the phone's state

static int mtc_message(const uint8_t *d, uint32_t len)
{
    if (d[9] == MTC_STATE_QUERY_REQ) {
        const uint8_t state[] = {g_modem.mtc_state, g_modem.mtc_state};
        isi_send(d, MTC_STATE_QUERY_RESP, state, sizeof state);
        return 1;
    }
    if (d[9] == MTC_STATE_REQ && len > 10u) {
        static const uint8_t success[2];
        const uint8_t old_state = g_modem.mtc_state;
        isi_send(d, MTC_STATE_RESP, success, sizeof success);
        g_modem.mtc_state = d[10];
        if (g_modem.mtc_state == MTC_RF_INACTIVE)
            packet_radio_off();
        network_mtc_changed(old_state);
        return 1;
    }
    return 0;
}

// NokiaDSY uses system setting 0x0133 to reflect the MTC radio state.
static int settings_message(const uint8_t *d, uint32_t len)
{
    uint8_t status[16] = {0};               // result byte 0 is success

    if ((d[9] != SETTING_WRITE && d[9] != SETTING_READ) || len < 12u || d[10] != 0x01u || d[11] != 0x33u)
        return 0;
    if (d[9] == SETTING_READ)
        status[14] = g_modem.mtc_state == MTC_RF_INACTIVE;
    isi_send(d, ISI_NEXT, status, sizeof status);
    return 1;
}

static int security_message(const uint8_t *d)
{
    static const uint8_t complete[] = {0x05, 0}, no_sim[16] = {0x16};

    if (d[9] == SECURITY_STARTUP_REQ) {
        isi_send(d, ISI_NEXT, complete, sizeof complete);
        return 1;
    }
    if (d[9] != SECURITY_CODE_REQ || g_modem.sim_present)
        return 0;
    isi_send(d, SECURITY_CODE_FAIL_RESP, no_sim, sizeof no_sim);
    return 1;
}

// Codes for the network, such as *#21# or a number of one or two digits: refused. The phone's telephone server does not
// survive an answer that makes no sense, and the phone stops with it.
static int services_message(const uint8_t *d)
{
    static const uint8_t no_details[4];

    isi_send(d, SERVICES_FAILED_RESP, no_details, sizeof no_details);
    return 1;
}

// ---- requests

static int answer(const uint8_t *d, uint32_t len, uint32_t size)
{
    switch (d[3]) {
    case PN_SMS: return sms_message(d, len);
    case PN_SERVICES: return services_message(d);
    case PN_SECURITY: return security_message(d);
    case PN_SIM: return sim_message(d, len);
    case PN_NETWORK: return network_message(d);
    case PN_MTC: return mtc_message(d, len);
    case PN_ENERGY: return energy_message(d);
    case PN_SETTINGS: return settings_message(d, len);
    case PN_LIGHT: return light_message(d, len);
    case PN_VIBRA: return vibra_message(d, len);
    case PN_WALLET: return wallet_message(d, size);
    case PN_TONE: return tone_message(d, size);
    case PN_CLOCK:
        isi_dump("clock req", d, size, d[9]);
        return clock_message(d, size);
    case PN_AUDIO:
        if (d[9] == AUDIO_VOLUME)
            media_volume(d, len);
        return 0;
    }
    return 0;
}

static const struct reply *find_reply(const struct reply *r, uint32_t n, const uint8_t *d, int sub)
{
    for (; n--; r++)
        if (r->res == d[3] && r->msg == d[9] && (sub < 0 || r->sub == sub))
            return r;
    return 0;
}

static int table_answer(const uint8_t *d, uint32_t size)
{
    const uint32_t sub = size > 10u ? d[10] : 0u;
    uint8_t p[1 + sizeof g_zero] = {0};
    const struct reply *r;

    r = size > 10u ? find_reply(g_sub, sizeof g_sub / sizeof g_sub[0], d, (int)sub) : 0;
    if (!r)
        r = find_reply(g_replies, sizeof g_replies / sizeof g_replies[0], d, -1);
    if (r) {
        memcpy(p, r->p, r->pn);
        isi_send(d, r->msgid, p, r->len);
        logt("ssi: isi %02x %02x %02x -> table reply", d[3], d[9], sub);
        return 1;
    }
    r = find_reply(g_service, sizeof g_service / sizeof g_service[0], d, -1);
    if (!r)
        return 0;
    p[0] = (uint8_t)sub;
    memcpy(p + 1, r->p, r->pn);
    isi_send(d, ISI_NEXT, p, 1u + r->len);
    logt("ssi: isi %02x %02x %02x -> service reply", d[3], d[9], sub);
    return 1;
}

static void echo(const uint8_t *d, uint32_t len, uint32_t size)
{
    uint8_t p[16] = {0};
    uint32_t n = (len < size ? len : size) - ISI_HEADER;

    memcpy(p, d + ISI_HEADER, n < sizeof p ? n : sizeof p);
    isi_send(d, ISI_NEXT, p, sizeof p);
    logt("ssi: isi %02x %02x -> echo reply", d[3], d[9]);
}

static void log_subscriptions(const uint8_t *d, uint32_t len)
{
    static const char hx[] = "0123456789abcdef";
    char t[6 * 24 + 1];
    uint32_t m = 0, i;

    for (i = 11; i + 1u < len && m < 24u; i += 2, m++) {
        t[6 * m] = hx[d[i] >> 4];
        t[6 * m + 1] = hx[d[i] & 15u];
        t[6 * m + 2] = ' ';
        t[6 * m + 3] = hx[d[i + 1] >> 4];
        t[6 * m + 4] = hx[d[i + 1] & 15u];
        t[6 * m + 5] = ',';
    }
    t[6 * m] = 0;
    logt("ssi: object %02x subscribes to %u indications: %s", d[10], (len - 11u) / 2u, t);
}

// between the phone's own processors: its multiplexer says which indications an object wants, as pairs of resource and
// message from byte 11
static void local_message(const uint8_t *d, uint32_t len, uint32_t size)
{
    if (d[0] == MEDIA_LOCAL && d[9] == LOCAL_ECHO && len > 10u) {
        const uint8_t p[] = {d[10], d[10], 0};
        send_isi(d, MEDIA_PHONET, ISI_NEXT, p, sizeof p);
    } else if (d[0] == MEDIA_LOCAL && d[9] == LOCAL_SUBSCRIBE && len > 10u) {
        log_subscriptions(d, len);
        network_subscribe(d, len);
    } else {
        isi_dump("unhandled media", d, size, d[9]);
    }
}

static int is_packet_data(const uint8_t *d)
{
    return (d[3] == PN_GPDS || d[3] == PN_PIPE || d[3] == PN_NAME) && NET->magic == N70_NET_MAGIC;
}

void modem_message(const uint8_t *d, uint32_t size)
{
    static const uint8_t setup[] = {0x10, 0x00, 0x00, CTRL_OBJ, 0x01};
    uint32_t len;

    if (size < ISI_HEADER)
        return;
    len = 6u + (uint32_t)d[4] + ((uint32_t)d[5] << 8);
    if (len < ISI_HEADER || len > size)
        return;
    // The phone ends its own shutdown (Restart, Switch off, a new language) with this message. The modem holds the
    // power until it comes and then cuts it at once, so everything the phone writes is written by now. It gets its
    // table reply below; the watcher then stops it.
    if (d[3] == PN_MTC && d[9] == MTC_SHUTDOWN_DONE && !ST->restart_req) {
        ST->restart_req = 1;
        mlog("ssi: the phone has shut down, asking for a restart");
    }
    // Sent once per start, after the first-time setup screens. Its table reply follows below.
    if (d[3] == PN_MTC && d[9] == MTC_STARTUP_DONE)
        provision_phone_started();
    if (d[0] == MEDIA_PHONET && is_packet_data(d) && packet_message(d, len))
        return;
    if (d[3] == 0 && d[9] == CTRL_LINK_SETUP) {
        isi_send(d, ISI_NEXT, setup, sizeof setup);
        link_is_set_up();
        mlog("ssi: link setup");
        return;
    }
    if (d[0] != MEDIA_PHONET) {
        local_message(d, len, size);
        return;
    }
    if (answer(d, len, size) || table_answer(d, size))
        return;
    if (d[3])
        echo(d, len, size);
    else
        mlog("ssi: unhandled res %02x msg %02x", d[3], d[9]);
}

void modem_reset(void)
{
    memset(&g_m, 0, sizeof g_m);
    g_modem.sim_present = !(ST->boot_opts & N70BOOT_NO_SIM);
    g_modem.mtc_state = MTC_NORMAL;
    g_m.brightness = LIGHT_LEVEL_DEFAULT;
    light_update_display();
    clock_reset();
    network_reset();
    packet_reset();
    provision_reset();
    mlog("ssi: SIM %s", g_modem.sim_present ? "inserted" : "removed");
}

void modem_tick(void)
{
    provision_tick();
    packet_tick();
    clock_tick();
}
