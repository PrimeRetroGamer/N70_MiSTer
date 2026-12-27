// SPDX-License-Identifier: GPL-3.0-or-later
// The made-up cellular modem: ISI messages over the link of ssi.c. A frame's header is 10 bytes: media, receiver
// device, sender device, resource, length (2), receiver object, sender object, transaction, message.
#ifndef N70_MODEM_H
#define N70_MODEM_H

#include <stdint.h>
#include "../common/n70_net.h"

#define FRAME_MAX       1536u
#define ISI_HEADER      10u
#define ISI_NEXT        (-1)                // the reply's message is the request's + 1

enum { PN_SMS = 0x02, PN_SERVICES = 0x06, PN_SECURITY = 0x08, PN_SIM = 0x09, PN_NETWORK = 0x0A, PN_AUDIO = 0x0B,
       PN_MTC = 0x15, PN_ENERGY = 0x17, PN_CLOCK = 0x19, PN_VIBRA = 0x1C, PN_SETTINGS = 0x23, PN_GPDS = 0x31,
       PN_LIGHT = 0x3A, PN_WALLET = 0x41, PN_TONE = 0x77, PN_PIPE = 0xD9, PN_NAME = 0xDB };
enum { MTC_NORMAL = 0x01, MTC_RF_INACTIVE = 0x0A };

#define NET ((volatile struct n70_net *)MON_VA_OF(PL_NET_BASE))

struct modem {
    uint8_t sim_present, mtc_state;
};
extern struct modem g_modem;

// ---- ssi.c: the link below
void link_send(const uint8_t *frame, uint32_t n);
uint32_t link_room(void);                   // frames that still fit in its queue
uint32_t link_now(void);                    // 32 kHz ticks
void link_later(uint32_t delay, uint32_t a);    // modem_event(a) after delay
void link_is_set_up(void);                  // the phone answered "modem ready"

// ---- modem.c
void modem_reset(void);
void modem_tick(void);
void modem_event(uint32_t a);
void modem_message(const uint8_t *d, uint32_t size);
// answers message d: devices and objects swapped, message msgid
void isi_send(const uint8_t *d, int msgid, const uint8_t *payload, uint32_t n);
// starts a message of its own to the sender of d
void isi_indicate(const uint8_t *d, uint8_t msg, const uint8_t *payload, uint32_t n);
void isi_dump(const char *what, const uint8_t *d, uint32_t n, uint32_t msg);

// ---- network.c: SIM, network, battery, and who wants to hear of them
void network_reset(void);
int network_registered(void);
void network_subscribe(const uint8_t *d, uint32_t len);
void network_mtc_changed(uint8_t old_state);
int network_message(const uint8_t *d);
int sim_message(const uint8_t *d, uint32_t len);
int energy_message(const uint8_t *d);

// ---- packet.c: packet data (GPDS and the Phonet pipe)
void packet_reset(void);
void packet_tick(void);
void packet_radio_off(void);
int packet_message(const uint8_t *d, uint32_t len);

// ---- provision.c: the SMS with the Internet settings
void provision_reset(void);
void provision_phone_started(void);
void provision_tick(void);
int sms_message(const uint8_t *d, uint32_t len);

// ---- wallet.c
int wallet_message(const uint8_t *d, uint32_t n);

// ---- clock.c
void clock_reset(void);
void clock_tick(void);
uint32_t clock_mister(void);                // MiSTer's UTC, s since 1970; 0: not known
void clock_date(uint32_t t, uint32_t *year, uint32_t *month, uint32_t *day);
int clock_message(const uint8_t *d, uint32_t n);

#endif
