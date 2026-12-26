// SPDX-License-Identifier: GPL-3.0-or-later
// IP packets between the monitor's modem (mon/packet.c) and n70net.
#ifndef N70_NET_H
#define N70_NET_H

#include <stdint.h>

#define N70_NET_MAGIC 0x4E37304Eu
#define N70_NET_MTU 1500u
#define N70_NET_SLOTS 16u

struct n70_net_packet {
    uint32_t generation;
    uint32_t len;
    uint8_t ip[N70_NET_MTU];
};

struct n70_net_ring {
    uint32_t write, read;
    struct n70_net_packet packets[N70_NET_SLOTS];
};

// Both mappings are uncached and each counter has a single writer.
// Producer publishes the write index after copying a packet.
struct n70_net {
    uint32_t magic;        // Linux sets after opening the bridge
    uint32_t connection;  // Monitor advances by two on state changes. Low bit means IPv4 is active.
    struct n70_net_ring from_guest;
    struct n70_net_ring to_guest;
};
#endif
