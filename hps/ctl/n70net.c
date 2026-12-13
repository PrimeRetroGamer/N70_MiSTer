// SPDX-License-Identifier: GPL-3.0-or-later
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "libslirp.h"
#include "n70_net.h"
#include "n70_platform.h"
#include "n70_status.h"

static volatile sig_atomic_t stopping;
static const uint8_t guest_mac[6] = {0x52, 0x54, 0, 0x4e, 0x37, 0x15};
static const uint8_t router_mac[6] = {0x52, 0x55, 10, 0, 2, 2};
static const uint8_t guest_ip[4] = {10, 0, 2, 15};
static const uint8_t router_ip[4] = {10, 0, 2, 2};

struct bridge {
    volatile struct n70_net *shared;
    bool local_only;
    uint32_t generation;
    struct pollfd fds[256];
    unsigned used;
};

static void stop(int unused)
{
    (void)unused;
    stopping = 1;
}

static void barrier(void)
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
}

static bool ipv4_size(const uint8_t *packet, size_t len)
{
    unsigned header = (packet[0] & 15u) * 4u;
    return packet[0] >> 4 == 4u && header >= 20u && header <= len &&
           ((size_t)packet[2] * 256u + packet[3]) == len;
}

static ssize_t send_packet(const void *frame, size_t len, void *opaque)
{
    struct bridge *b = opaque;
    const uint8_t *p = frame;
    if (len < 34u || p[12] != 8 || p[13] != 0)
        return (ssize_t)len;
    const uint8_t *ip = p + 14;
    const unsigned size = (unsigned)ip[2] * 256u + ip[3];
    if (size < 20u || size > len - 14u || size > N70_NET_MTU ||
        !ipv4_size(ip, size) || memcmp(ip + 16, guest_ip, sizeof guest_ip))
        return (ssize_t)len;
    volatile struct n70_net_ring *queue = &b->shared->to_guest;
    const uint32_t write = queue->write;
    if (write - queue->read >= N70_NET_SLOTS)
        return (ssize_t)len;
    volatile struct n70_net_packet *slot = &queue->packets[write % N70_NET_SLOTS];
    slot->generation = b->generation;
    slot->len = size;
    for (unsigned i = 0; i < size; i++)
        slot->ip[i] = ip[i];
    barrier();
    queue->write = write + 1;
    return (ssize_t)len;
}

static int64_t clock_ns(void *opaque)
{
    (void)opaque;
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

static void socket_changed(slirp_os_socket fd, void *opaque)
{
    (void)fd;
    (void)opaque;
}

static void notify(void *opaque)
{
    (void)opaque;
}

static void guest_error(const char *message, void *opaque)
{
    (void)opaque;
    fprintf(stderr, "n70net: %s\n", message);
}

static int add_poll(slirp_os_socket fd, int events, void *opaque)
{
    struct bridge *b = opaque;
    if (b->used == sizeof b->fds / sizeof b->fds[0])
        return -1;
    struct pollfd *p = &b->fds[b->used];
    *p = (struct pollfd){.fd = fd};
    if (events & SLIRP_POLL_IN) p->events |= POLLIN;
    if (events & SLIRP_POLL_OUT) p->events |= POLLOUT;
    if (events & SLIRP_POLL_PRI) p->events |= POLLPRI;
    return (int)b->used++;
}

static int get_revents(int idx, void *opaque)
{
    const struct bridge *b = opaque;
    if (idx < 0 || (unsigned)idx >= b->used)
        return 0;
    const short flags = b->fds[idx].revents;
    int result = 0;
    if (flags & POLLIN) result |= SLIRP_POLL_IN;
    if (flags & POLLOUT) result |= SLIRP_POLL_OUT;
    if (flags & POLLPRI) result |= SLIRP_POLL_PRI;
    if (flags & (POLLERR | POLLNVAL)) result |= SLIRP_POLL_ERR;
    if (flags & POLLHUP) result |= SLIRP_POLL_HUP;
    return result;
}

static Slirp *new_session(struct bridge *b)
{
    static const SlirpCb callbacks = {
        .send_packet = send_packet,
        .guest_error = guest_error,
        .clock_get_ns = clock_ns,
        .register_poll_socket = socket_changed,
        .unregister_poll_socket = socket_changed,
        .notify = notify,
    };
    const SlirpConfig config = {
        .version = SLIRP_CONFIG_VERSION_MAX,
        .in_enabled = true,
        .vnetwork.s_addr = htonl(0x0a000200u),
        .vnetmask.s_addr = htonl(0xffffff00u),
        .vhost.s_addr = htonl(0x0a000202u),
        .vnameserver.s_addr = htonl(0x0a000203u),
        .vdhcp_start.s_addr = htonl(0x0a00020fu),
        .if_mtu = N70_NET_MTU,
        .if_mru = N70_NET_MTU,
        .disable_host_loopback = !b->local_only,
        .disable_dns = b->local_only,
        .disable_dhcp = true,
    };
    Slirp *s = slirp_new(&config, &callbacks, b);
    if (!s)
        return NULL;
    // The phone's packet-data pipe carries IPv4 with no Ethernet or ARP.
    // Advertise its fixed link-layer address to libslirp at session start.
    uint8_t arp[42] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                      0, 0, 0, 0, 0, 0, 8, 6, 0, 1, 8, 0, 6, 4, 0, 1};
    memcpy(arp + 6, guest_mac, 6);
    memcpy(arp + 22, guest_mac, 6);
    memcpy(arp + 28, guest_ip, 4);
    memcpy(arp + 38, router_ip, 4);
    slirp_input(s, arp, sizeof arp);
    return s;
}

static bool permitted(const struct bridge *b, const uint8_t *ip, unsigned len)
{
    if (!ipv4_size(ip, len) || memcmp(ip + 12, guest_ip, sizeof guest_ip))
        return false;
    if (!b->local_only)
        return true;
    const unsigned h = (ip[0] & 15u) * 4u;
    return ip[9] == 6 && memcmp(ip + 16, router_ip, sizeof router_ip) == 0 &&
           !(ip[6] & 0x3fu) && !ip[7] && len >= h + 20u &&
           (unsigned)ip[h + 2] * 256u + ip[h + 3] == 8089u;
}

static void input_packets(struct bridge *b, Slirp *session)
{
    volatile struct n70_net_ring *queue = &b->shared->from_guest;
    const uint32_t write = queue->write;
    uint32_t read = queue->read;
    if (write - read > N70_NET_SLOTS) {
        queue->read = write;
        return;
    }
    barrier();
    while (read != write) {
        volatile const struct n70_net_packet *slot = &queue->packets[read % N70_NET_SLOTS];
        const uint32_t len = slot->len;
        if (session && slot->generation == b->generation && len >= 20u && len <= N70_NET_MTU) {
            uint8_t eth[14u + N70_NET_MTU];
            memcpy(eth, router_mac, 6);
            memcpy(eth + 6, guest_mac, 6);
            eth[12] = 8;
            eth[13] = 0;
            for (uint32_t i = 0; i < len; i++)
                eth[14u + i] = slot->ip[i];
            if (permitted(b, eth + 14, len))
                slirp_input(session, eth, 14 + (int)len);
        }
        barrier();
        queue->read = ++read;
    }
}

int main(int argc, char **argv)
{
    struct bridge b = {0};
    b.local_only = argc == 2 && strcmp(argv[1], "--test-local") == 0;
    if (argc != 1 && !b.local_only) {
        fprintf(stderr, "Usage: %s [--test-local]\n", argv[0]);
        return 1;
    }
    const int lock = open("/tmp/n70net.lock", O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB) < 0) {
        perror("n70net lock");
        return 1;
    }
    const int fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) {
        perror("/dev/mem");
        return 1;
    }
    b.shared = mmap(NULL, PL_NET_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, PL_NET_BASE);
    volatile const struct n70st *status = mmap(NULL, sizeof *status, PROT_READ, MAP_SHARED, fd, PL_STATUS_BASE);
    close(fd);
    if ((const volatile void *)b.shared == MAP_FAILED || (const volatile void *)status == MAP_FAILED) {
        perror("n70net mmap");
        return 1;
    }
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGPIPE, SIG_IGN);
    Slirp *session = NULL;
    if (status->magic != N70ST_MAGIC || status->state != N70ST_STATE_RUN) {
        fputs("n70net: no running N70 monitor\n", stderr);
        return 1;
    }
    b.generation = b.shared->connection;
    b.shared->from_guest.read = b.shared->from_guest.write;
    barrier();
    b.shared->magic = N70_NET_MAGIC;

    while (!stopping && status->magic == N70ST_MAGIC && status->state == N70ST_STATE_RUN) {
        const uint32_t current = b.shared->connection;
        if (current != b.generation || (!session && (current & 1u))) {
            b.generation = current;
            if (session)
                slirp_cleanup(session);
            session = current & 1u ? new_session(&b) : NULL;
            fprintf(stderr, "n70net: context %u %s\n", b.generation >> 1, session ? "up" : "down");
        }
        input_packets(&b, session);
        if (!session) {
            poll(NULL, 0, 50);
            continue;
        }
        uint32_t timeout = 4u;
        b.used = 0;
        slirp_pollfds_fill_socket(session, &timeout, add_poll, &b);
        const int result = poll(b.fds, b.used, (int)timeout);
        slirp_pollfds_poll(session, result < 0 && errno != EINTR, get_revents, &b);
    }
    b.shared->magic = 0;
    barrier();
    if (session)
        slirp_cleanup(session);
    munmap((void *)b.shared, PL_NET_SIZE);
    munmap((void *)status, sizeof *status);
    close(lock);
    return 0;
}
