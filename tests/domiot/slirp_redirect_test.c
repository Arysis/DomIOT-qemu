/*
 * domIOT: unit test of the guest redirect patch of libslirp
 * (subprojects/packagefiles/slirp/0001-domiot-redirect.patch), Linux only.
 *
 * A restricted Slirp (192.168.4.0/24, host 192.168.4.2) with two redirects:
 *   UDP 192.168.4.2:123  -> 127.0.0.1:<udp port of the test>
 *   TCP 192.168.4.2:1883 -> 127.0.0.1:<tcp port of the test>
 * and frames written by hand for a guest at 192.168.4.15. Checks:
 *   - a UDP datagram reaches the host socket, and the reply comes back to the
 *     guest from 192.168.4.2:123 (not from the host port);
 *   - UDP to another port goes nowhere (restricted mode);
 *   - two TCP connections from the guest give two host connections;
 *   - TCP to another port is refused with a reset;
 *   - a second redirect for the same guest port is refused, removal works.
 *
 * Build: cc -o t slirp_redirect_test.c -Isubprojects/slirp/src
 *        -Ibuild/subprojects/slirp build/subprojects/slirp/libslirp.a
 *        $(pkg-config --cflags --libs glib-2.0)
 */
#include <arpa/inet.h>
#include <assert.h>
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "libslirp.h"

#define CHECK(cond, ...)                                          \
    do {                                                          \
        if (!(cond)) {                                            \
            fprintf(stderr, "FAIL line %d: %s: ", __LINE__, #cond); \
            fprintf(stderr, __VA_ARGS__);                         \
            fprintf(stderr, "\n");                                \
            exit(1);                                              \
        }                                                         \
    } while (0)

static Slirp *slirp;
static const uint8_t guest_mac[6] = { 0x02, 0, 0, 0, 0, 0x0f };
static const uint8_t slirp_mac[6] = { 0x52, 0x55, 192, 168, 4, 2 };
static uint32_t guest_ip, host_ip;

/* Frames slirp sent to the guest */
static uint8_t out[64][2048];
static size_t out_len[64];
static int n_out;

static slirp_ssize_t send_packet(const void *buf, size_t len, void *opaque)
{
    if (n_out < 64 && len <= sizeof(out[0])) {
        memcpy(out[n_out], buf, len);
        out_len[n_out++] = len;
    }
    return len;
}

static void guest_error(const char *msg, void *opaque)
{
    fprintf(stderr, "guest error: %s\n", msg);
}

static int64_t clock_get_ns(void *opaque)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void *timer_new_opaque(SlirpTimerId id, void *cb_opaque, void *opaque)
{
    return calloc(1, 1);
}

static void timer_free(void *t, void *opaque) { free(t); }
static void timer_mod(void *t, int64_t expire, void *opaque) { }
static void register_poll_fd(int fd, void *opaque) { }
static void unregister_poll_fd(int fd, void *opaque) { }
static void notify(void *opaque) { }

static struct pollfd fds[64];
static int nfds;

static int add_poll(int fd, int events, void *opaque)
{
    fds[nfds].fd = fd;
    fds[nfds].events = (events & SLIRP_POLL_IN ? POLLIN : 0) |
                       (events & SLIRP_POLL_OUT ? POLLOUT : 0) |
                       (events & SLIRP_POLL_PRI ? POLLPRI : 0);
    fds[nfds].revents = 0;
    return nfds++;
}

static int get_revents(int idx, void *opaque)
{
    short r = fds[idx].revents;
    return (r & POLLIN ? SLIRP_POLL_IN : 0) | (r & POLLOUT ? SLIRP_POLL_OUT : 0) |
           (r & POLLPRI ? SLIRP_POLL_PRI : 0) | (r & POLLERR ? SLIRP_POLL_ERR : 0) |
           (r & POLLHUP ? SLIRP_POLL_HUP : 0);
}

/* Let slirp serve its sockets for about ms milliseconds */
static void run_slirp(int ms)
{
    for (int i = 0; i < ms / 10; i++) {
        uint32_t timeout = 10;
        nfds = 0;
        slirp_pollfds_fill(slirp, &timeout, add_poll, NULL);
        int ret = poll(fds, nfds, 10);
        slirp_pollfds_poll(slirp, ret < 0, get_revents, NULL);
    }
}

static uint16_t cksum(const uint8_t *data, size_t len, uint32_t sum)
{
    for (size_t i = 0; i + 1 < len; i += 2) {
        sum += (data[i] << 8) | data[i + 1];
    }
    if (len & 1) {
        sum += data[len - 1] << 8;
    }
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return ~sum & 0xffff;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v; }
static uint16_t get16(const uint8_t *p) { return (p[0] << 8) | p[1]; }

/* Send an IPv4 frame from the guest to 192.168.4.2; l4 is the UDP or TCP part */
static void guest_send(uint8_t proto, uint8_t *l4, size_t l4_len)
{
    uint8_t f[1514] = { 0 };
    memcpy(f, slirp_mac, 6);
    memcpy(f + 6, guest_mac, 6);
    put16(f + 12, 0x0800);
    uint8_t *ip = f + 14;
    ip[0] = 0x45;
    put16(ip + 2, 20 + l4_len);
    put16(ip + 4, rand() & 0xffff);
    ip[8] = 64;
    ip[9] = proto;
    memcpy(ip + 12, &guest_ip, 4);
    memcpy(ip + 16, &host_ip, 4);
    put16(ip + 10, cksum(ip, 20, 0));

    /* pseudo-header checksum for TCP; UDP is sent with checksum 0 */
    if (proto == IPPROTO_TCP) {
        uint8_t ph[12];
        memcpy(ph, ip + 12, 8);
        ph[8] = 0;
        ph[9] = proto;
        put16(ph + 10, l4_len);
        uint32_t sum = 0;
        for (int i = 0; i < 12; i += 2) {
            sum += (ph[i] << 8) | ph[i + 1];
        }
        put16(l4 + 16, 0);
        put16(l4 + 16, cksum(l4, l4_len, sum));
    }
    memcpy(ip + 20, l4, l4_len);
    slirp_input(slirp, f, 14 + 20 + l4_len);
}

static void guest_udp(uint16_t sport, uint16_t dport, const char *payload)
{
    uint8_t u[512];
    size_t n = strlen(payload);
    put16(u, sport);
    put16(u + 2, dport);
    put16(u + 4, 8 + n);
    put16(u + 6, 0);
    memcpy(u + 8, payload, n);
    guest_send(IPPROTO_UDP, u, 8 + n);
}

static void guest_syn(uint16_t sport, uint16_t dport)
{
    uint8_t t[20] = { 0 };
    put16(t, sport);
    put16(t + 2, dport);
    t[4] = 0x10; /* sequence number */
    t[12] = 5 << 4;
    t[13] = 0x02; /* SYN */
    put16(t + 14, 65535);
    guest_send(IPPROTO_TCP, t, 20);
}

/* The first frame sent to the guest with this protocol, or NULL */
static const uint8_t *find_out(uint8_t proto)
{
    for (int i = 0; i < n_out; i++) {
        const uint8_t *f = out[i];
        if (out_len[i] >= 34 && get16(f + 12) == 0x0800 && f[23] == proto) {
            return f;
        }
    }
    return NULL;
}

static int bound_socket(int type, uint16_t *port)
{
    int s = socket(AF_INET, type, 0);
    struct sockaddr_in a = { .sin_family = AF_INET };
    socklen_t len = sizeof(a);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK(s >= 0 && bind(s, (struct sockaddr *)&a, sizeof(a)) == 0, "bind: %s",
          strerror(errno));
    getsockname(s, (struct sockaddr *)&a, &len);
    *port = ntohs(a.sin_port);
    return s;
}

static int readable(int s, int ms)
{
    struct pollfd p = { .fd = s, .events = POLLIN };
    for (int i = 0; i < ms / 10; i++) {
        run_slirp(10);
        if (poll(&p, 1, 0) > 0) {
            return 1;
        }
    }
    return 0;
}

int main(void)
{
    static const SlirpCb cb = {
        .send_packet = send_packet,
        .guest_error = guest_error,
        .clock_get_ns = clock_get_ns,
        .timer_free = timer_free,
        .timer_mod = timer_mod,
        .register_poll_fd = register_poll_fd,
        .unregister_poll_fd = unregister_poll_fd,
        .notify = notify,
        .timer_new_opaque = timer_new_opaque,
    };
    SlirpConfig cfg = { .version = 4, .restricted = 1, .in_enabled = true };
    inet_aton("192.168.4.0", &cfg.vnetwork);
    inet_aton("255.255.255.0", &cfg.vnetmask);
    inet_aton("192.168.4.2", &cfg.vhost);
    inet_aton("192.168.4.15", &cfg.vdhcp_start);
    inet_aton("192.168.4.3", &cfg.vnameserver);
    slirp = slirp_new(&cfg, &cb, NULL);
    CHECK(slirp, "slirp_new");
    guest_ip = inet_addr("192.168.4.15");
    host_ip = cfg.vhost.s_addr;

    uint16_t udp_port, tcp_port;
    int us = bound_socket(SOCK_DGRAM, &udp_port);
    int ts = bound_socket(SOCK_STREAM, &tcp_port);
    CHECK(listen(ts, 8) == 0, "listen");
    struct in_addr lo = { htonl(INADDR_LOOPBACK) };
    struct in_addr any = { 0 };

    CHECK(slirp_add_redirect(slirp, true, cfg.vhost, 123, lo, udp_port) == 0, "udp");
    CHECK(slirp_add_redirect(slirp, false, any, 1883, lo, tcp_port) == 0, "tcp");
    /* 0.0.0.0 is the host address: the same rule again is refused */
    CHECK(slirp_add_redirect(slirp, false, cfg.vhost, 1883, lo, 1) == -1, "dup");
    CHECK(slirp_add_redirect(slirp, true, cfg.vhost, 0, lo, 1) == -1, "port 0");

    /* Gratuitous ARP: slirp learns the guest's MAC */
    uint8_t arp[42] = { 0 };
    memset(arp, 0xff, 6);
    memcpy(arp + 6, guest_mac, 6);
    put16(arp + 12, 0x0806);
    put16(arp + 14, 1);
    put16(arp + 16, 0x0800);
    arp[18] = 6;
    arp[19] = 4;
    put16(arp + 20, 1);
    memcpy(arp + 22, guest_mac, 6);
    memcpy(arp + 28, &guest_ip, 4);
    memcpy(arp + 38, &guest_ip, 4);
    slirp_input(slirp, arp, sizeof(arp));

    /* slirp's clock (curtime) is set by the first poll: UDP sockets created
     * before it would expire at once */
    run_slirp(10);

    /* UDP there and back */
    guest_udp(5000, 123, "ntp?");
    CHECK(readable(us, 2000), "no datagram on the redirected UDP port");
    char buf[64];
    struct sockaddr_in from;
    socklen_t flen = sizeof(from);
    ssize_t n = recvfrom(us, buf, sizeof(buf), 0, (struct sockaddr *)&from, &flen);
    CHECK(n == 4 && !memcmp(buf, "ntp?", 4), "got %zd bytes", n);
    sendto(us, "ntp!", 4, 0, (struct sockaddr *)&from, flen);
    run_slirp(300);
    const uint8_t *f = find_out(IPPROTO_UDP);
    CHECK(f, "no UDP reply to the guest");
    CHECK(!memcmp(f + 26, &host_ip, 4), "reply not from 192.168.4.2");
    CHECK(get16(f + 34) == 123, "reply from port %u, not 123", get16(f + 34));
    CHECK(get16(f + 36) == 5000, "reply to port %u", get16(f + 36));
    CHECK(!memcmp(f + 42, "ntp!", 4), "reply payload");
    printf("OK: UDP 192.168.4.2:123 -> 127.0.0.1:%u and back from 192.168.4.2:123\n",
           udp_port);

    /* UDP elsewhere: dropped */
    guest_udp(5001, 124, "x");
    CHECK(!readable(us, 300), "UDP to port 124 leaked");
    printf("OK: UDP to a port without redirect is dropped\n");

    /* Two TCP connections, two host connections */
    n_out = 0;
    guest_syn(40000, 1883);
    guest_syn(40001, 1883);
    int accepted = 0;
    for (int i = 0; i < 2; i++) {
        if (readable(ts, 2000)) {
            int c = accept(ts, NULL, NULL);
            accepted += c >= 0;
        }
    }
    CHECK(accepted == 2, "%d host connections for 2 guest connections", accepted);
    run_slirp(100);
    int synacks = 0;
    for (int i = 0; i < n_out; i++) {
        if (out_len[i] >= 54 && out[i][23] == IPPROTO_TCP && out[i][47] == 0x12) {
            synacks++;
        }
    }
    CHECK(synacks == 2, "%d SYN-ACKs to the guest", synacks);
    printf("OK: two guest TCP connections to 192.168.4.2:1883 -> two on 127.0.0.1:%u\n",
           tcp_port);

    /* TCP elsewhere: reset */
    n_out = 0;
    guest_syn(40002, 1884);
    run_slirp(100);
    f = find_out(IPPROTO_TCP);
    CHECK(f && (f[47] & 0x04), "no reset for TCP to port 1884");
    CHECK(!readable(ts, 200), "TCP to port 1884 reached the host");
    printf("OK: TCP to a port without redirect is reset\n");

    /* Removal */
    CHECK(slirp_remove_redirect(slirp, false, any, 1883) == 0, "remove");
    CHECK(slirp_remove_redirect(slirp, false, any, 1883) == -1, "remove twice");
    n_out = 0;
    guest_syn(40003, 1883);
    run_slirp(100);
    f = find_out(IPPROTO_TCP);
    CHECK(f && (f[47] & 0x04), "no reset after removal");
    printf("OK: duplicate refused, removal works\n");

    slirp_cleanup(slirp);
    printf("OK: all redirect checks passed\n");
    return 0;
}
