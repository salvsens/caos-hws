// =============================================================================
// udp.c — UDP-сокеты IPv4 и передача дейтаграмм с проверкой заголовка.
// =============================================================================
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "udp.h"

static int parse_address(const char* ip, const char* port, struct sockaddr_in* addr) {
    *addr = (struct sockaddr_in){.sin_family = AF_INET};
    char* end;
    errno = 0;
    long number = strtol(port, &end, 10);
    if (*port < '0' || *port > '9' || *end || errno || number < 1 || number > 65535 ||
        inet_pton(AF_INET, ip, &addr->sin_addr) != 1) {
        errno = EINVAL;
        return -1;
    }
    addr->sin_port = htons((uint16_t)number);
    return 0;
}

static int close_error(int fd) {
    int saved = errno;
    close(fd);
    errno = saved;
    return -1;
}

int udp_bind(const char* ip, const char* port) {
    struct sockaddr_in addr;
    if (parse_address(ip, port, &addr) < 0) return -1;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int reuse = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof reuse) < 0 ||
        bind(fd, (const struct sockaddr*)&addr, sizeof addr) < 0)
        return close_error(fd);
    return fd;
}

int udp_connect(const char* ip, const char* port) {
    struct sockaddr_in addr;
    if (parse_address(ip, port, &addr) < 0) return -1;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    if (connect(fd, (const struct sockaddr*)&addr, sizeof addr) < 0) return close_error(fd);
    return fd;
}

int udp_nonblock(int fd) {
    int flags = fcntl(fd, F_GETFL);
    return flags < 0 ? -1 : fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

bool udp_same_addr(const struct sockaddr_in* a, const struct sockaddr_in* b) {
    return a->sin_family == b->sin_family && a->sin_port == b->sin_port &&
           a->sin_addr.s_addr == b->sin_addr.s_addr;
}

int udp_sendto(int fd, const struct sockaddr_in* dst, uint32_t type, uint32_t seq,
               uint32_t session, const void* data, size_t len) {
    unsigned char buf[UDP_HEADER + UDP_PAYLOAD];
    if (len > UDP_PAYLOAD) { errno = EMSGSIZE; return -1; }
    uint32_t header[] = {htonl(type), htonl(seq), htonl(session), htonl((uint32_t)len)};
    memcpy(buf, header, sizeof header);
    if (len) memcpy(buf + sizeof header, data, len);
    size_t size = sizeof header + len;
    ssize_t n = dst ? sendto(fd, buf, size, 0, (const struct sockaddr*)dst, sizeof *dst)
                    : write(fd, buf, size);
    if (n < 0) return -1;
    if ((size_t)n != size) { errno = EIO; return -1; }
    return 0;
}

int udp_recvfrom(int fd, struct sockaddr_in* src, Datagram* d) {
    unsigned char buf[UDP_HEADER + UDP_PAYLOAD];
    for (;;) {
        ssize_t n;
        if (src) {
            socklen_t slen = sizeof *src;
            n = recvfrom(fd, buf, sizeof buf, 0, (struct sockaddr*)src, &slen);
            if (n >= 0 && (slen != sizeof *src || src->sin_family != AF_INET)) continue;
        } else {
            n = read(fd, buf, sizeof buf);
        }
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) return 0;
            return -1;
        }
        if ((size_t)n < UDP_HEADER) continue;
        uint32_t header[4];
        memcpy(header, buf, sizeof header);
        uint32_t len = ntohl(header[3]);
        if (len > UDP_PAYLOAD || (size_t)n != UDP_HEADER + len) continue;
        d->type = ntohl(header[0]);
        d->seq = ntohl(header[1]);
        d->session = ntohl(header[2]);
        d->len = len;
        if (len) memcpy(d->data, buf + UDP_HEADER, len);
        return 1;
    }
}
