#ifndef UDP_H
#define UDP_H
// =============================================================================
// udp.h — UDP-сокеты IPv4 и обмен дейтаграммами с заголовком «тип, seq, сессия, длина».
// =============================================================================
#include <netinet/in.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UDP_PAYLOAD 8192
#define UDP_HEADER  (4 * sizeof(uint32_t))

typedef struct {
    uint32_t type;                          // тип сообщения
    uint32_t seq;                           // номер последовательности или такта
    uint32_t session;                       // идентификатор сессии клиента
    uint32_t len;                           // длина полезной нагрузки
    unsigned char data[UDP_PAYLOAD];
} Datagram;

// Возвращают открытый дескриптор или -1 с установленным errno.
int udp_bind(const char* ip, const char* port);
int udp_connect(const char* ip, const char* port);
int udp_nonblock(int fd);
bool udp_same_addr(const struct sockaddr_in* a, const struct sockaddr_in* b);

// Отправка одной дейтаграммы (dst == NULL для подключённого сокета клиента).
int udp_sendto(int fd, const struct sockaddr_in* dst, uint32_t type, uint32_t seq,
               uint32_t session, const void* data, size_t len);
// Приём одной дейтаграммы: 1 — принята, 0 — нет данных/EINTR, -1 — ошибка сокета.
int udp_recvfrom(int fd, struct sockaddr_in* src, Datagram* d);

#endif
