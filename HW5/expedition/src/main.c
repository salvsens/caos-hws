// =============================================================================
// main.c — команды запуска экспедиции, UDP-клиенты и обработка сигналов.
// =============================================================================
#include <arpa/inet.h>
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "protocol.h"

enum { IO_MS = 2000, RETRY_MS = 200, PING_MS = 500, SERVER_MS = 5000 };

volatile sig_atomic_t interrupted;
static World world;

static void on_signal(int sig) { interrupted = sig; }

static void set_signals(void) {
    struct sigaction sa = {.sa_handler = on_signal};
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
}

static int64_t now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static uint32_t make_session(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    uint32_t s = ((uint32_t)getpid() * 2654435761u) ^ (uint32_t)t.tv_nsec ^ ((uint32_t)t.tv_sec << 16);
    return s ? s : 1u;
}

static int init_world(void) {
    char err[160];
    if (world_init(&world, err, sizeof err) == 0) return 0;
    dprintf(2, "Ошибка сценария: %s\n", err);
    return -1;
}

static void send_twice(int fd, uint32_t type, uint32_t seq, uint32_t session) {
    udp_sendto(fd, NULL, type, seq, session, NULL, 0);
    udp_sendto(fd, NULL, type, seq, session, NULL, 0);
}

static int client(int fd, uint32_t role, unsigned number, unsigned flags) {
    uint32_t session = make_session();
    uint32_t request[] = {htonl(role == F_WATCH ? flags : number), htonl(flags)};
    size_t req_len = role == F_CONTROL ? sizeof request : sizeof request[0];
    int id = (int)number - 1;
    bool joined = false, got_report = false;
    uint32_t last_seq = 0, ping_seq = 0;
    Step last_step;
    int64_t start = now_ms(), next_retry = start, last_rx = start, last_ping = start;

    while (!interrupted) {
        int64_t now = now_ms();
        if (!joined) {
            if (now - start >= IO_MS) {
                dprintf(2, "Сервер не отвечает на запрос подключения\n");
                return 1;
            }
            if (now >= next_retry) {
                if (udp_sendto(fd, NULL, role, 1, session, request, req_len) < 0) break;
                next_retry = now + RETRY_MS;
            }
        } else {
            if (now - last_rx >= SERVER_MS) {
                dprintf(2, "Потеряна связь с сервером\n");
                return 1;
            }
            if (now - last_ping >= PING_MS) {
                if (udp_sendto(fd, NULL, F_PING, ++ping_seq, session, NULL, 0) < 0) break;
                last_ping = now;
            }
        }

        struct pollfd pfd = {.fd = fd, .events = POLLIN};
        int rc = poll(&pfd, 1, 100);
        if (rc < 0) {
            if (errno == EINTR) continue;
            dprintf(2, "Ошибка poll: %s\n", strerror(errno));
            return 1;
        }
        if (rc == 0) continue;

        Datagram d;
        for (int batch = 0; !interrupted && batch < 32; batch++) {
            int got = udp_recvfrom(fd, NULL, &d);
            if (got < 0) {
                dprintf(2, "Ошибка связи с сервером: %s\n", strerror(errno));
                return 1;
            }
            if (got == 0) break;
            if (d.session != session) continue;
            last_rx = now_ms();

            if (d.type == F_PONG) continue;
            if (d.type == F_ERROR) {
                dprintf(2, "Сервер: %.*s\n", (int)d.len, (const char*)d.data);
                return 1;
            }
            if (d.type == F_END && d.len == sizeof(uint32_t)) {
                uint32_t result;
                memcpy(&result, d.data, sizeof result);
                result = ntohl(result);
                send_twice(fd, F_ACK, d.seq, session);
                if (result > 5) return 1;
                dprintf(1, "Сервер завершил работу, код %u\n", result);
                return (int)result;
            }
            if (role == F_CONTROL && d.type == F_CONTROL_OK) {
                dprintf(1, "%.*s\n", (int)d.len, (const char*)d.data);
                return 0;
            }
            if (role == F_ROBOT && d.type == F_KICK && !d.len) {
                send_twice(fd, F_ACK, d.seq, session);
                dprintf(1, "КЛИЕНТ   R%u отключён командой управления\n", number);
                return 0;
            }
            if (role == F_WATCH && d.type == F_REPORT) {
                send_twice(fd, F_ACK, d.seq, session);
                if (!got_report) {
                    got_report = true;
                    dprintf(1, "%.*s", (int)d.len, (const char*)d.data);
                }
            } else if (role == F_WATCH && (d.type == F_MAP || d.type == F_EVENT)) {
                if (!joined && d.type != F_MAP) continue;
                if (joined && d.seq <= last_seq) continue;
                if (!joined) { joined = true; last_ping = last_rx; }
                last_seq = d.seq;
                if (d.type == F_MAP && (flags & WATCH_MAP) && isatty(1)) dprintf(1, "\033[H\033[2J");
                dprintf(1, "%.*s%s", (int)d.len, (const char*)d.data, d.type == F_EVENT ? "\n" : "");
            } else if (role == F_ROBOT && d.type == F_CONFIG && d.len == sizeof(Config)) {
                if (joined) continue;
                memcpy(&world.cfg, d.data, sizeof world.cfg);
                if (world.cfg.nrob < (int)number || world.cfg.nrob > MAXROB ||
                    world.cfg.rows < 3 || world.cfg.rows > MAXR ||
                    (unsigned)world.cfg.ntask > MAXT || init_world() < 0) return 1;
                joined = true;
                last_ping = last_rx;
                dprintf(1, "КЛИЕНТ   R%u подключён\n", number);
            } else if (role == F_ROBOT && joined && d.type == F_TURN && d.len == sizeof(Turn)) {
                if (d.seq == last_seq) {
                    if (udp_sendto(fd, NULL, F_STEP, last_seq, session, &last_step, sizeof last_step) < 0)
                        return 1;
                    continue;
                }
                if (d.seq < last_seq) continue;
                Turn turn;
                memcpy(&turn, d.data, sizeof turn);
                turn_run(&world, id, &turn, &last_step);
                last_seq = d.seq;
                if (udp_sendto(fd, NULL, F_STEP, last_seq, session, &last_step, sizeof last_step) < 0)
                    return 1;
                for (int i = 0; i < last_step.nev; i++)
                    if ((unsigned)last_step.events[i].level <= flags)
                        dprintf(1, "%s\n", last_step.events[i].text);
            } else {
                dprintf(2, "Неожиданное сообщение сервера\n");
                return 1;
            }
        }
    }
    if (interrupted) {
        if (joined && role != F_CONTROL) send_twice(fd, F_BYE, 0, session);
        dprintf(1, "Клиент отключён сигналом\n");
        return 4;
    }
    dprintf(2, "Ошибка обмена с сервером: %s\n", strerror(errno));
    return 1;
}

static void usage(int fd) {
    dprintf(fd, "Использование:\n"
            "  ./expedition server IP PORT [опции сценария]\n"
            "  ./expedition robot IP PORT N [-v]\n"
            "  ./expedition watch IP PORT [-m] [-v]\n"
            "  ./expedition control IP PORT off|on N\n"
            "Справка по сценарию: ./expedition server -h\n");
}

static unsigned robot_number(const char* name) {
    return name[0] >= '1' && name[0] <= '0' + MAXROB && !name[1] ? (unsigned)(name[0] - '0') : 0;
}

static int run_client(const char* ip, const char* port, uint32_t role, unsigned number, unsigned flags) {
    int fd = udp_connect(ip, port);
    if (fd < 0 || udp_nonblock(fd) < 0) {
        if (fd >= 0) close(fd);
        if (interrupted) return 4;
        dprintf(2, "Не удалось настроить UDP для %s:%s: %s\n", ip, port, strerror(errno));
        return 1;
    }
    int rc = client(fd, role, number, flags);
    close(fd);
    return rc;
}

int main(int argc, char* argv[]) {
    if (argc == 2 && !strcmp(argv[1], "-h")) { usage(1); return 0; }
    if (argc == 3 && !strcmp(argv[1], "server") && !strcmp(argv[2], "-h")) {
        config_load(&world.cfg, argc - 1, argv + 1);
        return 0;
    }
    set_signals();
    if (argc >= 4 && !strcmp(argv[1], "server")) {
        int rc = config_load(&world.cfg, argc - 3, argv + 3);
        if (rc) return rc == 2 ? 0 : 1;
        if (init_world() < 0) return 1;
        return server_run(&world, argv[2], argv[3]);
    }
    if ((argc == 5 || (argc == 6 && !strcmp(argv[5], "-v"))) && !strcmp(argv[1], "robot")) {
        unsigned number = robot_number(argv[4]);
        if (number) return run_client(argv[2], argv[3], F_ROBOT, number, argc == 6);
    }
    if (argc >= 4 && !strcmp(argv[1], "watch")) {
        unsigned flags = 0;
        for (int i = 4; i < argc; i++) {
            if (!strcmp(argv[i], "-m")) flags |= WATCH_MAP;
            else if (!strcmp(argv[i], "-v")) flags |= WATCH_VERBOSE;
            else { usage(2); return 1; }
        }
        return run_client(argv[2], argv[3], F_WATCH, 0, flags);
    }
    if (argc == 6 && !strcmp(argv[1], "control") && (!strcmp(argv[4], "on") || !strcmp(argv[4], "off"))) {
        unsigned number = robot_number(argv[5]);
        if (number) return run_client(argv[2], argv[3], F_CONTROL, number, !strcmp(argv[4], "on"));
    }
    usage(2);
    return 1;
}
