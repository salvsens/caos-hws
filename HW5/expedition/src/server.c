// =============================================================================
// server.c — сервер экспедиции: один UDP-сокет, сессии клиентов и часы модели.
// =============================================================================
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "protocol.h"

enum {
    WATCHERS = 8,
    PEERS = MAXROB + WATCHERS + 4,
    IO_MS = 2000,
    RETRY_MS = 200,
    PEER_MS = 3000
};

typedef struct {
    bool active;
    struct sockaddr_in addr;          // сетевой адрес клиента
    uint32_t session;                 // идентификатор сессии клиента
    int robot, watch;                 // номер робота или флаги наблюдателя (-1 — нет)
    uint32_t tx_seq;                  // счётчик кадров наблюдателя
    int64_t last_seen;                // время последней дейтаграммы от клиента
    int64_t closing, next_retry;      // срок завершения и время повтора F_REPORT/F_END/F_KICK
    bool need_report;                 // наблюдатель ещё не подтвердил F_REPORT
    uint32_t end_type, end_seq, end_code;
} Peer;

typedef struct {
    World* w;
    int sock, log, waiting;           // waiting — пир, от которого ждём F_STEP
    int robot[MAXROB];                // индексы активных пиров (-1 — робота нет)
    bool seen[MAXROB], blocked[MAXROB];
    int joined, watchers;             // роботы, входившие хотя бы раз, и текущие наблюдатели
    unsigned shown;
    bool ending, failure;
    struct sockaddr_in ctrl_addr;     // последняя подтверждённая команда control (для повторов)
    uint32_t ctrl_session;
    char ctrl_msg[128];
    Text report_text;                 // итоговый отчёт для повторной отправки наблюдателям
    Peer peers[PEERS];
} Server;

static int64_t now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static uint32_t word(const Datagram* d, size_t i) {
    uint32_t value;
    memcpy(&value, d->data + i * sizeof value, sizeof value);
    return ntohl(value);
}

static int find_peer(const Server* s, const struct sockaddr_in* addr, uint32_t session) {
    if (!session) return -1;
    for (int i = 0; i < PEERS; i++)
        if (s->peers[i].active && s->peers[i].session == session &&
            udp_same_addr(&s->peers[i].addr, addr))
            return i;
    return -1;
}

static int alloc_peer(Server* s, const struct sockaddr_in* addr, uint32_t session) {
    for (int i = 0; i < PEERS; i++) {
        if (!s->peers[i].active) {
            s->peers[i] = (Peer){
                .active = true, .addr = *addr, .session = session,
                .robot = -1, .watch = -1, .last_seen = now_ms()
            };
            return i;
        }
    }
    return -1;
}

static void robot_left(Server* s, int i) {
    Peer* p = &s->peers[i];
    int id = p->robot;
    if (id < 0) return;
    s->robot[id] = -1;
    s->w->online[id] = false;
    if (s->w->rob[id].st == R_CHARGE) s->w->rob[id].st = R_QUEUE;
    p->robot = -1;
    if (s->waiting == i) s->waiting = -1;
    if (!s->ending) {
        dprintf(1, "СЕРВЕР   R%d отключён\n", id + 1);
        ev(s->w, 0, "UDP      R%d отключён", id + 1);
    }
}

static void drop(Server* s, int i) {
    Peer* p = &s->peers[i];
    if (!p->active) return;
    robot_left(s, i);
    if (p->watch >= 0) {
        s->watchers--;
        p->watch = -1;
        if (!s->ending) {
            dprintf(1, "СЕРВЕР   наблюдатель отключён\n");
            ev(s->w, 0, "UDP      наблюдатель отключён");
        }
    }
    p->active = false;
}

static void send_error(const Server* s, const struct sockaddr_in* dst, uint32_t session, const char* msg) {
    dprintf(2, "СЕРВЕР   %s\n", msg);
    udp_sendto(s->sock, dst, F_ERROR, 0, session, msg, strlen(msg));
}

static void send_closing(const Server* s, const Peer* p) {
    if (p->need_report) {
        udp_sendto(s->sock, &p->addr, F_REPORT, p->end_seq, p->session,
                   s->report_text.data, s->report_text.len);
        return;
    }
    if (p->end_type == F_KICK) {
        udp_sendto(s->sock, &p->addr, F_KICK, p->end_seq, p->session, NULL, 0);
        return;
    }
    uint32_t code = htonl(p->end_code);
    udp_sendto(s->sock, &p->addr, F_END, p->end_seq, p->session, &code, sizeof code);
}

static void control(Server* s, const struct sockaddr_in* src, uint32_t seq, uint32_t session,
                    int id, bool enable) {
    if (s->ctrl_session && s->ctrl_session == session && udp_same_addr(&s->ctrl_addr, src)) {
        udp_sendto(s->sock, src, F_CONTROL_OK, seq, session, s->ctrl_msg, strlen(s->ctrl_msg));
        return;
    }
    s->blocked[id] = !enable;
    int link = s->robot[id];
    if (!enable && link >= 0) {
        robot_left(s, link);
        Peer* p = &s->peers[link];
        int64_t now = now_ms();
        p->closing = now + IO_MS;
        p->next_retry = now + RETRY_MS;
        p->need_report = false;
        p->end_type = F_KICK;
        p->end_seq = 1;
        send_closing(s, p);
    }
    snprintf(s->ctrl_msg, sizeof s->ctrl_msg, "R%d: %s", id + 1,
             enable ? "вход разрешён" : "отключён, вход запрещён");
    s->ctrl_addr = *src;
    s->ctrl_session = session;
    dprintf(1, "СЕРВЕР   управление: %s\n", s->ctrl_msg);
    ev(s->w, 0, "UDP      управление: %s", s->ctrl_msg);
    udp_sendto(s->sock, src, F_CONTROL_OK, seq, session, s->ctrl_msg, strlen(s->ctrl_msg));
}

static void handle_datagram(Server* s, const struct sockaddr_in* src, const Datagram* d) {
    World* w = s->w;
    int i = find_peer(s, src, d->session);
    if (i >= 0) s->peers[i].last_seen = now_ms();

    if (d->type == F_ACK) {
        if (i >= 0 && s->peers[i].closing && d->seq == s->peers[i].end_seq) {
            Peer* p = &s->peers[i];
            if (p->need_report) {
                p->need_report = false;
                p->end_seq = 2;
                p->next_retry = now_ms() + RETRY_MS;
                send_closing(s, p);
            } else {
                drop(s, i);
            }
        }
        return;
    }
    if (d->type == F_BYE) {
        if (i >= 0) drop(s, i);
        return;
    }
    if (d->type == F_PING) {
        if (i >= 0 && !s->peers[i].closing)
            udp_sendto(s->sock, src, F_PONG, d->seq, d->session, NULL, 0);
        else if (i >= 0)
            send_closing(s, &s->peers[i]);
        else
            udp_sendto(s->sock, src, F_ERROR, 0, d->session,
                       "сессия не найдена", strlen("сессия не найдена"));
        return;
    }
    if (s->ending) {
        if (i >= 0 && s->peers[i].closing) send_closing(s, &s->peers[i]);
        else if (d->type == F_ROBOT || d->type == F_WATCH || d->type == F_CONTROL)
            send_error(s, src, d->session, "сервер завершает работу");
        return;
    }
    if (i >= 0 && s->peers[i].closing) {
        send_closing(s, &s->peers[i]);
        return;
    }

    if (d->type == F_ROBOT && d->len == sizeof(uint32_t) && d->session) {
        uint32_t number = word(d, 0);
        if (!number || number > (unsigned)w->nrob) {
            send_error(s, src, d->session, "такого робота нет в сценарии");
            return;
        }
        int id = (int)number - 1;
        if (i >= 0 && s->peers[i].robot == id) {
            udp_sendto(s->sock, src, F_CONFIG, d->seq, d->session, &w->cfg, sizeof w->cfg);
            return;
        }
        if (i >= 0) { send_error(s, src, d->session, "неожиданное сообщение"); return; }
        if (s->blocked[id]) { send_error(s, src, d->session, "вход этого робота запрещён"); return; }
        if (s->robot[id] >= 0) { send_error(s, src, d->session, "роль уже занята"); return; }
        int slot = alloc_peer(s, src, d->session);
        if (slot < 0) { send_error(s, src, d->session, "нет свободных слотов"); return; }
        s->peers[slot].robot = id;
        s->robot[id] = slot;
        w->online[id] = true;
        bool again = s->seen[id];
        if (!again) { s->seen[id] = true; s->joined++; }
        const char* action = again ? "подключился снова" : "подключился";
        dprintf(1, "СЕРВЕР   R%d %s\n", id + 1, action);
        ev(w, 0, "UDP      R%d %s", id + 1, action);
        udp_sendto(s->sock, src, F_CONFIG, d->seq, d->session, &w->cfg, sizeof w->cfg);
        return;
    }

    if (d->type == F_WATCH && d->len == sizeof(uint32_t) && d->session) {
        uint32_t flags = word(d, 0);
        if (flags > (WATCH_MAP | WATCH_VERBOSE)) {
            send_error(s, src, d->session, "неверный режим наблюдения");
            return;
        }
        if (i >= 0 && s->peers[i].watch == (int)flags) {
            Text map;
            draw(w, &map, (flags & WATCH_VERBOSE) != 0);
            udp_sendto(s->sock, src, F_MAP, ++s->peers[i].tx_seq, d->session, map.data, map.len);
            return;
        }
        if (i >= 0) { send_error(s, src, d->session, "неожиданное сообщение"); return; }
        if (s->watchers == WATCHERS) {
            send_error(s, src, d->session, "достигнут предел наблюдателей");
            return;
        }
        int slot = alloc_peer(s, src, d->session);
        if (slot < 0) { send_error(s, src, d->session, "нет свободных слотов"); return; }
        s->peers[slot].watch = (int)flags;
        s->watchers++;
        dprintf(1, "СЕРВЕР   наблюдатель подключён\n");
        ev(w, 0, "UDP      наблюдатель подключён");
        Text map;
        draw(w, &map, (flags & WATCH_VERBOSE) != 0);
        udp_sendto(s->sock, src, F_MAP, ++s->peers[slot].tx_seq, d->session, map.data, map.len);
        return;
    }

    if (d->type == F_CONTROL && d->len == 2 * sizeof(uint32_t) && d->session && i < 0) {
        uint32_t number = word(d, 0), enable = word(d, 1);
        if (!number || number > (unsigned)w->nrob || enable > 1) {
            send_error(s, src, d->session, "неверная команда управления");
            return;
        }
        control(s, src, d->seq, d->session, (int)number - 1, enable != 0);
        return;
    }

    if (i >= 0 && s->waiting == i && d->type == F_STEP && d->len == sizeof(Step) &&
        d->seq == (uint32_t)w->tick) {
        Step step;
        memcpy(&step, d->data, sizeof step);
        if (turn_apply(w, s->peers[i].robot, &step)) {
            if (w->cfg.verbose)
                dprintf(1, "СЕРВЕР   такт %d: принят шаг R%d\n", w->tick, s->peers[i].robot + 1);
            s->waiting = -1;
            return;
        }
        send_error(s, src, d->session, "неверный результат шага");
        drop(s, i);
        return;
    }

    if (i >= 0 && d->type == F_STEP && d->seq <= (uint32_t)w->tick) return;

    send_error(s, src, d->session, "неожиданное сообщение");
    if (i >= 0) drop(s, i);
}

static void sweep(Server* s) {
    int64_t now = now_ms();
    for (int i = 0; i < PEERS; i++) {
        Peer* p = &s->peers[i];
        if (!p->active) continue;
        if (p->closing) {
            if (now >= p->closing) drop(s, i);
            else if (now >= p->next_retry) {
                send_closing(s, p);
                p->next_retry = now + RETRY_MS;
            }
        } else if (now - p->last_seen > PEER_MS) {
            drop(s, i);
        }
    }
}

static void pump(Server* s, int timeout) {
    sweep(s);
    struct pollfd pfd = {.fd = s->sock, .events = POLLIN};
    int wait = timeout > 100 ? 100 : (timeout < 0 ? 0 : timeout);
    int rc = poll(&pfd, 1, wait);
    if (rc < 0 && errno != EINTR) {
        dprintf(2, "Ошибка poll: %s\n", strerror(errno));
        s->failure = true;
        return;
    }
    if (rc > 0 && (pfd.revents & POLLIN)) {
        struct sockaddr_in src;
        Datagram d;
        while (udp_recvfrom(s->sock, &src, &d) == 1)
            handle_datagram(s, &src, &d);
    }
    sweep(s);
}

static void publish(Server* s, bool tick) {
    World* w = s->w;
    bool refresh = tick || s->shown != w->ev_head;
    if (w->ev_head - s->shown > EVQ) {
        if (s->log >= 0) dprintf(s->log, "... пропущено событий: %u\n", w->ev_head - s->shown - EVQ);
        s->shown = w->ev_head - EVQ;
    }
    for (; s->shown != w->ev_head; s->shown++) {
        const Event* e = &w->evq[s->shown % EVQ];
        if (s->log >= 0) dprintf(s->log, "%s\n", e->text);
        for (int i = 0; i < PEERS; i++) {
            Peer* p = &s->peers[i];
            if (p->active && !p->closing && p->watch >= 0 && !(p->watch & WATCH_MAP) &&
                (e->level == 0 || (p->watch & WATCH_VERBOSE)))
                udp_sendto(s->sock, &p->addr, F_EVENT, ++p->tx_seq, p->session,
                           e->text, strlen(e->text));
        }
    }
    if (!refresh) return;
    Text map[2];
    bool rendered[2] = {false, false};
    for (int i = 0; i < PEERS; i++) {
        Peer* p = &s->peers[i];
        if (!p->active || p->closing || p->watch < 0 || !(p->watch & WATCH_MAP)) continue;
        int v = (p->watch & WATCH_VERBOSE) != 0;
        if (!rendered[v]) { draw(w, &map[v], v); rendered[v] = true; }
        udp_sendto(s->sock, &p->addr, F_MAP, ++p->tx_seq, p->session, map[v].data, map[v].len);
    }
}

static void robot_step(Server* s, int id) {
    int i = s->robot[id];
    if (i < 0) return;
    Peer* p = &s->peers[i];
    Turn turn;
    turn_make(s->w, id, &turn);
    uint32_t seq = (uint32_t)s->w->tick;
    udp_sendto(s->sock, &p->addr, F_TURN, seq, p->session, &turn, sizeof turn);
    s->waiting = i;
    int64_t until = now_ms() + IO_MS;
    int64_t next_retry = now_ms() + RETRY_MS;
    while (!interrupted && !s->failure && s->waiting == i) {
        int64_t now = now_ms();
        if (now >= until) {
            ev(s->w, 0, "UDP      R%d: истекло ожидание ответа", id + 1);
            drop(s, i);
            break;
        }
        if (now >= next_retry) {
            udp_sendto(s->sock, &p->addr, F_TURN, seq, p->session, &turn, sizeof turn);
            next_retry = now + RETRY_MS;
        }
        int64_t left = until - now;
        int64_t to_retry = next_retry - now;
        pump(s, (int)(left < to_retry ? left : to_retry));
    }
}

static bool active(const Server* s) {
    for (int i = 0; i < s->w->nrob; i++) if (s->robot[i] >= 0) return true;
    return false;
}

static void run_ticks(Server* s) {
    World* w = s->w;
    while (s->joined < w->nrob && !interrupted && !s->failure) {
        pump(s, 100);
        publish(s, false);
    }
    if (s->joined == w->nrob) {
        dprintf(1, "СЕРВЕР   подключились все роботы (%d)\n", w->nrob);
        ev(w, 0, "UDP      подключились все роботы (%d)", w->nrob);
    }
    while (!interrupted && !s->failure && check_end(w) == END_NONE) {
        pump(s, 0);
        if (interrupted || s->failure) break;
        if (!active(s)) { pump(s, 100); publish(s, false); continue; }
        w->tick++;
        dispatcher_tick(w);
        for (int k = 0; k < w->nnode; k++) node_tick(w, k);
        base_tick(w);
        for (int j = 0; j < w->nrob && !interrupted && !s->failure; j++)
            robot_step(s, (w->tick - 1 + j) % w->nrob);
        for (int c = 0; c < w->nch; c++) charger_tick(w, c);
        if (!invariants(w)) w->end = END_INVARIANT;
        publish(s, true);
        int64_t until = now_ms() + w->cfg.delay_ms;
        for (int left; !interrupted && !s->failure && (left = (int)(until - now_ms())) > 0;)
            pump(s, left);
    }
}

int server_run(World* w, const char* ip, const char* port) {
    static Server s;
    memset(&s, 0, sizeof s);
    s.w = w;
    s.sock = s.log = s.waiting = -1;
    for (int i = 0; i < MAXROB; i++) s.robot[i] = -1;
    s.sock = udp_bind(ip, port);
    if (s.sock < 0 || udp_nonblock(s.sock) < 0) {
        dprintf(2, "Не удалось открыть %s:%s: %s\n", ip, port, strerror(errno));
        if (s.sock >= 0) close(s.sock);
        return 1;
    }
    if (strcmp(w->cfg.log_path, "none")) {
        s.log = open(w->cfg.log_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (s.log < 0) dprintf(2, "Журнал %s не открыт: %s\n", w->cfg.log_path, strerror(errno));
    }
    dprintf(1, "СЕРВЕР   готов %s:%s, роботов в сценарии: %d\n", ip, port, w->nrob);
    ev(w, 0, "СТАРТ    сервер %s:%s; роботы %d, узлы связи %d, станции %d",
       ip, port, w->nrob, w->nnode, w->nch);
    publish(&s, false);
    run_ticks(&s);

    if (interrupted && w->end == END_NONE) {
        w->end = END_SIGNAL;
        ev(w, 0, "ВНИМАНИЕ получен сигнал %d — моделирование прервано", (int)interrupted);
    }
    static const int codes[] = {1, 0, 2, 3, 4, 5};
    int code = codes[w->end];
    publish(&s, false);
    report(w, &s.report_text, code);
    if (s.log >= 0) { dprintf(s.log, "%s", s.report_text.data); close(s.log); }
    dprintf(1, "СЕРВЕР   завершение на такте %d, код %d\n", w->tick, code);
    s.ending = true;

    int64_t now = now_ms();
    for (int i = 0; i < PEERS; i++) {
        Peer* p = &s.peers[i];
        if (!p->active || p->closing) continue;
        p->closing = now + IO_MS;
        p->next_retry = now + RETRY_MS;
        p->need_report = p->watch >= 0;
        p->end_type = F_END;
        p->end_seq = 1;
        p->end_code = (uint32_t)code;
        send_closing(&s, p);
    }

    int64_t until = now + IO_MS;
    for (bool any = true; any && !s.failure && now_ms() < until;) {
        any = false;
        for (int i = 0; i < PEERS; i++) any |= s.peers[i].active;
        if (any) pump(&s, (int)(until - now_ms()));
    }
    close(s.sock);
    return code;
}
