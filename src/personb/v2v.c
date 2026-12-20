/* v2v.c - UDP V2V transport and the simulated neighbouring vehicle (Person B). */
#define _POSIX_C_SOURCE 200809L
#include "v2v.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

static void loopback_addr(struct sockaddr_in *a, uint16_t port)
{
    memset(a, 0, sizeof *a);
    a->sin_family = AF_INET;
    a->sin_port = htons(port);
    a->sin_addr.s_addr = htonl(INADDR_LOOPBACK);
}

static int bind_loopback(uint16_t port)
{
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) {
        return -1;
    }
    struct sockaddr_in a;
    loopback_addr(&a, port);
    if (bind(s, (struct sockaddr *)&a, sizeof a) < 0) {
        int saved = errno;
        close(s);
        errno = saved;
        return -1;
    }
    int fl = fcntl(s, F_GETFL, 0);
    if (fl < 0 || fcntl(s, F_SETFL, fl | O_NONBLOCK) < 0) {
        int saved = errno;
        close(s);
        errno = saved;
        return -1;
    }
    return s;
}

void v2v_init(v2v_t *v)
{
    memset(v, 0, sizeof *v);
    v->sock = -1;
    v->peer_pid = -1;
    v->peer_cmd_fd = v->peer_ack_fd = -1;
}

int v2v_open(v2v_t *v, uint16_t port)
{
    v->sock = bind_loopback(port);
    return v->sock < 0 ? -1 : 0;
}

int v2v_send(uint16_t port, const char *msg)
{
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) {
        return -1;
    }
    struct sockaddr_in a;
    loopback_addr(&a, port);
    ssize_t n = sendto(s, msg, strlen(msg), 0, (struct sockaddr *)&a, sizeof a);
    close(s);
    return n < 0 ? -1 : 0;
}

int v2v_recv(v2v_t *v, char *buf, size_t cap, uint16_t *src_port)
{
    if (v->sock < 0) {
        return 0;
    }
    for (;;) {
        struct sockaddr_in from;
        socklen_t flen = sizeof from;
        ssize_t n = recvfrom(v->sock, buf, cap - 1u, 0, (struct sockaddr *)&from, &flen);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1;
        }
        buf[n] = '\0';
        if (src_port) {
            *src_port = ntohs(from.sin_port);
        }
        return 1;
    }
}

int v2v_parse_brake(const char *msg, char *sender, size_t cap, unsigned *seq)
{
    char magic[16], type[16], who[16], tail[2];
    unsigned s = 0;
    int fields = sscanf(msg, "%15[^|]|%15[^|]|%15[^|]|%u%1s", magic, type, who, &s, tail);
    if (fields != 4 || strcmp(magic, V2V_MAGIC) != 0 || strcmp(type, "BRAKE") != 0 ||
        strcmp(who, V2V_SELF_ID) == 0) {
        return 0;
    }
    if (sender) {
        snprintf(sender, cap, "%s", who);
    }
    if (seq) {
        *seq = s;
    }
    return 1;
}

size_t v2v_peer_script(uint32_t tick, const char **out, size_t max)
{
    size_t n = 0;
    if (tick == 12 && n < max) { out[n++] = "WEATHER|RAIN|VEH-C"; }              /* not V2V   */
    if (tick == 33 && n < max) { out[n++] = V2V_MAGIC "|HELLO|" V2V_PEER_ID "|7"; } /* not BRAKE */
    if (tick == 35 && n < max) { out[n++] = V2V_MAGIC "|BRAKE|" V2V_PEER_ID "|8"; } /* act on it */
    return n;
}

/* ---------------- neighbouring vehicle (child process) ---------------- */

static int read_full(int fd, void *p, size_t n)
{
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, (char *)p + got, n - got);
        if (r < 0 && errno == EINTR) { continue; }
        if (r <= 0) { return got == 0 && r == 0 ? 0 : -1; }
        got += (size_t)r;
    }
    return 1;
}

static int write_full(int fd, const void *p, size_t n)
{
    size_t put = 0;
    while (put < n) {
        ssize_t w = write(fd, (const char *)p + put, n - put);
        if (w < 0 && errno == EINTR) { continue; }
        if (w <= 0) { return -1; }
        put += (size_t)w;
    }
    return 0;
}

static void peer_main(int cmd_fd, int ack_fd)
{
    /* Close everything inherited from the controller except our two pipe ends,
     * so no other process's pipe stays open because of us. */
    long maxfd = sysconf(_SC_OPEN_MAX);
    if (maxfd < 0 || maxfd > 4096) { maxfd = 4096; }
    for (int fd = 3; fd < maxfd; fd++) {
        if (fd != cmd_fd && fd != ack_fd) { close(fd); }
    }
    int sock = bind_loopback(V2V_PEER_PORT);    /* receives our broadcasts; -1 tolerated */
    struct sockaddr_in dst;
    loopback_addr(&dst, V2V_PORT);
    uint32_t received = 0;

    for (;;) {
        uint32_t tick;
        int r = read_full(cmd_fd, &tick, sizeof tick);
        if (r == 0) { _exit(0); }               /* controller finished */
        if (r < 0)  { _exit(2); }
        const char *msgs[4];
        size_t n = v2v_peer_script(tick, msgs, 4);
        for (size_t i = 0; i < n; i++) {
            if (sock >= 0) {
                (void)sendto(sock, msgs[i], strlen(msgs[i]), 0, (struct sockaddr *)&dst, sizeof dst);
            } else {
                (void)v2v_send(V2V_PORT, msgs[i]);
            }
        }
        if (sock >= 0) {
            char buf[V2V_MSG_MAX];
            while (recv(sock, buf, sizeof buf, 0) > 0) { received++; }
        }
        if (write_full(ack_fd, &received, sizeof received) != 0) { _exit(3); }
    }
}

int v2v_peer_start(v2v_t *v)
{
    int cmd[2], ack[2];
    if (pipe(cmd) != 0) {
        return -1;
    }
    if (pipe(ack) != 0) {
        int saved = errno;
        close(cmd[0]); close(cmd[1]);
        errno = saved;
        return -1;
    }
    fflush(stdout);
    pid_t pid = fork();
    if (pid < 0) {
        int saved = errno;
        close(cmd[0]); close(cmd[1]); close(ack[0]); close(ack[1]);
        errno = saved;
        return -1;
    }
    if (pid == 0) {
        close(cmd[1]);
        close(ack[0]);
        peer_main(cmd[0], ack[1]);              /* does not return */
    }
    close(cmd[0]);
    close(ack[1]);
    v->peer_pid = pid;
    v->peer_cmd_fd = cmd[1];
    v->peer_ack_fd = ack[0];
    return 0;
}

int v2v_peer_step(v2v_t *v, uint32_t tick)
{
    if (v->peer_pid <= 0) {
        return -1;
    }
    uint32_t rx;
    if (write_full(v->peer_cmd_fd, &tick, sizeof tick) != 0 ||
        read_full(v->peer_ack_fd, &rx, sizeof rx) != 1) {
        return -1;
    }
    v->peer_rx = rx;
    return 0;
}

int v2v_close(v2v_t *v)
{
    int rc = 0;
    if (v->sock >= 0) { close(v->sock); v->sock = -1; }
    if (v->peer_cmd_fd >= 0) { close(v->peer_cmd_fd); v->peer_cmd_fd = -1; }
    if (v->peer_ack_fd >= 0) { close(v->peer_ack_fd); v->peer_ack_fd = -1; }
    if (v->peer_pid > 0) {
        int status = 0;
        pid_t r;
        do {
            r = waitpid(v->peer_pid, &status, 0);
        } while (r < 0 && errno == EINTR);
        rc = (r > 0 && WIFEXITED(status)) ? WEXITSTATUS(status) : -1;
        v->peer_pid = -1;
    }
    return rc;
}
