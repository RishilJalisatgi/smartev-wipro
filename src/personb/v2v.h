/* v2v.h - vehicle-to-vehicle messages over UDP on 127.0.0.1 (Person B, Mission 5).
 *
 * Message format (ASCII): SMARTEV-V2V|<TYPE>|<SENDER>|<SEQ>
 * Only TYPE == BRAKE from another vehicle is acted on (20 km/h for 5 s);
 * everything else (other magic, other types, our own id, malformed) is ignored.
 *
 * The neighbouring car is a separate process (fork) with its own UDP socket
 * on 127.0.0.1:5006. It runs in lock-step with the controller over a pipe:
 * each tick the controller sends the tick number, the peer sends the UDP
 * datagrams scheduled for that tick and replies with how many of our own
 * broadcasts it has received. So delivery is deterministic.
 */
#ifndef V2V_H
#define V2V_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#define V2V_PORT         5005u        /* this vehicle listens here */
#define V2V_PEER_PORT    5006u        /* neighbouring vehicle      */
#define V2V_MAGIC        "SMARTEV-V2V"
#define V2V_SELF_ID      "EV-01"
#define V2V_PEER_ID      "VEH-B"
#define V2V_SLOW_KMH     20u
#define V2V_HOLD_TICKS   5u
#define V2V_MSG_MAX      128u

typedef struct {
    int      sock;          /* our UDP receive socket, -1 if disabled */
    pid_t    peer_pid;      /* neighbouring vehicle process, -1 if not running */
    int      peer_cmd_fd;   /* controller -> peer: u32 tick      */
    int      peer_ack_fd;   /* peer -> controller: u32 rx count  */
    uint32_t peer_rx;       /* our broadcasts the peer has received */
    uint32_t rx_total, rx_brake, rx_ignored, tx_total;
    uint32_t seq;
    bool     window_active;
    uint32_t window_start, window_end;   /* inclusive ticks of the last BRAKE window */
    char     last_msg[V2V_MSG_MAX];
    uint32_t last_msg_tick;
    bool     last_msg_accepted;
} v2v_t;

void v2v_init(v2v_t *v);
/* Binds 127.0.0.1:port, non-blocking. 0 ok, -1 error (errno set). */
int  v2v_open(v2v_t *v, uint16_t port);
/* Forks the neighbouring vehicle. 0 ok, -1 error. */
int  v2v_peer_start(v2v_t *v);
/* Lock-step: lets the peer send its datagrams for `tick`. 0 ok, -1 peer gone. */
int  v2v_peer_step(v2v_t *v, uint32_t tick);
/* Reads one queued datagram (NUL-terminated). 1 read, 0 none, -1 error. */
int  v2v_recv(v2v_t *v, char *buf, size_t cap, uint16_t *src_port);
/* Sends one datagram to 127.0.0.1:port. 0 ok. */
int  v2v_send(uint16_t port, const char *msg);
/* Stops the peer and closes everything. Returns the peer's exit status (0 clean). */
int  v2v_close(v2v_t *v);

/* Pure helpers (unit-tested). */
/* 1 if msg is a BRAKE warning from another vehicle (sender/seq filled), else 0. */
int    v2v_parse_brake(const char *msg, char *sender, size_t cap, unsigned *seq);
/* Datagrams the neighbouring vehicle sends at `tick`. Returns the count. */
size_t v2v_peer_script(uint32_t tick, const char **out, size_t max);

#endif
