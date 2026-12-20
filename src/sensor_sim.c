#define _POSIX_C_SOURCE 200809L
#include "sensor_sim.h"

#include <errno.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "can_ids.h"
#include "scenario.h"

/* ------------------------------------------------------------------------
 * Scenario script (pure function of the tick; no I/O, unit-testable).
 * Values come from the assignment; ID/payload conventions from can_ids.h.
 * ---------------------------------------------------------------------- */

/* The scenario values (18.0 m, 19.0 m, 10 m/s, event times ...) live in
 * scenario.c (defaults = the assignment); --scenario FILE can override them. */
static scenario_t g_scn;
static int        g_scn_set;

void sensor_set_scenario(const scenario_t *s)
{
    g_scn = *s;
    g_scn_set = 1;
}

static const scenario_t *scn(void)
{
    if (!g_scn_set) {
        scenario_defaults(&g_scn);
        g_scn_set = 1;
    }
    return &g_scn;
}

static uint16_t to_cm(double metres) { return (uint16_t)(metres * 100.0 + 0.5); }

typedef struct {
    can_frame_t *out;
    size_t       max;
    size_t       n;
} emitter_t;

static void emit(emitter_t *e, uint16_t id, const uint8_t *data, uint8_t len)
{
    if (e->n < e->max && can_frame_build(&e->out[e->n], id, data, len) == 0) {
        e->n++;
    }
}

static void emit_u16(emitter_t *e, uint16_t id, uint16_t value)
{
    uint8_t d[2];
    can_put_u16(d, value);
    emit(e, id, d, 2);
}

static int16_t deci(double c) { return (int16_t)(c * 10.0 + (c < 0 ? -0.5 : 0.5)); }

static int16_t coolant_deci_c(uint32_t t)      /* scenario: Mission 6 (95 C at 45 s, 78 C at 50 s) */
{
    const scenario_t *s = scn();
    if (t >= s->coolant_cool_tick) { return deci(s->coolant_cool_c); }
    if (t >= s->coolant_hot_tick)  { return deci(s->coolant_hot_c); }
    return deci(s->coolant_normal_c);
}

static int16_t battery_temp_deci_c(uint32_t t) /* scenario: Mission 6 (65 C at 55 s, 40 C at 65 s) */
{
    const scenario_t *s = scn();
    if (t >= s->batt_cool_tick) { return deci(s->batt_cool_c); }
    if (t >= s->batt_hot_tick)  { return deci(s->batt_hot_c); }
    return deci(s->batt_normal_c);
}

size_t sensor_script_frames(uint32_t tick, uint16_t actual_speed_dkmh,
                            can_frame_t *out, size_t max)
{
    const scenario_t *sc = scn();
    emitter_t e = { out, max, 0 };
    uint8_t d[CAN_MAX_DATA];

    /* Wheel speed: one frame per tick; 8 at t=16 (Mission 7 flood). */
    unsigned speed_frames = (tick == sc->flood_tick) ? sc->flood_frames : 1u;
    for (unsigned i = 0; i < speed_frames; i++) {
        emit_u16(&e, CAN_ID_SPEED, actual_speed_dkmh);
    }

    /* Driver requests (Missions 1 and 2). */
    if (tick == sc->req1_tick) { emit_u16(&e, CAN_ID_DRIVER_REQ, sc->req1_kmh); }
    if (tick == sc->req2_tick) { emit_u16(&e, CAN_ID_DRIVER_REQ, sc->req2_kmh); }

    /* Mission 7 attacks. */
    if (tick == sc->attack_tick) {
        d[0] = 0xDE; d[1] = 0xAD;
        emit(&e, CAN_ID_ATTACK_UNKNOWN, d, 2);          /* unknown ID        */
        for (uint8_t i = 0; i < 5; i++) { d[i] = (uint8_t)(i + 1); }
        emit(&e, CAN_ID_SPEED, d, 5);                   /* wrong length      */
    }
    if (tick == sc->checksum_tick && e.n < e.max) {
        can_put_u16(d, actual_speed_dkmh);
        if (can_frame_build(&e.out[e.n], CAN_ID_SPEED, d, 2) == 0) {
            e.out[e.n].checksum ^= 0x5Au;               /* corrupt checksum  */
            e.n++;
        }
    }

    /* Mission 3: obstacle 20..29 s, cleared at 30 s. */
    if (tick >= sc->obstacle_start_tick && tick < sc->obstacle_clear_tick) {
        can_put_u16(&d[0], to_cm(sc->lidar_m));
        can_put_u16(&d[2], to_cm(sc->closing_mps));
        emit(&e, CAN_ID_LIDAR, d, 4);
        emit_u16(&e, CAN_ID_CAMERA, to_cm(sc->camera_m));
    }
    if (tick == sc->obstacle_clear_tick) {
        d[0] = 1;
        emit(&e, CAN_ID_OBSTACLE_CLEAR, d, 1);
    }

    /* Mission 4: road closed at row 4, column 7 (handled by Person B). */
    if (tick == sc->closed_tick) {
        d[0] = sc->closed_row; d[1] = sc->closed_col;
        emit(&e, CAN_ID_ROAD_CLOSED, d, 2);
    }

    /* Mission 6: temperatures every tick (handled by Person B). */
    emit_u16(&e, CAN_ID_COOLANT_TEMP, (uint16_t)coolant_deci_c(tick));
    emit_u16(&e, CAN_ID_BATTERY_TEMP, (uint16_t)battery_temp_deci_c(tick));

    /* Mission 6: OBD-II at 60 s (reads), clear attempts at 61 s (refused,
     * battery 65 C) and 65 s (allowed, battery 40 C). Max 4 per tick so the
     * scenario never trips the flood limit by itself. */
    if (tick == sc->obd_read_tick) {
        static const uint8_t reads[4][2] = {
            { OBD_MODE_CURRENT_DATA, OBD_PID_SPEED },
            { OBD_MODE_CURRENT_DATA, OBD_PID_COOLANT },
            { OBD_MODE_CURRENT_DATA, OBD_PID_CHARGE },
            { OBD_MODE_READ_DTC,     0x00 },
        };
        for (size_t i = 0; i < 4; i++) {
            emit(&e, CAN_ID_OBD_REQUEST, reads[i], 2);
        }
    }
    if (tick == sc->obd_clear_refused_tick || tick == sc->obd_clear_ok_tick) {
        d[0] = OBD_MODE_CLEAR_DTC; d[1] = 0x00;
        emit(&e, CAN_ID_OBD_REQUEST, d, 2);
    }

    return e.n;
}

/* ------------------------------------------------------------------------
 * Child process
 * ---------------------------------------------------------------------- */

static int valid_sync(const can_frame_t *f)
{
    return f->id == CAN_ID_SYNC && f->len == 4 &&
           f->checksum == can_frame_compute_checksum(f);
}

/* Never returns. Uses _exit so the parent's stdio buffers are not flushed. */
static void sensor_child_main(int cmd_fd, int tx_fd)
{
    for (;;) {
        can_frame_t sync;
        int r = can_pipe_read(cmd_fd, &sync);
        if (r == 0) {
            _exit(0);                       /* controller closed the pipe */
        }
        if (r < 0 || !valid_sync(&sync)) {
            _exit(2);
        }
        uint16_t tick  = can_get_u16(&sync.data[0]);
        uint16_t speed = can_get_u16(&sync.data[2]);

        can_frame_t frames[SENSOR_SCRIPT_MAX_FRAMES];
        size_t n = sensor_script_frames(tick, speed, frames, SENSOR_SCRIPT_MAX_FRAMES);
        for (size_t i = 0; i < n; i++) {
            if (can_pipe_write(tx_fd, &frames[i]) != 0) {
                _exit(3);
            }
        }
        can_frame_t end;
        uint8_t d[2];
        can_put_u16(d, tick);
        can_frame_build(&end, CAN_ID_TICK_END, d, 2);
        if (can_pipe_write(tx_fd, &end) != 0) {
            _exit(3);
        }
    }
}

int sensor_sim_start(sensor_sim_t *s)
{
    int cmd[2], data[2];

    s->pid = -1;
    s->cmd_fd = s->rx_fd = -1;

    if (pipe(cmd) != 0) {
        return -1;
    }
    if (pipe(data) != 0) {
        int saved = errno;
        close(cmd[0]); close(cmd[1]);
        errno = saved;
        return -1;
    }

    pid_t pid = fork();
    if (pid < 0) {
        int saved = errno;
        close(cmd[0]); close(cmd[1]); close(data[0]); close(data[1]);
        errno = saved;
        return -1;
    }
    if (pid == 0) {
        close(cmd[1]);
        close(data[0]);
        sensor_child_main(cmd[0], data[1]);   /* does not return */
    }

    close(cmd[0]);
    close(data[1]);
    s->pid    = pid;
    s->cmd_fd = cmd[1];
    s->rx_fd  = data[0];
    return 0;
}

int sensor_sim_send_sync(sensor_sim_t *s, uint32_t tick, uint16_t actual_speed_dkmh)
{
    uint8_t d[4];
    can_frame_t f;
    can_put_u16(&d[0], (uint16_t)tick);
    can_put_u16(&d[2], actual_speed_dkmh);
    if (can_frame_build(&f, CAN_ID_SYNC, d, 4) != 0) {
        return -1;
    }
    return can_pipe_write(s->cmd_fd, &f);
}

int sensor_sim_read_frame(sensor_sim_t *s, can_frame_t *f)
{
    return can_pipe_read(s->rx_fd, f);
}

int sensor_sim_stop(sensor_sim_t *s)
{
    if (s->pid <= 0) {
        return 0;
    }
    if (s->cmd_fd >= 0) { close(s->cmd_fd); s->cmd_fd = -1; }
    if (s->rx_fd  >= 0) { close(s->rx_fd);  s->rx_fd  = -1; }

    int status = 0;
    pid_t r;
    do {
        r = waitpid(s->pid, &status, 0);
    } while (r < 0 && errno == EINTR);
    s->pid = -1;

    if (r < 0 || !WIFEXITED(status)) {
        return -1;
    }
    return WEXITSTATUS(status);
}
