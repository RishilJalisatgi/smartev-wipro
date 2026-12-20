#define _POSIX_C_SOURCE 200809L
#include "controller.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "can_ids.h"
#include "integration.h"
#include "live_dashboard.h"
#include "logging.h"

/* ------------------------------------------------------------------------
 * Tick task 1: sync the sensor simulator, then receive, validate and
 * dispatch every frame of this tick.
 * ---------------------------------------------------------------------- */

static int is_tick_end(const can_frame_t *f, uint32_t tick)
{
    return f->id == CAN_ID_TICK_END && f->len == 2 &&
           f->checksum == can_frame_compute_checksum(f) &&
           can_get_u16(f->data) == (uint16_t)tick;
}

static void report_rejection(controller_t *c, const can_frame_t *f, can_verdict_t v)
{
    uint32_t t = c->vehicle.tick;
    switch (v) {
    case CAN_REJECT_UNKNOWN_ID:
        c->vehicle.warnings |= WARN_CAN_UNKNOWN_ID;
        ev_log(t, "SECURITY", "REJECT unknown CAN id 0x%03X (len %u)", f->id, f->len);
        break;
    case CAN_REJECT_LENGTH: {
        const can_handler_entry_t *e = can_dispatch_lookup(&c->dispatch, f->id);
        c->vehicle.warnings |= WARN_CAN_BAD_LENGTH;
        ev_log(t, "SECURITY", "REJECT wrong length id 0x%03X: got %u, expected %u",
               f->id, f->len, e ? e->expected_len : 0u);
        break;
    }
    case CAN_REJECT_MALFORMED:
        c->vehicle.warnings |= WARN_CAN_BAD_LENGTH;
        ev_log(t, "SECURITY", "REJECT malformed frame id 0x%03X: length field %u > 8",
               f->id, f->len);
        break;
    case CAN_REJECT_CHECKSUM:
        c->vehicle.warnings |= WARN_CAN_BAD_CHECKSUM;
        ev_log(t, "SECURITY", "REJECT bad checksum id 0x%03X: got 0x%02X, expected 0x%02X",
               f->id, f->checksum, can_frame_compute_checksum(f));
        break;
    case CAN_ACCEPT:
        break;
    }
}

static void task_can_rx(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    size_t buffered = 0;

    vehicle_begin_tick(&c->vehicle, tick);
    can_security_begin_tick(&c->security);

    if (sensor_sim_send_sync(&c->sensor, tick, c->vehicle.actual_speed_dkmh) != 0) {
        ev_log(tick, "ERROR", "cannot sync sensor simulator: %s", strerror(errno));
        c->fatal = 1;
        return;
    }

    for (;;) {
        can_frame_t f;
        int r = sensor_sim_read_frame(&c->sensor, &f);
        if (r <= 0) {
            ev_log(tick, "ERROR", "sensor pipe %s",
                   r == 0 ? "closed unexpectedly" : strerror(errno));
            c->fatal = 1;
            return;
        }
        if (is_tick_end(&f, tick)) {
            break;
        }
        can_verdict_t v = can_security_inspect(&c->security, &f);
        if (v != CAN_ACCEPT) {
            report_rejection(c, &f, v);
            continue;
        }
        if (buffered < CTRL_RX_BUFFER_FRAMES) {
            c->rx_buf[buffered++] = f;
        } else {
            c->rx_overflow_dropped++;
        }
    }

    /* Flood decision needs the whole tick's counts, so dispatch afterwards. */
    can_flood_report_t floods[8];
    size_t nfloods = can_security_collect_floods(&c->security, floods, 8);
    for (size_t i = 0; i < nfloods && i < 8; i++) {
        c->vehicle.warnings |= WARN_CAN_FLOOD;
        ev_log(tick, "SECURITY", "FLOOD id 0x%03X: %u frames in one tick (limit %u), frames dropped",
               floods[i].id, floods[i].count, c->security.flood_limit);
    }

    for (size_t i = 0; i < buffered; i++) {
        if (can_security_should_drop(&c->security, &c->rx_buf[i])) {
            continue;
        }
        can_dispatch_frame(&c->dispatch, &c->rx_buf[i]);
    }
}

/* ------------------------------------------------------------------------
 * Tick task 2: obstacle fusion + TTC (before the drive step, so the brake
 * request acts in the same tick the LiDAR/camera frames arrive).
 * ---------------------------------------------------------------------- */

static void task_obstacle(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    (void)tick;
    obstacle_step(&c->obstacle, &c->vehicle);
}

/* ------------------------------------------------------------------------
 * Tick task 3: control step (runs after Person B's tasks so their requests
 * - V2V slowdown, battery fault - take effect in the same tick).
 * ---------------------------------------------------------------------- */

static void task_drive(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    (void)tick;
    drive_step(&c->drive, &c->vehicle);
}

/* ------------------------------------------------------------------------
 * Tick task 4: battery - coulomb counting, regeneration, low-battery flag
 * (after the drive step: it needs this tick's speed; the flag it sets limits
 * the speed from the next tick on).
 * ---------------------------------------------------------------------- */

static void task_battery(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    (void)tick;
    battery_step(&c->battery, &c->vehicle);
}

/* ------------------------------------------------------------------------
 * Tick task 5: dashboard every 5 s.
 * ---------------------------------------------------------------------- */

static void task_dashboard(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    const vehicle_t *v = &c->vehicle;
    char warn[160];
    warnings_to_string(v->warnings, warn, sizeof warn);
    ev_log(tick, "DASHBOARD", "speed=%.1f km/h pwm=%.1f%% battery=%.2f%% state=%s media=%s warnings=%s",
           v->actual_speed_dkmh / 10.0, (double)v->pwm_duty_pct, v->battery_pct,
           vehicle_state_name(v->state), media_state_name(v->media), warn);
}

/* ------------------------------------------------------------------------
 * Optional task: live text dashboard (--live), redrawn every tick.
 * ---------------------------------------------------------------------- */
static void task_live(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    (void)tick;
    live_dashboard_draw(&c->vehicle, c->drive.last_target_kmh,
                        speed_source_name(c->drive.last_source), c->cfg.duration_ticks);
}

/* ------------------------------------------------------------------------
 * Lifecycle
 * ---------------------------------------------------------------------- */

void controller_config_default(controller_config_t *cfg)
{
    cfg->duration_ticks      = CTRL_DEFAULT_DURATION_TICKS;
    cfg->initial_battery_pct = 80.0;
    cfg->tick_delay_ms       = 0;
    cfg->live                = 0;
}

int controller_init(controller_t *c, const controller_config_t *cfg)
{
    /* Line-buffered output before anything is printed (Person B logs during
     * personb_init; setvbuf after the first output would have no effect). */
    setvbuf(stdout, NULL, _IOLBF, 0);
    memset(c, 0, sizeof *c);
    c->cfg = *cfg;
    c->sensor.pid = -1;
    c->sensor.cmd_fd = c->sensor.rx_fd = -1;

    vehicle_init(&c->vehicle, cfg->initial_battery_pct);
    can_dispatch_init(&c->dispatch);
    sched_init(&c->scheduler);

    if (can_handlers_register_core(&c->dispatch, &c->vehicle) != 0) {
        fprintf(stderr, "controller: core handler registration failed\n");
        return -1;
    }

    drive_init(&c->drive);
    obstacle_init(&c->obstacle);
    battery_init(&c->battery, &c->vehicle);

    /* Tick order: A can_rx -> B tasks -> A obstacle -> A drive -> A battery -> A dashboard. */
    if (sched_add(&c->scheduler, "can_rx", 1, 0, task_can_rx, c) != 0) {
        fprintf(stderr, "controller: scheduler setup failed\n");
        return -1;
    }

    smartev_services_t svc = { &c->vehicle, &c->dispatch, &c->scheduler };
    if (personb_init(&svc) != 0) {
        fprintf(stderr, "controller: personb_init failed\n");
        return -1;
    }
    c->personb_ready = 1;

    if (sched_add(&c->scheduler, "obstacle",  1, 0, task_obstacle,  c) != 0 ||
        sched_add(&c->scheduler, "drive",     1, 0, task_drive,     c) != 0 ||
        sched_add(&c->scheduler, "battery",   1, 0, task_battery,   c) != 0 ||
        sched_add(&c->scheduler, "dashboard", 5, 0, task_dashboard, c) != 0) {
        fprintf(stderr, "controller: scheduler setup failed\n");
        personb_shutdown();
        c->personb_ready = 0;
        return -1;
    }

    if (cfg->live && sched_add(&c->scheduler, "live", 1, 0, task_live, c) != 0) {
        fprintf(stderr, "controller: scheduler setup failed\n");
        personb_shutdown();
        c->personb_ready = 0;
        return -1;
    }
    /* Security reads the same table that dispatch uses, so initialise it
     * after all handlers (A's and B's) are registered. */
    can_security_init(&c->security, &c->dispatch, CAN_FLOOD_LIMIT);

    signal(SIGPIPE, SIG_IGN);       /* report EPIPE as an error, don't die */

    if (sensor_sim_start(&c->sensor) != 0) {
        fprintf(stderr, "controller: cannot start sensor simulator: %s\n", strerror(errno));
        personb_shutdown();
        c->personb_ready = 0;
        return -1;
    }
    c->sensor_running = 1;
    printf("[boot   ] controller pid=%d started sensor simulator pid=%d (pipes: sync + frames)\n",
           (int)getpid(), (int)c->sensor.pid);
    printf("[boot   ] initial battery %.2f%%, drive length %u s\n",
           c->vehicle.battery_pct, (unsigned)cfg->duration_ticks);
    return 0;
}

int controller_run(controller_t *c)
{
    for (uint32_t tick = 0; tick <= c->cfg.duration_ticks; tick++) {
        sched_run_tick(&c->scheduler, tick);
        if (c->fatal) {
            return -1;
        }
        if (c->cfg.tick_delay_ms > 0) {
            struct timespec ts = { c->cfg.tick_delay_ms / 1000u,
                                   (long)(c->cfg.tick_delay_ms % 1000u) * 1000000L };
            nanosleep(&ts, NULL);
        }
    }
    return 0;
}

int controller_shutdown(controller_t *c)
{
    int child_rc = 0;
    if (c->sensor_running) {
        child_rc = sensor_sim_stop(&c->sensor);
        c->sensor_running = 0;
        printf("[shutdown] sensor simulator exited with status %d\n", child_rc);
    }
    if (c->personb_ready) {
        personb_shutdown();
        c->personb_ready = 0;
    }
    const can_security_stats_t *s = &c->security.stats;
    printf("[summary ] CAN frames seen=%u accepted=%u rejected(unknown_id=%u length=%u checksum=%u malformed=%u) "
           "floods=%u flood_dropped=%u overflow_dropped=%u\n",
           s->frames_seen, s->frames_accepted, s->rejected_unknown_id, s->rejected_length,
           s->rejected_checksum, s->rejected_malformed, s->flood_events,
           s->flood_frames_dropped, c->rx_overflow_dropped);
    return child_rc == 0 ? 0 : -1;
}
