/* personb.c - Person B integration: CAN handlers and scheduler tasks. */
#define _POSIX_C_SOURCE 200809L
#include "personb.h"

#include <errno.h>
#include <string.h>

#include "can_ids.h"
#include "gps.h"
#include "logging.h"

static personb_t g_b;

const personb_t *personb_state(void) { return &g_b; }

static int16_t get_i16(const uint8_t *d) { return (int16_t)can_get_u16(d); }

static void report_dtc(const char *code, const char *desc, uint32_t tick)
{
    int r = dtc_report(&g_b.dtcs, code, desc, tick);
    if (r == 1) {
        ev_log(tick, "DTC", "stored %s: %s", code, desc);
    } else if (r < 0) {
        ev_log(tick, "ERROR", "DTC %s not stored: out of memory", code);
    }
}

static void log_map(uint32_t tick)
{
    char row[32];
    ev_log(tick, "NAV", "map      0 1 2 3 4 5 6 7   (V vehicle, G goal, * route, # blocked, X closed)");
    for (int r = 0; r < GRID_N; r++) {
        nav_map_row(&g_b.nav, r, row, sizeof row);
        ev_log(tick, "NAV", "map  %d   %s", r, row);
    }
}

static void log_route(uint32_t tick, const char *what)
{
    char route[GRID_CELLS * 8];
    nav_route_string(&g_b.nav, route, sizeof route);
    ev_log(tick, "NAV", "%s (%d steps): %s", what, nav_steps_left(&g_b.nav), route);
}

/* ---------------- CAN handlers (called from A's can_rx after validation) ---------------- */

static void on_coolant(const can_frame_t *f, void *ctx)
{
    (void)ctx;
    int16_t prev = g_b.thermal.coolant_dc;
    bool seen = g_b.thermal.coolant_seen;
    thermal_set_coolant(&g_b.thermal, get_i16(f->data));
    if (!seen || prev != g_b.thermal.coolant_dc) {
        ev_log(g_b.vehicle->tick, "THERMAL", "coolant %.1f C (0x140)", g_b.thermal.coolant_dc / 10.0);
    }
}

static void on_battery_temp(const can_frame_t *f, void *ctx)
{
    (void)ctx;
    int16_t prev = g_b.thermal.battery_dc;
    bool seen = g_b.thermal.battery_seen;
    thermal_set_battery(&g_b.thermal, get_i16(f->data));
    if (!seen || prev != g_b.thermal.battery_dc) {
        ev_log(g_b.vehicle->tick, "THERMAL", "battery temperature %.1f C (0x150)",
               g_b.thermal.battery_dc / 10.0);
    }
}

static void on_road_closed(const can_frame_t *f, void *ctx)
{
    (void)ctx;
    uint32_t t = g_b.vehicle->tick;
    int r = f->data[0], c = f->data[1];
    if (!nav_close_cell(&g_b.nav, r, c)) {
        ev_log(t, "NAV", "road closure (%d,%d) outside the 8x8 grid ignored", r, c);
        return;
    }
    bool on_route = nav_route_contains(&g_b.nav, r, c);
    ev_log(t, "NAV", "ROAD CLOSED at (%d,%d) via CAN 0x160 - %s", r, c,
           on_route ? "on the current route, recalculating" : "not on the current route");
    report_dtc(DTC_ROUTE_CLOSURE, t);
    if (on_route) {
        g_b.nav.reroute_pending = true;
    }
}

static void on_obd_request(const can_frame_t *f, void *ctx)
{
    (void)ctx;
    if (g_b.obd_queued < PERSONB_OBD_QUEUE) {
        g_b.obd_queue[g_b.obd_queued].mode = f->data[0];
        g_b.obd_queue[g_b.obd_queued].pid = f->data[1];
        g_b.obd_queued++;
    } else {
        g_b.obd_dropped++;
    }
}

/* ---------------- scheduler tasks ---------------- */

static void task_v2v(void *ctx, uint32_t tick)
{
    vehicle_t *v = ctx;
    if (!g_b.v2v_enabled) {
        return;
    }
    /* Broadcast our own BRAKE warning when the car starts safety braking. */
    if (v->state == STATE_BRAKE && g_b.prev_state != STATE_BRAKE) {
        char msg[64];
        snprintf(msg, sizeof msg, "%s|BRAKE|%s|%u", V2V_MAGIC, V2V_SELF_ID, (unsigned)++g_b.v2v.seq);
        if (v2v_send(V2V_PEER_PORT, msg) == 0) {
            g_b.v2v.tx_total++;
            ev_log(tick, "V2V", "sent \"%s\" to 127.0.0.1:%u", msg, (unsigned)V2V_PEER_PORT);
        }
    }
    g_b.prev_state = v->state;

    uint32_t peer_rx_before = g_b.v2v.peer_rx;
    if (g_b.v2v.peer_pid > 0 && v2v_peer_step(&g_b.v2v, tick) != 0) {
        ev_log(tick, "ERROR", "V2V neighbouring vehicle process lost: %s", strerror(errno));
        int st = v2v_close(&g_b.v2v);
        (void)st;
        g_b.v2v_enabled = false;
        return;
    }
    if (g_b.v2v.peer_rx > peer_rx_before) {
        ev_log(tick, "V2V", "%s received %u of our broadcast(s)", V2V_PEER_ID, (unsigned)g_b.v2v.peer_rx);
    }

    char buf[V2V_MSG_MAX];
    uint16_t src = 0;
    int r;
    while ((r = v2v_recv(&g_b.v2v, buf, sizeof buf, &src)) == 1) {
        char sender[16];
        unsigned seq = 0;
        g_b.v2v.rx_total++;
        snprintf(g_b.v2v.last_msg, sizeof g_b.v2v.last_msg, "%s", buf);
        g_b.v2v.last_msg_tick = tick;
        if (v2v_parse_brake(buf, sender, sizeof sender, &seq)) {
            g_b.v2v.rx_brake++;
            g_b.v2v.last_msg_accepted = true;
            vehicle_request_v2v_slowdown(v, V2V_SLOW_KMH, V2V_HOLD_TICKS);
            g_b.v2v.window_active = true;
            g_b.v2v.window_start = tick;
            g_b.v2v.window_end = tick + V2V_HOLD_TICKS - 1u;
            ev_log(tick, "V2V", "BRAKE warning from %s (seq %u, 127.0.0.1:%u) -> limit %u km/h for %u s (t=%u..%u)",
                   sender, seq, (unsigned)src, (unsigned)V2V_SLOW_KMH, (unsigned)V2V_HOLD_TICKS,
                   (unsigned)g_b.v2v.window_start, (unsigned)g_b.v2v.window_end);
            report_dtc(DTC_V2V_WARNING, tick);
        } else {
            g_b.v2v.rx_ignored++;
            g_b.v2v.last_msg_accepted = false;
            ev_log(tick, "V2V", "ignored unrelated message \"%s\" from 127.0.0.1:%u", buf, (unsigned)src);
        }
    }
    if (r < 0) {
        ev_log(tick, "ERROR", "V2V receive failed: %s", strerror(errno));
    }
    if (g_b.v2v.window_active && tick > g_b.v2v.window_end) {
        g_b.v2v.window_active = false;
        ev_log(tick, "V2V", "%u s speed restriction ended (t=%u..%u)", (unsigned)V2V_HOLD_TICKS,
               (unsigned)g_b.v2v.window_start, (unsigned)g_b.v2v.window_end);
    }
}

static void task_thermal(void *ctx, uint32_t tick)
{
    vehicle_t *v = ctx;
    unsigned ev = thermal_update(&g_b.thermal);
    double cool = g_b.thermal.coolant_dc / 10.0, batt = g_b.thermal.battery_dc / 10.0;

    if (ev & THERM_EV_FAN_ON) {
        ev_log(tick, "THERMAL", "COOLING FAN ON: coolant %.1f C >= %.1f C", cool, THERM_FAN_ON_DC / 10.0);
    }
    if (ev & THERM_EV_FAN_OFF) {
        ev_log(tick, "THERMAL", "COOLING FAN OFF: coolant %.1f C <= %.1f C", cool, THERM_FAN_OFF_DC / 10.0);
    }
    if (ev & THERM_EV_OVERTEMP) {
        vehicle_set_battery_fault(v, true);
        ev_log(tick, "THERMAL", "BATTERY OVER-TEMPERATURE: %.1f C > %.1f C -> battery fault, controlled stop",
               batt, THERM_BATT_LIMIT_DC / 10.0);
        report_dtc(DTC_BATTERY_OVERTEMP, tick);
    }
    if (ev & THERM_EV_OVERTEMP_CLR) {
        vehicle_set_battery_fault(v, false);
        dtc_set_inactive(&g_b.dtcs, "P0A7E", tick);
        ev_log(tick, "THERMAL", "battery temperature %.1f C <= %.1f C -> battery fault cleared (P0A7E kept)",
               batt, THERM_BATT_LIMIT_DC / 10.0);
        if (v->obstacle_active) {
            ev_log(tick, "THERMAL", "resume BLOCKED: obstacle hold (higher priority than V2V/driver) still active");
        } else {
            ev_log(tick, "THERMAL", "no other safety hold active -> vehicle may resume");
        }
    }
}

static void task_nav_replan(void *ctx, uint32_t tick)
{
    (void)ctx;
    if (!g_b.nav.reroute_pending) {
        return;
    }
    g_b.nav.reroute_pending = false;
    g_b.nav.replans++;
    ev_log(tick, "NAV", "recalculating route with A* from current position (%d,%d)",
           g_b.nav.pos.r, g_b.nav.pos.c);
    if (nav_plan(&g_b.nav)) {
        log_route(tick, "new route");
    } else {
        ev_log(tick, "NAV", "WARNING: destination (%d,%d) unreachable", g_b.nav.goal.r, g_b.nav.goal.c);
        report_dtc(DTC_NO_ROUTE, tick);
    }
    log_map(tick);
}

static void task_nav_move(void *ctx, uint32_t tick)
{
    vehicle_t *v = ctx;
    nav_t *n = &g_b.nav;
    if (n->arrived) {
        return;
    }
    vehicle_info_t info;
    vehicle_get_info(v, &info);
    bool moving = (info.state == STATE_CRUISE || info.state == STATE_SLOW) && info.speed_dkmh > 0;
    if (!moving) {
        ev_log(tick, "NAV", "holding at (%d,%d): vehicle not moving (%s, %.1f km/h)",
               n->pos.r, n->pos.c, vehicle_state_name(info.state), info.speed_dkmh / 10.0);
        return;
    }
    if (!nav_advance(n)) {
        ev_log(tick, "NAV", "holding at (%d,%d): no route", n->pos.r, n->pos.c);
        return;
    }
    ev_log(tick, "NAV", "moved to (%d,%d), %d steps to destination", n->pos.r, n->pos.c, nav_steps_left(n));
    if (n->arrived) {
        ev_log(tick, "NAV", "DESTINATION (%d,%d) REACHED", n->goal.r, n->goal.c);
    }
}

static void task_gps(void *ctx, uint32_t tick)
{
    (void)ctx;
    double lat, lon;
    gps_from_cell(g_b.nav.pos.r, g_b.nav.pos.c, &lat, &lon);
    if (g_b.gps_fp != NULL && gps_write(g_b.gps_fp, tick, g_b.nav.pos.r, g_b.nav.pos.c) == 0) {
        g_b.gps_rows++;
    }
    ev_log(tick, "GPS", "(%d,%d) lat=%.4f lon=%.4f -> %s", g_b.nav.pos.r, g_b.nav.pos.c, lat, lon,
           PERSONB_GPS_FILE);
}

/* Records Person A's safety/security events as DTCs (edge-triggered on the
 * warning bits: CAN flags are from this tick's can_rx, the others from the
 * previous tick's drive/battery step). */
static void task_dtc_monitor(void *ctx, uint32_t tick)
{
    vehicle_t *v = ctx;
    uint32_t w = v->warnings, p = g_b.prev_warnings;
    static const struct { uint32_t bit; const char *code; const char *desc; bool condition; } k[] = {
        { WARN_CAN_UNKNOWN_ID,   DTC_CAN_UNKNOWN_ID,  false },
        { WARN_CAN_BAD_LENGTH,   DTC_CAN_BAD_LENGTH,  false },
        { WARN_CAN_BAD_CHECKSUM, DTC_CAN_CHECKSUM,    false },
        { WARN_CAN_FLOOD,        DTC_CAN_FLOOD,       false },
        { WARN_OVERSPEED,        DTC_OVERSPEED,       true },
        { WARN_OBSTACLE,         DTC_OBSTACLE_BRAKE,  true },
        { WARN_LOW_BATTERY,      DTC_BATTERY_LOW,     true },
    };
    for (size_t i = 0; i < sizeof k / sizeof k[0]; i++) {
        bool now = (w & k[i].bit) != 0, before = (p & k[i].bit) != 0;
        if (now && !before) {
            report_dtc(k[i].code, k[i].desc, tick);
        } else if (!now && before && k[i].condition) {
            dtc_set_inactive(&g_b.dtcs, k[i].code, tick);
        }
    }
    g_b.prev_warnings = w;
}

static void hex(char *out, size_t cap, const uint8_t *p, size_t n)
{
    size_t len = 0;
    out[0] = '\0';
    for (size_t i = 0; i < n && len + 4u < cap; i++) {
        len += (size_t)snprintf(out + len, cap - len, "%s%02X", i ? " " : "", (unsigned)p[i]);
    }
}

static void task_obd(void *ctx, uint32_t tick)
{
    vehicle_t *v = ctx;
    if (g_b.obd_dropped) {
        ev_log(tick, "OBD", "%u request(s) dropped (queue full)", (unsigned)g_b.obd_dropped);
        g_b.obd_dropped = 0;
    }
    for (size_t i = 0; i < g_b.obd_queued; i++) {
        uint8_t mode = g_b.obd_queue[i].mode, pid = g_b.obd_queue[i].pid;
        vehicle_info_t info;
        vehicle_get_info(v, &info);
        obd_inputs_t in = {
            .speed_kmh = info.speed_dkmh / 10.0,
            .coolant_c = g_b.thermal.coolant_dc / 10.0,
            .battery_pct = info.battery_pct,
            .clear_allowed = !g_b.thermal.overtemp && !info.battery_fault,
        };
        uint8_t req[2] = { mode, pid };
        uint8_t resp[OBD_MAX_PAYLOAD];
        can_frame_t frames[OBD_MAX_FRAMES];
        size_t len = obd_service(&in, &g_b.dtcs.stored, mode, pid, resp, sizeof resp);
        size_t nf = obd_frames(resp, len, frames, OBD_MAX_FRAMES);

        obd_log_entry_t *e = &g_b.obd_log[g_b.obd_log_n % PERSONB_OBD_LOG];
        g_b.obd_log_n++;
        memset(e, 0, sizeof *e);
        e->tick = tick;
        e->mode = mode;
        e->pid = pid;
        snprintf(e->name, sizeof e->name, "%s", obd_request_name(mode, pid));
        hex(e->request, sizeof e->request, req, sizeof req);
        hex(e->payload, sizeof e->payload, resp, len);
        e->nframes = nf;
        obd_decode(resp, len, e->decoded, sizeof e->decoded);

        ev_log(tick, "OBD", "REQUEST  0x%03X [%s] %s", (unsigned)CAN_ID_OBD_REQUEST, e->request, e->name);
        for (size_t k = 0; k < nf; k++) {
            hex(e->frames[k], sizeof e->frames[k], frames[k].data, frames[k].len);
            ev_log(tick, "OBD", "RESPONSE 0x%03X [%s] chk 0x%02X", (unsigned)frames[k].id, e->frames[k],
                   (unsigned)frames[k].checksum);
        }
        ev_log(tick, "OBD", "DECODED  %s", e->decoded);

        if (mode == OBD_MODE_CLEAR_DTC && len >= 1 && resp[0] == OBD_MODE_CLEAR_DTC + 0x40u) {
            size_t n = dtc_clear_all(&g_b.dtcs, tick);
            ev_log(tick, "DTC", "OBD Mode 04: %zu stored DTC(s) cleared (kept in the report as history)", n);
        } else if (mode == OBD_MODE_CLEAR_DTC) {
            ev_log(tick, "DTC", "OBD Mode 04 refused: battery over-temperature still active, DTCs kept");
        }
    }
    g_b.obd_queued = 0;
}

/* ---------------- integration contract ---------------- */

int personb_init(const smartev_services_t *svc)
{
    memset(&g_b, 0, sizeof g_b);
    g_b.vehicle = svc->vehicle;
    g_b.prev_state = svc->vehicle->state;
    nav_init(&g_b.nav);
    thermal_init(&g_b.thermal);
    dtc_store_init(&g_b.dtcs);
    v2v_init(&g_b.v2v);

    int rc = 0;
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_COOLANT_TEMP, 2, on_coolant, NULL, "coolant_temp");
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_BATTERY_TEMP, 2, on_battery_temp, NULL, "battery_temp");
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_ROAD_CLOSED,  2, on_road_closed, NULL, "road_closed");
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_OBD_REQUEST,  2, on_obd_request, NULL, "obd_request");
    vehicle_t *v = svc->vehicle;
    rc |= sched_add(svc->scheduler, "b_v2v",         1, 0, task_v2v, v);
    rc |= sched_add(svc->scheduler, "b_thermal",     1, 0, task_thermal, v);
    rc |= sched_add(svc->scheduler, "b_nav_replan",  1, 0, task_nav_replan, v);
    rc |= sched_add(svc->scheduler, "b_nav_move",    NAV_MOVE_PERIOD, NAV_MOVE_PERIOD, task_nav_move, v);
    rc |= sched_add(svc->scheduler, "b_gps",         GPS_LOG_PERIOD, 0, task_gps, v);
    rc |= sched_add(svc->scheduler, "b_dtc_monitor", 1, 0, task_dtc_monitor, v);
    rc |= sched_add(svc->scheduler, "b_obd",         1, 0, task_obd, v);
    if (rc != 0) {
        fprintf(stderr, "personb: handler/task registration failed\n");
        return -1;
    }

    g_b.gps_fp = gps_open(PERSONB_GPS_FILE);
    if (g_b.gps_fp == NULL) {
        fprintf(stderr, "personb: cannot create %s: %s\n", PERSONB_GPS_FILE, strerror(errno));
        return -1;
    }

    if (nav_plan(&g_b.nav)) {
        memcpy(g_b.nav.initial_route, g_b.nav.route, sizeof g_b.nav.route);
        g_b.nav.initial_route_len = g_b.nav.route_len;
        log_route(0, "A* initial route (0,0) -> (7,7)");
    } else {
        ev_log(0, "NAV", "WARNING: no route from (0,0) to (7,7)");
    }
    log_map(0);

    if (v2v_open(&g_b.v2v, V2V_PORT) != 0) {
        ev_log(0, "V2V", "WARNING: V2V disabled, cannot bind UDP 127.0.0.1:%u (%s)",
               (unsigned)V2V_PORT, strerror(errno));
    } else if (v2v_peer_start(&g_b.v2v) != 0) {
        ev_log(0, "V2V", "WARNING: V2V disabled, cannot start the neighbouring vehicle (%s)", strerror(errno));
        v2v_close(&g_b.v2v);
    } else {
        g_b.v2v_enabled = true;
        ev_log(0, "V2V", "listening on UDP 127.0.0.1:%u; neighbouring vehicle %s pid=%d on 127.0.0.1:%u",
               (unsigned)V2V_PORT, V2V_PEER_ID, (int)g_b.v2v.peer_pid, (unsigned)V2V_PEER_PORT);
    }
    g_b.ready = true;
    return 0;
}

void personb_shutdown(void)
{
    if (!g_b.ready) {
        return;
    }
    uint32_t end = g_b.vehicle ? g_b.vehicle->tick : 0;
    int peer_rc = v2v_close(&g_b.v2v);
    if (g_b.gps_fp) {
        fclose(g_b.gps_fp);
        g_b.gps_fp = NULL;
    }
    int rep = dtc_write_report(&g_b.dtcs, PERSONB_DTC_FILE, end);
    printf("[shutdown] person B: %s %u rows, %s %s (%zu stored, %zu cleared), V2V rx=%u (brake %u, ignored %u) tx=%u%s\n",
           PERSONB_GPS_FILE, (unsigned)g_b.gps_rows, PERSONB_DTC_FILE, rep == 0 ? "written" : "NOT written",
           g_b.dtcs.stored.count, g_b.dtcs.cleared.count, (unsigned)g_b.v2v.rx_total,
           (unsigned)g_b.v2v.rx_brake, (unsigned)g_b.v2v.rx_ignored, (unsigned)g_b.v2v.tx_total,
           g_b.v2v_enabled ? (peer_rc == 0 ? ", peer exited 0" : ", peer exit error") : ", V2V disabled");
    dtc_store_free(&g_b.dtcs);
    g_b.ready = false;
    g_b.vehicle = NULL;
}
