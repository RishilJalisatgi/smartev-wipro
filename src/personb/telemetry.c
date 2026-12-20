/* telemetry.c - JSONL telemetry writer (see telemetry.h). */
#include "telemetry.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "arbitration.h"
#include "gps.h"
#include "logging.h"
#include "personb.h"

#define TELEM_MAX_EVENTS 64
#define TELEM_EVENT_LEN  560

static FILE         *g_fp;
static controller_t *g_c;
static char          g_events[TELEM_MAX_EVENTS][TELEM_EVENT_LEN];
static size_t        g_nevents, g_dropped;
static double        g_prev_regen, g_prev_used;

/* ---------------- JSON helpers ---------------- */

static void jstr(FILE *fp, const char *s)
{
    fputc('"', fp);
    for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
        if (*p == '"' || *p == '\\') { fputc('\\', fp); fputc(*p, fp); }
        else if (*p == '\n')         { fputs("\\n", fp); }
        else if (*p < 0x20u)         { fprintf(fp, "\\u%04x", (unsigned)*p); }
        else                         { fputc(*p, fp); }
    }
    fputc('"', fp);
}

static size_t jstr_buf(char *b, size_t cap, size_t n, const char *s)
{
    if (n + 2u >= cap) { return n; }
    b[n++] = '"';
    for (const unsigned char *p = (const unsigned char *)s; *p && n + 8u < cap; p++) {
        if (*p == '"' || *p == '\\') { b[n++] = '\\'; b[n++] = (char)*p; }
        else if (*p < 0x20u)         { n += (size_t)snprintf(b + n, cap - n, "\\u%04x", (unsigned)*p); }
        else                         { b[n++] = (char)*p; }
    }
    b[n++] = '"';
    b[n] = '\0';
    return n;
}

static const char *jb(bool b) { return b ? "true" : "false"; }

static void sink(uint32_t tick, const char *tag, const char *msg)
{
    if (g_fp == NULL) { return; }
    if (g_nevents >= TELEM_MAX_EVENTS) { g_dropped++; return; }
    char *b = g_events[g_nevents++];
    size_t n = (size_t)snprintf(b, TELEM_EVENT_LEN, "{\"t\":%u,\"tag\":", (unsigned)tick);
    n = jstr_buf(b, TELEM_EVENT_LEN, n, tag);
    n += (size_t)snprintf(b + n, TELEM_EVENT_LEN - n, ",\"msg\":");
    n = jstr_buf(b, TELEM_EVENT_LEN, n, msg);
    snprintf(b + n, TELEM_EVENT_LEN - n, "}");
}

/* ---------------- record parts ---------------- */

static void write_cells(FILE *fp, const cell_t *cells, unsigned from, unsigned len)
{
    fputc('[', fp);
    for (unsigned i = from; i < len; i++) {
        fprintf(fp, "%s[%d,%d]", i > from ? "," : "", cells[i].r, cells[i].c);
    }
    fputc(']', fp);
}

static void write_closed(FILE *fp, const nav_t *n)
{
    bool first = true;
    fputc('[', fp);
    for (int r = 0; r < GRID_N; r++) {
        for (int c = 0; c < GRID_N; c++) {
            if (n->grid[r][c] == CELL_CLOSED) {
                fprintf(fp, "%s[%d,%d]", first ? "" : ",", r, c);
                first = false;
            }
        }
    }
    fputc(']', fp);
}

static void write_dtc_list(FILE *fp, const dtc_list_t *l, bool cleared)
{
    fputc('[', fp);
    for (const dtc_node_t *d = l->head; d; d = d->next) {
        fprintf(fp, "%s{\"code\":", d == l->head ? "" : ",");
        jstr(fp, d->code);
        fprintf(fp, ",\"desc\":");
        jstr(fp, d->desc);
        fprintf(fp, ",\"first\":%u,\"last\":%u,\"count\":%u,\"active\":%s,\"status\":\"%s\"",
                (unsigned)d->first_tick, (unsigned)d->last_tick, (unsigned)d->count,
                jb(!cleared && d->active), cleared ? "cleared" : d->active ? "active" : "inactive");
        if (!cleared && !d->active) { fprintf(fp, ",\"inactive_since\":%u", (unsigned)d->inactive_tick); }
        if (cleared) { fprintf(fp, ",\"cleared_at\":%u", (unsigned)d->cleared_tick); }
        fputc('}', fp);
    }
    fputc(']', fp);
}

static void write_dtcs(FILE *fp, const personb_t *b)
{
    fprintf(fp, "{\"stored\":");
    write_dtc_list(fp, &b->dtcs.stored, false);
    fprintf(fp, ",\"cleared\":");
    write_dtc_list(fp, &b->dtcs.cleared, true);
    fputc('}', fp);
}

static void write_can(FILE *fp, const controller_t *c)
{
    const can_security_stats_t *s = &c->security.stats;
    fprintf(fp, "{\"seen\":%u,\"accepted\":%u,\"rejected_unknown_id\":%u,\"rejected_length\":%u,"
                "\"rejected_checksum\":%u,\"rejected_malformed\":%u,\"flood_events\":%u,"
                "\"flood_dropped\":%u,\"overflow_dropped\":%u}",
            s->frames_seen, s->frames_accepted, s->rejected_unknown_id, s->rejected_length,
            s->rejected_checksum, s->rejected_malformed, s->flood_events, s->flood_frames_dropped,
            c->rx_overflow_dropped);
}

static void write_warnings(FILE *fp, uint32_t w)
{
    char names[200];
    warnings_to_string(w, names, sizeof names);
    fprintf(fp, "{\"bits\":%u,\"names\":[", (unsigned)w);
    if (w != 0) {
        char *tok = names;
        bool first = true;
        for (;;) {
            char *bar = strchr(tok, '|');
            if (bar) { *bar = '\0'; }
            fprintf(fp, "%s", first ? "" : ",");
            jstr(fp, tok);
            first = false;
            if (!bar) { break; }
            tok = bar + 1;
        }
    }
    fprintf(fp, "]}");
}

static void task_telemetry(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    const vehicle_t *v = &c->vehicle;
    const personb_t *b = personb_state();
    const nav_t *n = &b->nav;
    FILE *fp = g_fp;
    if (fp == NULL) { return; }

    double regen = c->battery.total_regen_pct - g_prev_regen;
    double used = c->battery.total_used_pct - g_prev_used;
    g_prev_regen = c->battery.total_regen_pct;
    g_prev_used = c->battery.total_used_pct;

    fprintf(fp, "{\"type\":\"tick\",\"t\":%u,\"state\":\"%s\",\"source\":\"%s\",\"speed\":%.1f,"
                "\"measured_speed\":%.1f,\"target\":%.1f,\"pwm\":%.2f,\"brake\":%d,"
                "\"driver_request\":%u,\"media\":\"%s\",\"awake\":%s,",
            (unsigned)tick, vehicle_state_name(v->state), speed_source_name(c->drive.last_source),
            v->actual_speed_dkmh / 10.0, v->measured_speed_dkmh / 10.0, c->drive.last_target_kmh,
            (double)v->pwm_duty_pct, c->drive.last_brake ? 100 : 0, (unsigned)v->driver_request_kmh,
            media_state_name(v->media), jb(v->awake));
    fprintf(fp, "\"battery\":{\"soc\":%.4f,\"low\":%s,\"fault\":%s,\"regen_pct\":%.4f,\"used_pct\":%.4f,"
                "\"regen_total_pct\":%.4f},",
            v->battery_pct, jb(v->low_battery_active), jb(v->battery_fault), regen, used,
            c->battery.total_regen_pct);
    fprintf(fp, "\"thermal\":{\"coolant_c\":%.1f,\"coolant_seen\":%s,\"fan_on\":%s,\"batt_temp_c\":%.1f,"
                "\"batt_seen\":%s,\"batt_overtemp\":%s},",
            b->thermal.coolant_dc / 10.0, jb(b->thermal.coolant_seen), jb(b->thermal.fan_on),
            b->thermal.battery_dc / 10.0, jb(b->thermal.battery_seen), jb(b->thermal.overtemp));

    const obstacle_raw_t *r = &v->obstacle;
    fprintf(fp, "\"obstacle\":{\"active\":%s,\"auto_brake\":%s,", jb(v->obstacle_active),
            jb(v->obstacle_active && c->drive.last_source == SRC_OBSTACLE));
    if (r->lidar_valid) { fprintf(fp, "\"lidar_m\":%.2f,\"closing_mps\":%.2f,", r->lidar_cm / 100.0, r->closing_cmps / 100.0); }
    else                { fprintf(fp, "\"lidar_m\":null,\"closing_mps\":null,"); }
    if (r->camera_valid) { fprintf(fp, "\"camera_m\":%.2f,", r->camera_cm / 100.0); }
    else                 { fprintf(fp, "\"camera_m\":null,"); }
    if (c->obstacle.evaluated) {
        fprintf(fp, "\"fused_m\":%.3f,\"fused_var\":%.4f,", c->obstacle.fused_m, c->obstacle.fused_var_m2);
        if (c->obstacle.ttc_s < 1e8) { fprintf(fp, "\"ttc_s\":%.3f},", c->obstacle.ttc_s); }
        else                         { fprintf(fp, "\"ttc_s\":null},"); }
    } else {
        fprintf(fp, "\"fused_m\":null,\"fused_var\":null,\"ttc_s\":null},");
    }

    const v2v_t *x = &b->v2v;
    fprintf(fp, "\"v2v\":{\"enabled\":%s,\"active\":%s,\"cap_kmh\":%u,\"ticks_left\":%u,",
            jb(b->v2v_enabled), jb((v->warnings & WARN_V2V) != 0), (unsigned)v->v2v_cap_kmh,
            (unsigned)v->v2v_ticks_left);
    if (x->rx_brake) { fprintf(fp, "\"window\":[%u,%u],", (unsigned)x->window_start, (unsigned)x->window_end); }
    else             { fprintf(fp, "\"window\":null,"); }
    fprintf(fp, "\"rx\":%u,\"rx_brake\":%u,\"rx_ignored\":%u,\"tx\":%u,\"peer_rx\":%u,\"last_msg\":",
            (unsigned)x->rx_total, (unsigned)x->rx_brake, (unsigned)x->rx_ignored, (unsigned)x->tx_total,
            (unsigned)x->peer_rx);
    if (x->rx_total) {
        jstr(fp, x->last_msg);
        fprintf(fp, ",\"last_msg_t\":%u,\"last_accepted\":%s},", (unsigned)x->last_msg_tick, jb(x->last_msg_accepted));
    } else {
        fprintf(fp, "null,\"last_msg_t\":null,\"last_accepted\":null},");
    }

    fprintf(fp, "\"warnings\":");
    write_warnings(fp, v->warnings);

    fprintf(fp, ",\"nav\":{\"pos\":[%d,%d],\"goal\":[%d,%d],\"has_route\":%s,\"arrived\":%s,"
                "\"cells_moved\":%u,\"replans\":%u,\"steps_left\":%d,\"route\":",
            n->pos.r, n->pos.c, n->goal.r, n->goal.c, jb(n->has_route), jb(n->arrived),
            (unsigned)n->cells_moved, (unsigned)n->replans, nav_steps_left(n));
    if (n->has_route) { write_cells(fp, n->route, n->route_idx, n->route_len); } else { fprintf(fp, "[]"); }
    fprintf(fp, ",\"closed\":");
    write_closed(fp, n);
    fprintf(fp, "},\"can\":");
    write_can(fp, c);
    fprintf(fp, ",\"dtcs\":");
    write_dtcs(fp, b);

    if (tick % GPS_LOG_PERIOD == 0) {
        double lat, lon;
        gps_from_cell(n->pos.r, n->pos.c, &lat, &lon);
        fprintf(fp, ",\"gps\":{\"row\":%d,\"col\":%d,\"lat\":\"%.4f\",\"lon\":\"%.4f\"}", n->pos.r, n->pos.c, lat, lon);
    } else {
        fprintf(fp, ",\"gps\":null");
    }

    fprintf(fp, ",\"obd\":[");
    bool first = true;
    size_t total = b->obd_log_n, keep = total < PERSONB_OBD_LOG ? total : PERSONB_OBD_LOG;
    for (size_t i = total - keep; i < total; i++) {
        const obd_log_entry_t *e = &b->obd_log[i % PERSONB_OBD_LOG];
        if (e->tick != tick) { continue; }
        fprintf(fp, "%s{\"mode\":%u,\"pid\":%u,\"name\":", first ? "" : ",", (unsigned)e->mode, (unsigned)e->pid);
        jstr(fp, e->name);
        fprintf(fp, ",\"request\":");
        jstr(fp, e->request);
        fprintf(fp, ",\"payload\":");
        jstr(fp, e->payload);
        fprintf(fp, ",\"frames\":[");
        for (size_t k = 0; k < e->nframes; k++) {
            if (k) { fputc(',', fp); }
            jstr(fp, e->frames[k]);
        }
        fprintf(fp, "],\"decoded\":");
        jstr(fp, e->decoded);
        fputc('}', fp);
        first = false;
    }

    fprintf(fp, "],\"events\":[");
    for (size_t i = 0; i < g_nevents; i++) {
        fprintf(fp, "%s%s", i ? "," : "", g_events[i]);
    }
    fprintf(fp, "],\"events_dropped\":%u}\n", (unsigned)g_dropped);
    fflush(fp);
    g_nevents = g_dropped = 0;
}

int telemetry_start(controller_t *c, const char *path)
{
    g_fp = fopen(path, "w");
    if (g_fp == NULL) {
        return -1;
    }
    if (sched_add(&c->scheduler, "telemetry", 1, 0, task_telemetry, c) != 0) {
        fclose(g_fp);
        g_fp = NULL;
        return -1;
    }
    g_c = c;
    g_prev_regen = c->battery.total_regen_pct;
    g_prev_used = c->battery.total_used_pct;
    ev_log_set_sink(sink);

    const personb_t *b = personb_state();
    const nav_t *n = &b->nav;
    fprintf(g_fp, "{\"type\":\"start\",\"version\":2,\"last_tick\":%u,\"initial_soc\":%.2f,\"tick_ms\":%u,"
                  "\"pid\":%d,\"sensor_pid\":%d,\"peer_pid\":%d,\"v2v_enabled\":%s,",
            (unsigned)c->cfg.duration_ticks, c->cfg.initial_battery_pct, (unsigned)c->cfg.tick_delay_ms,
            (int)getpid(), (int)c->sensor.pid, (int)b->v2v.peer_pid, jb(b->v2v_enabled));
    fprintf(g_fp, "\"limits\":{\"speed_warn_kmh\":%.1f,\"speed_max_kmh\":%.1f,\"low_batt_pct\":%.1f,"
                  "\"low_batt_limit_kmh\":%.1f,\"v2v_slow_kmh\":%u,\"v2v_hold_s\":%u,\"ttc_brake_s\":%.2f,"
                  "\"fan_on_c\":%.1f,\"fan_off_c\":%.1f,\"batt_overtemp_c\":%.1f},",
            SPEED_WARN_KMH, SPEED_MAX_KMH, LOW_BATTERY_PCT, LOW_BATTERY_LIMIT_KMH, (unsigned)V2V_SLOW_KMH,
            (unsigned)V2V_HOLD_TICKS, OBS_TTC_LIMIT_S, THERM_FAN_ON_DC / 10.0, THERM_FAN_OFF_DC / 10.0,
            THERM_BATT_LIMIT_DC / 10.0);
    fprintf(g_fp, "\"grid\":[");
    for (int r = 0; r < GRID_N; r++) {
        fprintf(g_fp, "%s\"", r ? "," : "");
        for (int col = 0; col < GRID_N; col++) {
            fputc(n->grid[r][col] == CELL_BLOCKED ? '#' : n->grid[r][col] == CELL_CLOSED ? 'X' : '.', g_fp);
        }
        fputc('"', g_fp);
    }
    fprintf(g_fp, "],\"start\":[%d,%d],\"goal\":[%d,%d],\"initial_route\":", n->pos.r, n->pos.c,
            n->goal.r, n->goal.c);
    write_cells(g_fp, n->initial_route, 0, n->initial_route_len);
    fprintf(g_fp, ",\"files\":[\"%s\",\"%s\"]}\n", PERSONB_GPS_FILE, PERSONB_DTC_FILE);
    fflush(g_fp);
    return 0;
}

void telemetry_finish(controller_t *c, int run_rc)
{
    if (g_fp == NULL) {
        return;
    }
    const vehicle_t *v = &c->vehicle;
    const personb_t *b = personb_state();
    fprintf(g_fp, "{\"type\":\"end\",\"last_tick\":%u,\"completed\":%s,\"run_rc\":%d,\"state\":\"%s\","
                  "\"speed\":%.1f,\"soc\":%.4f,\"pos\":[%d,%d],\"arrived\":%s,\"cells_moved\":%u,\"can\":",
            (unsigned)v->tick, jb(run_rc == 0 && v->tick == c->cfg.duration_ticks), run_rc,
            vehicle_state_name(v->state), v->actual_speed_dkmh / 10.0, v->battery_pct, b->nav.pos.r,
            b->nav.pos.c, jb(b->nav.arrived), (unsigned)b->nav.cells_moved);
    write_can(g_fp, c);
    fprintf(g_fp, ",\"dtcs\":");
    write_dtcs(g_fp, b);
    fprintf(g_fp, ",\"gps_rows\":%u}\n", (unsigned)b->gps_rows);
    fclose(g_fp);
    g_fp = NULL;
    ev_log_set_sink(NULL);
    g_c = NULL;
}
