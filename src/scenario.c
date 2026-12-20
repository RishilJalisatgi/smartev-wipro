#include "scenario.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void scenario_defaults(scenario_t *s)
{
    memset(s, 0, sizeof *s);
    s->req1_tick = 0;   s->req1_kmh = 40;
    s->req2_tick = 10;  s->req2_kmh = 90;
    s->obstacle_start_tick = 20;  s->obstacle_clear_tick = 30;
    s->lidar_m = 18.0;  s->camera_m = 19.0;  s->closing_mps = 10.0;
    s->closed_tick = 25;  s->closed_row = 4;  s->closed_col = 7;
    s->attack_tick = 15;  s->flood_tick = 16;  s->checksum_tick = 17;
    s->flood_frames = 8;
    s->coolant_hot_tick = 45;  s->coolant_cool_tick = 50;
    s->coolant_normal_c = 70.0;  s->coolant_hot_c = 95.0;  s->coolant_cool_c = 78.0;
    s->batt_hot_tick = 55;  s->batt_cool_tick = 65;
    s->batt_normal_c = 35.0;  s->batt_hot_c = 65.0;  s->batt_cool_c = 40.0;
    s->obd_read_tick = 60;  s->obd_clear_refused_tick = 61;  s->obd_clear_ok_tick = 65;
}

static int fail(char *err, size_t n, const char *fmt, const char *a, const char *b)
{
    if (err && n) { snprintf(err, n, fmt, a, b); }
    return -1;
}

static int num(const char *v, double lo, double hi, double *out)
{
    char *end;
    errno = 0;
    double d = strtod(v, &end);
    if (errno || end == v || *end != '\0' || d < lo || d > hi) { return -1; }
    *out = d;
    return 0;
}

static int whole(const char *v, double lo, double hi, double *out)
{
    if (num(v, lo, hi, out) != 0) { return -1; }
    return (*out == (double)(long)*out) ? 0 : -1;
}

int scenario_set(scenario_t *s, const char *key, const char *value, char *err, size_t errlen)
{
    static const struct {
        const char *name; int kind;      /* 0 tick, 1 km/h, 2 metres, 3 m/s, 4 row/col, 5 deg C, 6 count */
        size_t off; size_t size;
    } tbl[] = {
#define F(n, k, m, sz) { n, k, offsetof(scenario_t, m), sz }
        F("driver_request_1_tick",   0, req1_tick, 4), F("driver_request_1_kmh", 1, req1_kmh, 2),
        F("driver_request_2_tick",   0, req2_tick, 4), F("driver_request_2_kmh", 1, req2_kmh, 2),
        F("obstacle_start_tick",     0, obstacle_start_tick, 4),
        F("obstacle_clear_tick",     0, obstacle_clear_tick, 4),
        F("lidar_m",                 2, lidar_m, 8), F("camera_m", 2, camera_m, 8),
        F("closing_mps",             3, closing_mps, 8),
        F("road_closed_tick",        0, closed_tick, 4),
        F("road_closed_row",         4, closed_row, 1), F("road_closed_col", 4, closed_col, 1),
        F("attack_tick",             0, attack_tick, 4), F("flood_tick", 0, flood_tick, 4),
        F("bad_checksum_tick",       0, checksum_tick, 4),
        F("flood_frames",            6, flood_frames, 4),
        F("coolant_hot_tick",        0, coolant_hot_tick, 4), F("coolant_cool_tick", 0, coolant_cool_tick, 4),
        F("coolant_normal_c",        5, coolant_normal_c, 8), F("coolant_hot_c", 5, coolant_hot_c, 8),
        F("coolant_cool_c",          5, coolant_cool_c, 8),
        F("battery_hot_tick",        0, batt_hot_tick, 4), F("battery_cool_tick", 0, batt_cool_tick, 4),
        F("battery_normal_c",        5, batt_normal_c, 8), F("battery_hot_c", 5, batt_hot_c, 8),
        F("battery_cool_c",          5, batt_cool_c, 8),
        F("obd_read_tick",           0, obd_read_tick, 4),
        F("obd_clear_refused_tick",  0, obd_clear_refused_tick, 4),
        F("obd_clear_ok_tick",       0, obd_clear_ok_tick, 4),
#undef F
    };
    for (size_t i = 0; i < sizeof tbl / sizeof tbl[0]; i++) {
        if (strcmp(key, tbl[i].name) != 0) { continue; }
        double d;
        char *p = (char *)s + tbl[i].off;
        int bad;
        switch (tbl[i].kind) {
        case 0: bad = whole(value, 0, 65535, &d); if (!bad) { *(uint32_t *)(void *)p = (uint32_t)d; } break;
        case 1: bad = whole(value, 0, 120, &d);   if (!bad) { *(uint16_t *)(void *)p = (uint16_t)d; } break;
        case 2: bad = num(value, 0.1, 600.0, &d); if (!bad) { *(double *)(void *)p = d; } break;
        case 3: bad = num(value, 0.0, 100.0, &d); if (!bad) { *(double *)(void *)p = d; } break;
        case 4: bad = whole(value, 0, 7, &d);     if (!bad) { *(uint8_t *)p = (uint8_t)d; } break;
        case 5: bad = num(value, -40.0, 200.0, &d); if (!bad) { *(double *)(void *)p = d; } break;
        default: bad = whole(value, 1, 20, &d);   if (!bad) { *(uint32_t *)(void *)p = (uint32_t)d; } break;
        }
        if (bad) { return fail(err, errlen, "bad value '%s' for %s", value, key); }
        return 0;
    }
    return fail(err, errlen, "unknown key '%s'%s", key, "");
}

static char *trim(char *s)
{
    while (*s == ' ' || *s == '\t') { s++; }
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t' || s[n - 1] == '\n' || s[n - 1] == '\r')) { s[--n] = '\0'; }
    return s;
}

int scenario_load(const char *path, scenario_t *s, char *err, size_t errlen)
{
    FILE *fp = fopen(path, "r");
    if (!fp) {
        if (err && errlen) { snprintf(err, errlen, "cannot open %s: %s", path, strerror(errno)); }
        return -1;
    }
    scenario_defaults(s);
    char line[256], msg[160];
    int lineno = 0, count = 0;
    while (fgets(line, sizeof line, fp)) {
        lineno++;
        if (!strchr(line, '\n') && !feof(fp)) {
            if (err && errlen) { snprintf(err, errlen, "%s:%d: line too long", path, lineno); }
            fclose(fp);
            return -1;
        }
        char *hash = strchr(line, '#');
        if (hash) { *hash = '\0'; }
        char *l = trim(line);
        if (*l == '\0') { continue; }
        char *eq = strchr(l, '=');
        if (!eq) {
            if (err && errlen) { snprintf(err, errlen, "%s:%d: expected key = value", path, lineno); }
            fclose(fp);
            return -1;
        }
        *eq = '\0';
        char *key = trim(l), *val = trim(eq + 1);
        if (scenario_set(s, key, val, msg, sizeof msg) != 0) {
            if (err && errlen) { snprintf(err, errlen, "%s:%d: %s", path, lineno, msg); }
            fclose(fp);
            return -1;
        }
        count++;
    }
    fclose(fp);
    if (s->obstacle_clear_tick <= s->obstacle_start_tick) {
        if (err && errlen) { snprintf(err, errlen, "%s: obstacle_clear_tick must be after obstacle_start_tick", path); }
        return -1;
    }
    return count;
}
