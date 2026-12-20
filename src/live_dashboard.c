#include "live_dashboard.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "logging.h"

#define BAR_WIDTH     30
#define SPEED_SCALE   120.0   /* km/h at a full speed bar */
#define EVENTS_SHOWN  8

/* Appends formatted text; never writes past size (always NUL-terminated). */
static size_t put(char *buf, size_t size, size_t n, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));

static size_t put(char *buf, size_t size, size_t n, const char *fmt, ...)
{
    if (n + 1 >= size) { return n; }
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(buf + n, size - n, fmt, ap);
    va_end(ap);
    if (w < 0) { return n; }
    return ((size_t)w >= size - n) ? size - 1 : n + (size_t)w;
}

static void bar(char *out, double value, double full)
{
    int filled = (full > 0.0) ? (int)(value / full * BAR_WIDTH + 0.5) : 0;
    if (filled < 0) { filled = 0; }
    if (filled > BAR_WIDTH) { filled = BAR_WIDTH; }
    for (int i = 0; i < BAR_WIDTH; i++) { out[i] = i < filled ? '#' : '-'; }
    out[BAR_WIDTH] = '\0';
}

size_t live_dashboard_format(const vehicle_t *v, double target_kmh, const char *source,
                             uint32_t last_tick, char *buf, size_t size)
{
    char b[BAR_WIDTH + 1], warn[160];
    size_t n = 0;
    if (size == 0) { return 0; }
    buf[0] = '\0';
    warnings_to_string(v->warnings, warn, sizeof warn);

    n = put(buf, size, n, " SmartEV live dashboard             t = %3u / %u s\n", (unsigned)v->tick, (unsigned)last_tick);
    n = put(buf, size, n, " ----------------------------------------------------------\n");
    bar(b, v->actual_speed_dkmh / 10.0, SPEED_SCALE);
    n = put(buf, size, n, " Speed    [%s] %5.1f km/h (target %.0f)\n", b, v->actual_speed_dkmh / 10.0, target_kmh);
    bar(b, (double)v->pwm_duty_pct, 100.0);
    n = put(buf, size, n, " PWM duty [%s] %5.1f %%\n", b, (double)v->pwm_duty_pct);
    bar(b, v->battery_pct, 100.0);
    n = put(buf, size, n, " Battery  [%s] %5.2f %%\n", b, v->battery_pct);
    n = put(buf, size, n, " State    %-8s  (source: %s)\n", vehicle_state_name(v->state), source);
    n = put(buf, size, n, " Media    %s\n", media_state_name(v->media));
    n = put(buf, size, n, " Warnings %s\n", warn);
    n = put(buf, size, n, " ----------------------------------------------------------\n");
    n = put(buf, size, n, " Recent events\n");
    size_t have = ev_log_recent_count();
    size_t first = have > EVENTS_SHOWN ? have - EVENTS_SHOWN : 0;
    for (size_t i = first; i < have; i++) {
        n = put(buf, size, n, "  %s\n", ev_log_recent(i));
    }
    return n;
}

void live_dashboard_draw(const vehicle_t *v, double target_kmh, const char *source,
                         uint32_t last_tick)
{
    char panel[2048];
    live_dashboard_format(v, target_kmh, source, last_tick, panel, sizeof panel);
    fputs("\033[H", stdout);                         /* cursor home */
    for (char *line = panel, *nl; *line; line = nl + 1) {
        nl = strchr(line, '\n');
        if (!nl) { fputs(line, stdout); break; }
        fwrite(line, 1, (size_t)(nl - line), stdout);
        fputs("\033[K\n", stdout);                   /* clear rest of line */
    }
    fputs("\033[J", stdout);                         /* clear below */
    fflush(stdout);
}
