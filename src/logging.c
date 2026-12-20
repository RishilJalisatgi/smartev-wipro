#include "logging.h"

#include <stdarg.h>
#include <stdio.h>

#define RECENT_LINES 16
#define RECENT_LEN   160

static ev_log_sink_fn g_sink;
static int            g_quiet;
static char           g_recent[RECENT_LINES][RECENT_LEN];
static size_t         g_recent_total;     /* lines ever stored */

void ev_log_set_quiet(int quiet) { g_quiet = quiet; }

size_t ev_log_recent_count(void)
{
    return g_recent_total < RECENT_LINES ? g_recent_total : RECENT_LINES;
}

const char *ev_log_recent(size_t index)
{
    size_t have = ev_log_recent_count();
    if (index >= have) { return ""; }
    size_t oldest = g_recent_total - have;
    return g_recent[(oldest + index) % RECENT_LINES];
}

void ev_log_set_sink(ev_log_sink_fn sink)
{
    g_sink = sink;
}

void ev_log(uint32_t tick, const char *tag, const char *fmt, ...)
{
    char msg[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
    snprintf(g_recent[g_recent_total % RECENT_LINES], RECENT_LEN, "[t=%03u] %-9.12s %.100s",
             (unsigned)tick, tag, msg);
    g_recent_total++;
    if (!g_quiet) {
        printf("[t=%03u] %-9s %s\n", (unsigned)tick, tag, msg);
    }
    if (g_sink) {
        g_sink(tick, tag, msg);
    }
}
