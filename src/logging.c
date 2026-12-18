#include "logging.h"

#include <stdarg.h>
#include <stdio.h>

static ev_log_sink_fn g_sink;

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
    printf("[t=%03u] %-9s %s\n", (unsigned)tick, tag, msg);
    if (g_sink) {
        g_sink(tick, tag, msg);
    }
}
