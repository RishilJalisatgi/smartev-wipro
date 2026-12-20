/* logging.h - timestamped event log lines: "[t=015] TAG      message". */
#ifndef LOGGING_H
#define LOGGING_H

#include <stddef.h>
#include <stdint.h>

void ev_log(uint32_t tick, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

/* Optional observer: called with every formatted log line after it is
 * printed (used by the JSONL telemetry writer). NULL = none (default). */
typedef void (*ev_log_sink_fn)(uint32_t tick, const char *tag, const char *msg);
void ev_log_set_sink(ev_log_sink_fn sink);

/* Quiet mode: lines are stored (see below) but not printed. Used by --live. */
void ev_log_set_quiet(int quiet);

/* The most recent formatted lines ("[t=015] TAG      message"), oldest first. */
size_t      ev_log_recent_count(void);
const char *ev_log_recent(size_t index);

#endif
