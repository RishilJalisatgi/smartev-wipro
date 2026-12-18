/* logging.h - timestamped event log lines: "[t=015] TAG      message". */
#ifndef LOGGING_H
#define LOGGING_H

#include <stdint.h>

void ev_log(uint32_t tick, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

/* Optional observer: called with every formatted log line after it is
 * printed (used by the JSONL telemetry writer). NULL = none (default). */
typedef void (*ev_log_sink_fn)(uint32_t tick, const char *tag, const char *msg);
void ev_log_set_sink(ev_log_sink_fn sink);

#endif
