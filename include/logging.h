/* logging.h - timestamped event log lines: "[t=015] TAG      message". */
#ifndef LOGGING_H
#define LOGGING_H

#include <stdint.h>

void ev_log(uint32_t tick, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

#endif
