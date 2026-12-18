#include "logging.h"

#include <stdarg.h>
#include <stdio.h>

void ev_log(uint32_t tick, const char *tag, const char *fmt, ...)
{
    va_list ap;
    printf("[t=%03u] %-9s ", (unsigned)tick, tag);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
}
