#include "warnings.h"

#include <stdio.h>
#include <string.h>

void warnings_to_string(uint32_t flags, char *buf, size_t size)
{
    static const struct { uint32_t bit; const char *name; } names[] = {
        { WARN_OVERSPEED,        "OVERSPEED" },
        { WARN_LOW_BATTERY,      "LOW_BATTERY" },
        { WARN_OBSTACLE,         "OBSTACLE" },
        { WARN_V2V,              "V2V" },
        { WARN_BATTERY_FAULT,    "BATTERY_FAULT" },
        { WARN_BATTERY_EMPTY,    "BATTERY_EMPTY" },
        { WARN_CAN_UNKNOWN_ID,   "CAN_UNKNOWN_ID" },
        { WARN_CAN_BAD_LENGTH,   "CAN_BAD_LENGTH" },
        { WARN_CAN_FLOOD,        "CAN_FLOOD" },
        { WARN_CAN_BAD_CHECKSUM, "CAN_BAD_CHECKSUM" },
    };
    if (size == 0) {
        return;
    }
    buf[0] = '\0';
    size_t used = 0;
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) {
        if (flags & names[i].bit) {
            int n = snprintf(buf + used, size - used, "%s%s", used ? "|" : "", names[i].name);
            if (n < 0 || (size_t)n >= size - used) {
                return;             /* truncated, still NUL-terminated */
            }
            used += (size_t)n;
        }
    }
    if (used == 0) {
        snprintf(buf, size, "NONE");
    }
}
