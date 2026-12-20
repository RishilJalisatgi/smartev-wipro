/* warnings.h - warning bit flags (mandatory construct: bit flags). */
#ifndef WARNINGS_H
#define WARNINGS_H

#include <stddef.h>
#include <stdint.h>

#define WARN_NONE              0u
#define WARN_OVERSPEED         (1u << 0)  /* speed above 80 km/h              */
#define WARN_LOW_BATTERY       (1u << 1)  /* charge below 20 %                */
#define WARN_OBSTACLE          (1u << 2)  /* TTC below 2.0 s                  */
#define WARN_V2V               (1u << 3)  /* V2V slowdown active (Person B)   */
#define WARN_BATTERY_FAULT     (1u << 4)  /* battery fault / emergency stop   */
#define WARN_BATTERY_EMPTY     (1u << 5)  /* charge 0 %: car stopped          */
#define WARN_CAN_UNKNOWN_ID    (1u << 8)  /* transient: cleared every tick    */
#define WARN_CAN_BAD_LENGTH    (1u << 9)
#define WARN_CAN_FLOOD         (1u << 10)
#define WARN_CAN_BAD_CHECKSUM  (1u << 11)

/* Flags that only describe what happened during the current tick. */
#define WARN_TRANSIENT_MASK (WARN_CAN_UNKNOWN_ID | WARN_CAN_BAD_LENGTH | \
                             WARN_CAN_FLOOD | WARN_CAN_BAD_CHECKSUM)

/* Writes "NONE" or "A|B|C" into buf (always NUL-terminated). */
void warnings_to_string(uint32_t flags, char *buf, size_t size);

#endif
