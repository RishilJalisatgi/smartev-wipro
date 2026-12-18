/* can_security.h - CAN frame validation and flood detection.
 *
 * Per frame (in this order): length field > 8 -> REJECT_MALFORMED;
 * checksum mismatch -> REJECT_CHECKSUM; ID not in the handler table ->
 * REJECT_UNKNOWN_ID; length != table's expected length -> REJECT_LENGTH.
 * Frames that pass are counted per ID. More than `flood_limit` (5) passing
 * frames of one ID inside a tick is a flood: every frame of that ID in that
 * tick is dropped (see can_security_should_drop).
 */
#ifndef CAN_SECURITY_H
#define CAN_SECURITY_H

#include <stddef.h>
#include <stdint.h>
#include "can_frame.h"
#include "can_dispatch.h"

#define CAN_FLOOD_LIMIT 5u

typedef enum {
    CAN_ACCEPT = 0,
    CAN_REJECT_MALFORMED,
    CAN_REJECT_CHECKSUM,
    CAN_REJECT_UNKNOWN_ID,
    CAN_REJECT_LENGTH
} can_verdict_t;

typedef struct {
    uint32_t frames_seen;
    uint32_t frames_accepted;      /* passed inspection */
    uint32_t rejected_malformed;
    uint32_t rejected_checksum;
    uint32_t rejected_unknown_id;
    uint32_t rejected_length;
    uint32_t flood_events;
    uint32_t flood_frames_dropped;
} can_security_stats_t;

typedef struct {
    uint16_t id;
    uint16_t count;
} can_flood_report_t;

typedef struct {
    const can_dispatch_t *table;
    uint8_t               flood_limit;
    uint8_t               count[CAN_ID_MAX + 1u]; /* saturating per-tick counters */
    can_security_stats_t  stats;
} can_security_t;

void          can_security_init(can_security_t *s, const can_dispatch_t *table, uint8_t flood_limit);
void          can_security_begin_tick(can_security_t *s);
can_verdict_t can_security_inspect(can_security_t *s, const can_frame_t *f);

/* Fills `out` (up to `max`) with every flooded ID this tick; returns how many
 * flooded IDs exist. Counts one flood event per ID. Call once per tick,
 * after all frames were inspected. */
size_t can_security_collect_floods(can_security_t *s, can_flood_report_t *out, size_t max);

int  can_security_is_flooded(const can_security_t *s, uint16_t id);
/* True (and counted in stats) if this accepted frame must be discarded. */
int  can_security_should_drop(can_security_t *s, const can_frame_t *f);

const char *can_verdict_name(can_verdict_t v);

#endif
