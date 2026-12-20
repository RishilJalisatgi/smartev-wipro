#include "can_security.h"

#include <string.h>

void can_security_init(can_security_t *s, const can_dispatch_t *table, uint8_t flood_limit)
{
    memset(s, 0, sizeof *s);
    s->table       = table;
    s->flood_limit = flood_limit;
}

void can_security_begin_tick(can_security_t *s)
{
    memset(s->count, 0, sizeof s->count);
}

can_verdict_t can_security_inspect(can_security_t *s, const can_frame_t *f)
{
    s->stats.frames_seen++;

    if (f->len > CAN_MAX_DATA) {
        s->stats.rejected_malformed++;
        return CAN_REJECT_MALFORMED;
    }
    if (f->checksum != can_frame_compute_checksum(f)) {
        s->stats.rejected_checksum++;
        return CAN_REJECT_CHECKSUM;
    }
    const can_handler_entry_t *e = can_dispatch_lookup(s->table, f->id);
    if (e == NULL) {
        s->stats.rejected_unknown_id++;
        return CAN_REJECT_UNKNOWN_ID;
    }
    if (f->len != e->expected_len) {
        s->stats.rejected_length++;
        return CAN_REJECT_LENGTH;
    }

    /* e != NULL implies f->id <= CAN_ID_MAX (enforced at registration). */
    if (s->count[f->id] < UINT8_MAX) {
        s->count[f->id]++;
    }
    s->stats.frames_accepted++;
    return CAN_ACCEPT;
}

int can_security_is_flooded(const can_security_t *s, uint16_t id)
{
    return id <= CAN_ID_MAX && s->count[id] > s->flood_limit;
}

size_t can_security_collect_floods(can_security_t *s, can_flood_report_t *out, size_t max)
{
    size_t found = 0;
    for (uint16_t id = 0; id <= CAN_ID_MAX; id++) {
        if (s->count[id] > s->flood_limit) {
            if (found < max) {
                out[found].id    = id;
                out[found].count = s->count[id];
            }
            found++;
            s->stats.flood_events++;
        }
    }
    return found;
}

int can_security_should_drop(can_security_t *s, const can_frame_t *f)
{
    if (can_security_is_flooded(s, f->id)) {
        s->stats.flood_frames_dropped++;
        return 1;
    }
    return 0;
}

const char *can_verdict_name(can_verdict_t v)
{
    switch (v) {
    case CAN_ACCEPT:            return "ACCEPT";
    case CAN_REJECT_MALFORMED:  return "BAD_DLC";
    case CAN_REJECT_CHECKSUM:   return "BAD_CHECKSUM";
    case CAN_REJECT_UNKNOWN_ID: return "UNKNOWN_ID";
    case CAN_REJECT_LENGTH:     return "BAD_LENGTH";
    }
    return "?";
}
