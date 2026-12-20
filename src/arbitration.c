#include "arbitration.h"

static double min2(double a, double b) { return a < b ? a : b; }

void arbitrate(const arb_input_t *in, arb_output_t *out)
{
    double requested = in->driver_request_kmh;
    if (requested > SPEED_MAX_KMH) {
        requested = SPEED_MAX_KMH;
    }
    bool standing = in->speed_kmh <= STOPPED_SPEED_KMH;

    /* Highest-priority active condition names the source. */
    if (!in->awake)              { out->source = SRC_IDLE; }
    else if (in->battery_fault)  { out->source = SRC_BATTERY_FAULT; }
    else if (in->battery_empty)  { out->source = SRC_BATTERY_EMPTY; }
    else if (in->obstacle)       { out->source = SRC_OBSTACLE; }
    else if (in->v2v_active)     { out->source = SRC_V2V; }
    else if (in->low_battery)    { out->source = SRC_LOW_BATTERY; }
    else                         { out->source = SRC_DRIVER; }

    out->safety_hold = in->awake && (in->battery_fault || in->battery_empty || in->obstacle);

    if (!in->awake) {
        out->target_kmh = 0.0;
        out->state = STATE_STOPPED;
    } else if (out->safety_hold) {
        out->target_kmh = 0.0;                         /* nothing the driver asks can override */
        out->state = standing ? STATE_STOPPED : STATE_BRAKE;
    } else {
        double target = requested;
        if (in->v2v_active)  { target = min2(target, in->v2v_cap_kmh); }
        if (in->low_battery) { target = min2(target, LOW_BATTERY_LIMIT_KMH); }
        out->target_kmh = target;
        if (target <= 0.0) {
            out->state = standing ? STATE_STOPPED : STATE_SLOW;
        } else if (target < requested) {
            out->state = STATE_SLOW;                   /* a restriction is binding */
        } else {
            out->state = STATE_CRUISE;
        }
    }
    out->brake = in->speed_kmh > out->target_kmh + BRAKE_BAND_KMH;
    out->limited = in->awake && !out->safety_hold && out->target_kmh < requested;
}

const char *speed_source_name(speed_source_t s)
{
    switch (s) {
    case SRC_IDLE:          return "idle";
    case SRC_DRIVER:        return "driver";
    case SRC_LOW_BATTERY:   return "low-battery";
    case SRC_V2V:           return "v2v";
    case SRC_OBSTACLE:      return "obstacle";
    case SRC_BATTERY_FAULT: return "battery-fault";
    case SRC_BATTERY_EMPTY: return "battery-empty";
    }
    return "?";
}
