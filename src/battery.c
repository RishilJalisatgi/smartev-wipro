#include "battery.h"

#include "arbitration.h"
#include "logging.h"

double battery_drain_pct_per_tick(void)
{
    double coulombs = BATT_DRIVE_CURRENT_A * BATT_TICK_SECONDS;   /* A * s */
    double ah = coulombs / 3600.0;
    return ah / BATT_CAPACITY_AH * 100.0;
}

double battery_regen_pct(double speed_lost_kmh)
{
    return speed_lost_kmh > 0.0 ? speed_lost_kmh * BATT_REGEN_PCT_PER_KMH : 0.0;
}

bool battery_is_low(double pct)
{
    return pct < LOW_BATTERY_PCT;
}

void battery_init(battery_ctrl_t *b, vehicle_t *v)
{
    b->prev_speed_dkmh = 0;
    b->low_reported    = false;
    b->empty_reported  = false;
    b->total_used_pct  = 0.0;
    b->total_regen_pct = 0.0;
    if (v->battery_pct < 0.0)             { v->battery_pct = 0.0; }
    if (v->battery_pct > BATT_FULL_PCT)   { v->battery_pct = BATT_FULL_PCT; }
    v->low_battery_active = battery_is_low(v->battery_pct);
    v->battery_empty      = v->battery_pct <= 0.0;
}

void battery_step(battery_ctrl_t *b, vehicle_t *v)
{
    uint16_t cur  = v->actual_speed_dkmh;
    uint16_t prev = b->prev_speed_dkmh;

    double used  = (cur > 0) ? battery_drain_pct_per_tick() : 0.0;
    double lost  = (prev > cur) ? (double)(prev - cur) / 10.0 : 0.0;
    /* Regenerative recovery happens only while braking (state BRAKE). */
    double regen = (v->state == STATE_BRAKE) ? battery_regen_pct(lost) : 0.0;

    double before    = v->battery_pct;
    double afterdrv  = before - used;
    if (afterdrv < 0.0) { afterdrv = 0.0; used = before; }
    double room      = BATT_FULL_PCT - afterdrv;               /* regen is capped at 100 % */
    double gained    = regen < room ? regen : room;
    if (gained < 0.0) { gained = 0.0; }
    double after     = afterdrv + gained;
    v->battery_pct   = after;

    b->total_used_pct  += used;
    b->total_regen_pct += gained;
    b->prev_speed_dkmh = cur;

    if (lost >= 1.0 && gained > 0.0) {
        ev_log(v->tick, "REGEN", "speed lost %.1f km/h: +%.3f%% charge (%.3f%% -> %.3f%%)",
               lost, gained, before, after);
    }

    /* Empty pack: stop and hold; released only after the charge recovers. */
    bool empty = v->battery_empty ? (after < BATT_EMPTY_CLEAR_PCT) : (after <= 0.0);
    v->battery_empty = empty;
    if (empty != b->empty_reported) {
        if (empty) {
            ev_log(v->tick, "WARNING", "BATTERY EMPTY: charge %.2f%%, vehicle stopped and held", after);
        } else {
            ev_log(v->tick, "WARNING", "battery empty cleared: charge %.2f%% >= %.0f%%",
                   after, BATT_EMPTY_CLEAR_PCT);
        }
        b->empty_reported = empty;
    }
    bool low = battery_is_low(after);
    v->low_battery_active = low;
    if (low != b->low_reported) {
        if (low) {
            ev_log(v->tick, "WARNING", "LOW BATTERY: charge %.2f%% < %.0f%%, speed limited to %.0f km/h",
                   after, LOW_BATTERY_PCT, LOW_BATTERY_LIMIT_KMH);
        } else {
            ev_log(v->tick, "WARNING", "low battery cleared: charge %.2f%% >= %.0f%%",
                   after, LOW_BATTERY_PCT);
        }
        b->low_reported = low;
    }
}
