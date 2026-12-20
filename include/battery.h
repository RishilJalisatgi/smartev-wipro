/* battery.h - state of charge by coulomb counting, low-battery flag and
 * regenerative recovery (Missions 2 and 3).
 *
 * Coulomb counting: capacity 50 Ah, 100 A while driving, every control tick is
 * counted as 10 s of battery time (the assignment's rule). One driving tick
 * therefore uses 100 A * 10 s = 1000 C = 0.2778 Ah = 0.5556 % of the pack.
 *
 * "Driving" = the car is moving (speed > 0 at the end of the tick).
 * Regeneration: +0.02 % charge for every km/h of speed lost in a tick while the
 * car is braking (state BRAKE), capped at 100 %. Speed lost is measured on the
 * actual (plant) speed.
 * Empty battery: when the pack reaches 0 % the car is stopped and held
 * (vehicle.battery_empty); it is released only if the charge rises to
 * BATT_EMPTY_CLEAR_PCT again.
 * Low battery: charge strictly below 20 % sets vehicle.low_battery_active, which
 * arbitration turns into a 30 km/h limit.
 */
#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>
#include <stdint.h>
#include "vehicle.h"

#define BATT_CAPACITY_AH        50.0
#define BATT_DRIVE_CURRENT_A    100.0
#define BATT_TICK_SECONDS       10.0     /* each tick counts as 10 s of battery time */
#define BATT_REGEN_PCT_PER_KMH  0.02
#define BATT_FULL_PCT           100.0
#define BATT_EMPTY_CLEAR_PCT    5.0      /* empty-stop is released at or above this */

typedef struct {
    uint16_t prev_speed_dkmh;    /* actual speed at the end of the previous tick */
    bool     low_reported;       /* last low-battery state that was logged        */
    bool     empty_reported;     /* last empty-battery state that was logged      */
    double   total_used_pct;     /* statistics for the summary / tests            */
    double   total_regen_pct;
} battery_ctrl_t;

/* Sets vehicle.low_battery_active from the initial charge, so a run that
 * starts below 20 % is limited from the very first tick. */
void   battery_init(battery_ctrl_t *b, vehicle_t *v);
/* One tick, called after the drive step (uses v->actual_speed_dkmh). */
void   battery_step(battery_ctrl_t *b, vehicle_t *v);

/* Pure helpers (unit-tested). */
double battery_drain_pct_per_tick(void);              /* 0.5556 */
double battery_regen_pct(double speed_lost_kmh);      /* 0.02 * lost, 0 if lost <= 0 */
bool   battery_is_low(double pct);                    /* pct < 20 */

#endif
