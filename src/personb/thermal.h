/* thermal.h - cooling fan and battery over-temperature (Person B, Mission 6).
 *
 * Inputs: CAN 0x140 coolant and 0x150 battery temperature, i16 in 0.1 degC.
 * Cooling fan with hysteresis:  ON at coolant >= 90.0 degC, OFF at <= 80.0 degC.
 * Battery over-temperature:     fault when battery > 60.0 degC (controlled stop
 *                               via vehicle_set_battery_fault), cleared at <= 60.0 degC.
 */
#ifndef THERMAL_H
#define THERMAL_H

#include <stdbool.h>
#include <stdint.h>

#define THERM_FAN_ON_DC       900   /* 0.1 degC */
#define THERM_FAN_OFF_DC      800
#define THERM_BATT_LIMIT_DC   600

#define THERM_EV_FAN_ON        (1u << 0)
#define THERM_EV_FAN_OFF       (1u << 1)
#define THERM_EV_OVERTEMP      (1u << 2)
#define THERM_EV_OVERTEMP_CLR  (1u << 3)

typedef struct {
    int16_t coolant_dc;
    int16_t battery_dc;
    bool    coolant_seen;
    bool    battery_seen;
    bool    fan_on;
    bool    overtemp;
    uint32_t fan_on_events;
    uint32_t overtemp_events;
} thermal_t;

void thermal_init(thermal_t *t);
void thermal_set_coolant(thermal_t *t, int16_t deci_c);
void thermal_set_battery(thermal_t *t, int16_t deci_c);
/* Applies the thresholds to the latest readings; returns THERM_EV_* transitions. */
unsigned thermal_update(thermal_t *t);

#endif
