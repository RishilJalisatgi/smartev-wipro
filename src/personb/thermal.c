/* thermal.c - thermal management decisions (Person B). Pure logic, no I/O. */
#include "thermal.h"

#include <string.h>

void thermal_init(thermal_t *t)
{
    memset(t, 0, sizeof *t);
}

void thermal_set_coolant(thermal_t *t, int16_t deci_c)
{
    t->coolant_dc = deci_c;
    t->coolant_seen = true;
}

void thermal_set_battery(thermal_t *t, int16_t deci_c)
{
    t->battery_dc = deci_c;
    t->battery_seen = true;
}

unsigned thermal_update(thermal_t *t)
{
    unsigned ev = 0;
    if (t->coolant_seen) {
        if (!t->fan_on && t->coolant_dc >= THERM_FAN_ON_DC) {
            t->fan_on = true;
            t->fan_on_events++;
            ev |= THERM_EV_FAN_ON;
        } else if (t->fan_on && t->coolant_dc <= THERM_FAN_OFF_DC) {
            t->fan_on = false;
            ev |= THERM_EV_FAN_OFF;
        }
    }
    if (t->battery_seen) {
        bool over = t->battery_dc > THERM_BATT_LIMIT_DC;
        if (over && !t->overtemp) {
            t->overtemp_events++;
            ev |= THERM_EV_OVERTEMP;
        } else if (!over && t->overtemp) {
            ev |= THERM_EV_OVERTEMP_CLR;
        }
        t->overtemp = over;
    }
    return ev;
}
