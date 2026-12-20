/* scenario.h - the scripted drive (what the sensor simulator "sees").
 *
 * The defaults are the assignment's scenario. `--scenario FILE` overrides any
 * value from a text file of `key = value` lines (see scenarios/default.scn).
 * Blank lines and everything after '#' are ignored; unknown keys, bad numbers
 * and out-of-range values are errors (the run does not start).
 *
 * Covered: driver requests, obstacle (distances, closing speed, times), road
 * closure, CAN attack/flood times, coolant and battery temperature profile and
 * the OBD-II request times. The UDP V2V neighbour (Person B) keeps its own
 * timing and is not part of this file.
 */
#ifndef SCENARIO_H
#define SCENARIO_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    /* Missions 1 and 2: driver requests */
    uint32_t req1_tick;  uint16_t req1_kmh;
    uint32_t req2_tick;  uint16_t req2_kmh;
    /* Mission 3: obstacle */
    uint32_t obstacle_start_tick, obstacle_clear_tick;
    double   lidar_m, camera_m, closing_mps;
    /* Mission 4: road closure */
    uint32_t closed_tick;  uint8_t closed_row, closed_col;
    /* Mission 7: CAN attack, flood, bad checksum */
    uint32_t attack_tick, flood_tick, checksum_tick;
    uint32_t flood_frames;                 /* speed frames sent at flood_tick */
    /* Mission 6: temperatures (deg C) and OBD-II */
    uint32_t coolant_hot_tick, coolant_cool_tick;
    double   coolant_normal_c, coolant_hot_c, coolant_cool_c;
    uint32_t batt_hot_tick, batt_cool_tick;
    double   batt_normal_c, batt_hot_c, batt_cool_c;
    uint32_t obd_read_tick, obd_clear_refused_tick, obd_clear_ok_tick;
} scenario_t;

void scenario_defaults(scenario_t *s);

/* Applies one `key`/`value` pair. 0 = ok, -1 = error (message in err). */
int  scenario_set(scenario_t *s, const char *key, const char *value, char *err, size_t errlen);

/* Loads a scenario file on top of the defaults. Returns the number of values
 * set, or -1 on error (message with file:line in err). */
int  scenario_load(const char *path, scenario_t *s, char *err, size_t errlen);

#endif
