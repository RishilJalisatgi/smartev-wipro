/* arbitration.h - vehicle state machine and safety-priority arbitration.
 *
 * Priority (highest first): battery fault (incl. empty battery), obstacle,
 * V2V warning, low battery, driver request. A higher-priority condition decides the state;
 * speed limits from every active condition are applied together (the lowest
 * limit wins), so a lower-priority request can never raise a higher-priority limit.
 *
 * Pure function: no I/O, no globals - exhaustively unit-testable.
 */
#ifndef ARBITRATION_H
#define ARBITRATION_H

#include <stdbool.h>
#include <stdint.h>
#include "vehicle.h"

#define SPEED_MAX_KMH         120.0  /* driver requests are clamped to this */
#define SPEED_WARN_KMH        80.0   /* warning strictly above this */
#define LOW_BATTERY_LIMIT_KMH 30.0
#define LOW_BATTERY_PCT       20.0   /* limit applies strictly below this */
#define STOPPED_SPEED_KMH     0.5    /* at or below = standing */
#define BRAKE_BAND_KMH        1.0    /* use friction brakes if speed exceeds target by more */

typedef enum {
    SRC_IDLE = 0,       /* car asleep */
    SRC_DRIVER,
    SRC_LOW_BATTERY,
    SRC_V2V,
    SRC_OBSTACLE,
    SRC_BATTERY_FAULT,
    SRC_BATTERY_EMPTY   /* charge 0 %: ranks with the battery fault, below a thermal fault */
} speed_source_t;

typedef struct {
    bool     awake;
    uint16_t driver_request_kmh;
    bool     battery_fault;
    bool     obstacle;
    bool     v2v_active;
    uint16_t v2v_cap_kmh;
    bool     low_battery;
    bool     battery_empty;      /* charge 0 %: stop and hold */
    double   speed_kmh;          /* current true speed */
} arb_input_t;

typedef struct {
    double          target_kmh;
    vehicle_state_t state;
    speed_source_t  source;      /* highest-priority active condition */
    bool            safety_hold; /* battery fault, empty battery or obstacle: car held at 0 */
    bool            brake;       /* friction brakes needed to reach target */
    bool            limited;     /* a V2V / low-battery cap is binding (target < driver request) */
} arb_output_t;

void arbitrate(const arb_input_t *in, arb_output_t *out);
const char *speed_source_name(speed_source_t s);

#endif
