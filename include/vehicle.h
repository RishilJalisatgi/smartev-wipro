/* vehicle.h - vehicle state and the API other modules use to act on it.
 *
 * Stage 1 stores requests and raw readings; the state machine, PID, battery
 * and fusion logic that consume them arrive in later stages without changing
 * these signatures.
 *
 * PERSON B INTEGRATION API (stable):
 *   vehicle_request_v2v_slowdown()  - V2V module asks for a speed cap
 *   vehicle_set_battery_fault()     - thermal module: emergency stop / fault
 *   vehicle_get_info()              - read-only snapshot (OBD, dashboard)
 */
#ifndef VEHICLE_H
#define VEHICLE_H

#include <stdbool.h>
#include <stdint.h>
#include "warnings.h"

typedef enum {
    STATE_CRUISE = 0,
    STATE_SLOW,
    STATE_BRAKE,
    STATE_STOPPED
} vehicle_state_t;

typedef enum {
    MEDIA_OFF = 0,
    MEDIA_PLAYING,
    MEDIA_MUTED
} media_state_t;

typedef struct {
    uint16_t lidar_cm;
    uint16_t closing_cmps;
    uint16_t camera_cm;
    bool     lidar_valid;
    bool     camera_valid;
} obstacle_raw_t;

typedef struct vehicle {
    uint32_t        tick;
    vehicle_state_t state;
    uint16_t        actual_speed_dkmh;    /* plant truth, 0.1 km/h (sent to sensor sim) */
    uint16_t        measured_speed_dkmh;  /* last accepted CAN speed frame, 0.1 km/h    */
    uint16_t        driver_request_kmh;   /* last driver request                        */
    bool            driver_request_new;   /* set when a request arrived this tick       */
    float           pwm_duty_pct;         /* 0..100                                     */
    double          battery_pct;          /* 0..100                                     */
    media_state_t   media;
    uint32_t        warnings;             /* WARN_* bit flags                           */
    obstacle_raw_t  obstacle;
    bool            awake;                /* set by the first driver request            */
    bool            battery_fault;        /* from Person B thermal management           */
    bool            obstacle_active;      /* set by obstacle module (TTC < 2.0 s)       */
    bool            low_battery_active;   /* set by battery module (charge < 20 %)     */
    bool            battery_empty;        /* set by battery module (charge 0 %: stop)  */
    uint16_t        v2v_cap_kmh;          /* 0 = no cap                                 */
    uint32_t        v2v_ticks_left;
} vehicle_t;

/* Snapshot for diagnostics / dashboards. */
typedef struct {
    uint32_t        tick;
    vehicle_state_t state;
    uint16_t        speed_dkmh;
    double          battery_pct;
    media_state_t   media;
    uint32_t        warnings;
    bool            battery_fault;
} vehicle_info_t;

void vehicle_init(vehicle_t *v, double initial_battery_pct);
void vehicle_begin_tick(vehicle_t *v, uint32_t tick);   /* clears transient warnings */

void vehicle_set_measured_speed(vehicle_t *v, uint16_t dkmh);
void vehicle_driver_request(vehicle_t *v, uint16_t kmh);
void vehicle_set_lidar(vehicle_t *v, uint16_t dist_cm, uint16_t closing_cmps);
void vehicle_set_camera(vehicle_t *v, uint16_t dist_cm);
void vehicle_clear_obstacle(vehicle_t *v);

/* Person B: ask the controller to cap speed at cap_kmh for duration_ticks.
 * Lower priority than battery fault and obstacle (enforced in stage 2). */
void vehicle_request_v2v_slowdown(vehicle_t *v, uint16_t cap_kmh, uint32_t duration_ticks);
/* Person B: highest-priority request. active=true -> stop and hold. */
void vehicle_set_battery_fault(vehicle_t *v, bool active);

void vehicle_get_info(const vehicle_t *v, vehicle_info_t *out);

const char *vehicle_state_name(vehicle_state_t s);
const char *media_state_name(media_state_t m);

#endif
