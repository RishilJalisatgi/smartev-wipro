/* drive.h - one control step per tick: arbitration -> PID -> PWM -> motor,
 * plus wake-up, media and warning flags. Owns PID and motor state. */
#ifndef DRIVE_H
#define DRIVE_H

#include <stdbool.h>
#include "arbitration.h"
#include "motor.h"
#include "pid.h"
#include "vehicle.h"

#define DRIVE_PID_KP 4.0
#define DRIVE_PID_KI 1.0
#define DRIVE_PID_KD 0.5
#define DRIVE_DT_S   1.0   /* one tick = 1 s of vehicle time */

typedef struct {
    pid_ctrl_t      pid;
    motor_t         motor;
    vehicle_state_t prev_state;
    bool            was_braking;
    bool            prev_overspeed;
    /* Last arbitration result (read-only, for diagnostics / telemetry). */
    double          last_target_kmh;
    speed_source_t  last_source;
    bool            last_brake;
} drive_ctrl_t;

void drive_init(drive_ctrl_t *d);
/* Runs one tick. Uses v->measured_speed_dkmh (from CAN) as the PID feedback and
 * updates v->state, pwm_duty_pct, actual_speed_dkmh, media and warnings. */
void drive_step(drive_ctrl_t *d, vehicle_t *v);

#endif
