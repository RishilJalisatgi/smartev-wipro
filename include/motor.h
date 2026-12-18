/* motor.h - simple drive-train plant model and PWM mapping.
 *
 *   d(speed)/dt = MOTOR_ACCEL_PER_PCT * duty - MOTOR_DRAG * speed   [km/h per s]
 * Full duty settles at 120 km/h; 40 km/h needs ~33 %, 90 km/h ~75 %.
 * Friction brakes add MOTOR_BRAKE_DECEL and never push speed below the target.
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_ACCEL_PER_PCT 0.12   /* km/h/s per % duty */
#define MOTOR_DRAG          0.10   /* 1/s */
#define MOTOR_BRAKE_DECEL   10.0   /* km/h/s */
#define MOTOR_SUBSTEPS      10

typedef struct {
    double speed_kmh;
} motor_t;

void     motor_init(motor_t *m);
/* Advances dt seconds. duty is clamped to 0..100. While braking, speed is not
 * reduced below brake_floor_kmh. Speed never goes negative. */
void     motor_step(motor_t *m, double duty_pct, bool braking, double brake_floor_kmh, double dt);
uint16_t motor_speed_dkmh(const motor_t *m);             /* 0.1 km/h, rounded */
double   motor_equilibrium_duty(double speed_kmh);       /* duty that holds speed_kmh */
double   pwm_from_output(double controller_output);      /* clamp to 0..100 % duty */

#endif
