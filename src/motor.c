#include "motor.h"

#include <math.h>

static double clamp(double x, double lo, double hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void motor_init(motor_t *m)
{
    m->speed_kmh = 0.0;
}

void motor_step(motor_t *m, double duty_pct, bool braking, double brake_floor_kmh, double dt)
{
    double duty = clamp(duty_pct, 0.0, 100.0);
    double h = dt / MOTOR_SUBSTEPS;
    for (int i = 0; i < MOTOR_SUBSTEPS; i++) {
        double accel = MOTOR_ACCEL_PER_PCT * duty - MOTOR_DRAG * m->speed_kmh;
        if (braking) {
            accel -= MOTOR_BRAKE_DECEL;
        }
        double next = m->speed_kmh + accel * h;
        if (braking && next < brake_floor_kmh && m->speed_kmh >= brake_floor_kmh) {
            next = brake_floor_kmh;
        }
        m->speed_kmh = next < 0.0 ? 0.0 : next;
    }
}

uint16_t motor_speed_dkmh(const motor_t *m)
{
    double d = clamp(m->speed_kmh * 10.0, 0.0, 65535.0);
    return (uint16_t)lround(d);
}

double motor_equilibrium_duty(double speed_kmh)
{
    return clamp(MOTOR_DRAG * speed_kmh / MOTOR_ACCEL_PER_PCT, 0.0, 100.0);
}

double pwm_from_output(double controller_output)
{
    return clamp(controller_output, 0.0, 100.0);
}
