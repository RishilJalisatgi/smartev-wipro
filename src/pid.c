#include "pid.h"

static double clamp(double x, double lo, double hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void pid_init(pid_ctrl_t *p, double kp, double ki, double kd, double dt,
              double out_min, double out_max)
{
    p->kp = kp; p->ki = ki; p->kd = kd; p->dt = dt;
    p->out_min = out_min; p->out_max = out_max;
    pid_reset(p);
}

void pid_reset(pid_ctrl_t *p)
{
    p->integral = 0.0;
    p->prev_measurement = 0.0;
    p->has_prev = false;
}

void pid_preload(pid_ctrl_t *p, double output)
{
    p->integral = clamp(output, p->out_min, p->out_max);
}

double pid_update(pid_ctrl_t *p, double setpoint, double measurement)
{
    double error = setpoint - measurement;
    double deriv = p->has_prev ? -(measurement - p->prev_measurement) / p->dt : 0.0;
    p->prev_measurement = measurement;
    p->has_prev = true;

    double candidate_i = p->integral + p->ki * error * p->dt;
    double unclamped = p->kp * error + candidate_i + p->kd * deriv;
    double out = clamp(unclamped, p->out_min, p->out_max);

    /* Anti-windup: integrate unless saturated further in the error's direction. */
    if (unclamped == out || (unclamped > p->out_max && error < 0.0) ||
        (unclamped < p->out_min && error > 0.0)) {
        p->integral = clamp(candidate_i, p->out_min, p->out_max);
    }
    return out;
}
