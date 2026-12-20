/* pid.h - PID controller (derivative on measurement, clamped output,
 * conditional-integration anti-windup). Output is clamped to [out_min, out_max]. */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct {
    double kp, ki, kd;
    double dt;                 /* seconds per update */
    double out_min, out_max;
    double integral;           /* accumulated Ki*error*dt, in output units */
    double prev_measurement;
    bool   has_prev;
} pid_ctrl_t;

void   pid_init(pid_ctrl_t *p, double kp, double ki, double kd, double dt,
                double out_min, double out_max);
void   pid_reset(pid_ctrl_t *p);                  /* integral = 0, forget history */
void   pid_preload(pid_ctrl_t *p, double output); /* seed integral (bumpless start) */
double pid_update(pid_ctrl_t *p, double setpoint, double measurement);

#endif
