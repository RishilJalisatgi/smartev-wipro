#include <math.h>
#include "motor.h"
#include "pid.h"
#include "testlib.h"

static int near(double a, double b, double tol) { return fabs(a - b) <= tol; }

int main(void)
{
    pid_ctrl_t p;

    /* P only. */
    pid_init(&p, 2.0, 0.0, 0.0, 1.0, 0.0, 100.0);
    CHECK(near(pid_update(&p, 10.0, 4.0), 12.0, 1e-9));
    CHECK(near(pid_update(&p, 4.0, 10.0), 0.0, 1e-9));          /* negative output clamps to 0 */
    pid_init(&p, 100.0, 0.0, 0.0, 1.0, 0.0, 100.0);
    CHECK(near(pid_update(&p, 50.0, 0.0), 100.0, 1e-9));        /* upper clamp */

    /* I only: integrates error * dt. */
    pid_init(&p, 0.0, 1.0, 0.0, 1.0, 0.0, 100.0);
    CHECK(near(pid_update(&p, 10.0, 0.0), 10.0, 1e-9));
    CHECK(near(pid_update(&p, 10.0, 0.0), 20.0, 1e-9));
    pid_reset(&p);
    CHECK(near(pid_update(&p, 10.0, 0.0), 10.0, 1e-9));

    /* Anti-windup: saturated for a long time, integral must not run away. */
    pid_init(&p, 0.0, 10.0, 0.0, 1.0, 0.0, 100.0);
    for (int i = 0; i < 100; i++) { pid_update(&p, 1000.0, 0.0); }
    CHECK(p.integral <= 100.0);
    CHECK(near(pid_update(&p, 0.0, 1000.0), 0.0, 1e-9));        /* releases immediately */

    /* D acts on the measurement (no kick on setpoint change). */
    pid_init(&p, 0.0, 0.0, 2.0, 1.0, -100.0, 100.0);
    pid_update(&p, 0.0, 0.0);
    CHECK(near(pid_update(&p, 50.0, 0.0), 0.0, 1e-9));          /* setpoint jump: no output */
    CHECK(near(pid_update(&p, 50.0, 3.0), -6.0, 1e-9));         /* measurement rising: -kd*3 */

    /* Preload (bumpless transfer). */
    pid_init(&p, 0.0, 1.0, 0.0, 1.0, 0.0, 100.0);
    pid_preload(&p, 33.0);
    CHECK(near(pid_update(&p, 0.0, 0.0), 33.0, 1e-9));
    pid_preload(&p, 500.0);
    CHECK(p.integral == 100.0);

    /* PWM mapping. */
    CHECK(pwm_from_output(-5) == 0.0 && pwm_from_output(42.5) == 42.5 && pwm_from_output(130) == 100.0);

    /* Motor plant. */
    motor_t m;
    motor_init(&m);
    motor_step(&m, 0, false, 0, 1.0);
    CHECK(m.speed_kmh == 0.0);                                  /* no duty, no motion */
    for (int i = 0; i < 200; i++) { motor_step(&m, 100.0, false, 0, 1.0); }
    CHECK(near(m.speed_kmh, 120.0, 0.5));                       /* top speed */
    CHECK(near(motor_equilibrium_duty(90.0), 75.0, 1e-9));
    CHECK(near(motor_equilibrium_duty(40.0), 100.0 / 3.0, 1e-9));
    motor_init(&m);
    m.speed_kmh = 90.0;
    motor_step(&m, 75.0, false, 0, 1.0);
    CHECK(near(m.speed_kmh, 90.0, 1e-6));                       /* equilibrium holds */
    m.speed_kmh = 90.0;
    motor_step(&m, 0.0, true, 20.0, 1.0);
    CHECK(m.speed_kmh < 90.0 - 8.0 && m.speed_kmh > 20.0);      /* friction brakes ~10 km/h/s + drag */
    for (int i = 0; i < 20; i++) { motor_step(&m, 0.0, true, 20.0, 1.0); }
    CHECK(near(m.speed_kmh, 20.0, 1e-9));                       /* never below the floor */
    m.speed_kmh = 5.0;
    motor_step(&m, 0.0, true, 0.0, 1.0);
    CHECK(m.speed_kmh == 0.0);                                  /* never negative */
    m.speed_kmh = 12.34;
    CHECK(motor_speed_dkmh(&m) == 123);

    TEST_DONE("test_pid");
}
