/* Closed-loop tests of drive_step (arbitration + PID + motor + media + warnings)
 * with injected inputs - no processes, no Person B. */
#include <math.h>
#include <string.h>
#include "arbitration.h"
#include "drive.h"
#include "testlib.h"

typedef struct { drive_ctrl_t d; vehicle_t v; uint32_t t; } sim_t;

static void sim_init(sim_t *s, double batt)
{
    drive_init(&s->d);
    vehicle_init(&s->v, batt);
    s->t = 0;
}
/* One tick, feeding back last tick's true speed like the CAN speed frame does. */
static void tick(sim_t *s)
{
    vehicle_begin_tick(&s->v, s->t++);
    s->v.measured_speed_dkmh = s->v.actual_speed_dkmh;
    drive_step(&s->d, &s->v);
}
static void ticks(sim_t *s, int n) { while (n-- > 0) { tick(s); } }
static double kmh(const sim_t *s) { return s->d.motor.speed_kmh; }

int main(void)
{
    sim_t s;

    /* Asleep until a driver request arrives. */
    sim_init(&s, 80.0);
    ticks(&s, 3);
    CHECK(s.v.state == STATE_STOPPED && s.v.media == MEDIA_OFF && kmh(&s) == 0.0 && !s.v.awake);

    /* Mission 1: 40 km/h request wakes the car, CRUISE, music on, settles. */
    vehicle_begin_tick(&s.v, s.t++);
    vehicle_driver_request(&s.v, 40);
    s.v.measured_speed_dkmh = 0;
    drive_step(&s.d, &s.v);
    CHECK(s.v.awake && s.v.state == STATE_CRUISE && s.v.media == MEDIA_PLAYING);
    ticks(&s, 12);
    CHECK(fabs(kmh(&s) - 40.0) < 1.0);
    CHECK(s.v.pwm_duty_pct >= 0.0f && s.v.pwm_duty_pct <= 100.0f);
    CHECK(!(s.v.warnings & WARN_OVERSPEED));

    /* Mission 2: 90 km/h request. Overspeed warning above 80, none at or below. */
    vehicle_driver_request(&s.v, 90);
    int warned_at_or_below_80 = 0, max_over = 0;
    double peak = 0;
    for (int i = 0; i < 45; i++) {
        tick(&s);
        if (kmh(&s) <= 80.0 && (s.v.warnings & WARN_OVERSPEED)) { warned_at_or_below_80 = 1; }
        if (kmh(&s) > 80.0 && !(s.v.warnings & WARN_OVERSPEED)) { max_over = 1; }
        if (kmh(&s) > peak) { peak = kmh(&s); }
        CHECK(s.v.pwm_duty_pct >= 0.0f && s.v.pwm_duty_pct <= 100.0f);
    }
    CHECK(!warned_at_or_below_80 && !max_over);
    CHECK(fabs(kmh(&s) - 90.0) < 0.5 && peak < 91.0);          /* settles, negligible overshoot */
    CHECK(s.v.state == STATE_CRUISE && (s.v.warnings & WARN_OVERSPEED));
    CHECK(fabs(s.v.pwm_duty_pct - 75.0) < 1.0);

    /* Back to 60: brakes, overspeed clears once at or below 80. */
    vehicle_driver_request(&s.v, 60);
    ticks(&s, 25);
    CHECK(fabs(kmh(&s) - 60.0) < 1.0 && !(s.v.warnings & WARN_OVERSPEED) && s.v.state == STATE_CRUISE);

    /* V2V: cap 20 km/h for 5 ticks, then back to the driver request. Never exceeds 20 once settled. */
    sim_init(&s, 80.0);
    vehicle_driver_request(&s.v, 90);
    ticks(&s, 40);
    vehicle_begin_tick(&s.v, s.t++);
    vehicle_request_v2v_slowdown(&s.v, 20, 5);
    s.v.measured_speed_dkmh = s.v.actual_speed_dkmh;
    drive_step(&s.d, &s.v);
    CHECK(s.v.state == STATE_SLOW && (s.v.warnings & WARN_V2V) && s.v.media == MEDIA_PLAYING);
    int slow_ticks = 1;
    while (s.v.state == STATE_SLOW && slow_ticks < 20) { tick(&s); slow_ticks++; }
    CHECK(slow_ticks == 6);                                     /* 5 ticks active, then CRUISE on tick 6 */
    CHECK(!(s.v.warnings & WARN_V2V) && s.v.v2v_cap_kmh == 0 && s.v.state == STATE_CRUISE);
    CHECK(kmh(&s) < 60.0 && kmh(&s) > 15.0);                    /* slowed, braked hard, now recovering */
    ticks(&s, 40);
    CHECK(fabs(kmh(&s) - 90.0) < 1.0);                          /* recovered */

    /* Obstacle (injected flag): BRAKE -> STOPPED, music muted; driver cannot override; clear -> resume. */
    sim_init(&s, 80.0);
    vehicle_driver_request(&s.v, 90);
    ticks(&s, 40);
    s.v.obstacle_active = true;
    tick(&s);
    CHECK(s.v.state == STATE_BRAKE && s.v.media == MEDIA_MUTED && (s.v.warnings & WARN_OBSTACLE));
    double prev = kmh(&s);
    int stopped_after = 0;
    for (int i = 0; i < 15; i++) {
        vehicle_driver_request(&s.v, 100);                      /* driver keeps pushing */
        tick(&s);
        CHECK(kmh(&s) <= prev + 1e-9);                          /* monotone slowdown, no override */
        CHECK(s.v.pwm_duty_pct == 0.0f);
        CHECK((s.v.state == STATE_BRAKE) == (s.v.media == MEDIA_MUTED));   /* muted exactly while braking */
        prev = kmh(&s);
        if (s.v.state == STATE_STOPPED && !stopped_after) { stopped_after = i + 2; }
    }
    CHECK(stopped_after > 0 && stopped_after <= 12);            /* 90 km/h stops in ~10 s */
    CHECK(kmh(&s) == 0.0 && s.v.state == STATE_STOPPED && s.v.media == MEDIA_PLAYING);   /* standing: music is back */
    s.v.obstacle_active = false;                                /* obstacle clears */
    tick(&s);
    CHECK(s.v.state == STATE_CRUISE && s.v.media == MEDIA_PLAYING && !(s.v.warnings & WARN_OBSTACLE));
    ticks(&s, 40);
    CHECK(fabs(kmh(&s) - 100.0) < 1.0);                         /* last driver request honoured */

    /* Battery fault: stop and hold even though everything else asks to drive. */
    sim_init(&s, 80.0);
    vehicle_driver_request(&s.v, 60);
    ticks(&s, 20);
    vehicle_set_battery_fault(&s.v, true);
    ticks(&s, 12);
    CHECK(kmh(&s) == 0.0 && s.v.state == STATE_STOPPED && s.v.media == MEDIA_PLAYING);
    vehicle_request_v2v_slowdown(&s.v, 20, 5);
    vehicle_driver_request(&s.v, 90);
    ticks(&s, 3);
    CHECK(kmh(&s) == 0.0);
    vehicle_set_battery_fault(&s.v, false);
    ticks(&s, 2);
    CHECK(kmh(&s) > 0.0);                                       /* resumes after fault cleared */

    /* Low battery: 30 km/h limit, SLOW, applied together with the driver request. */
    sim_init(&s, 80.0);
    vehicle_driver_request(&s.v, 90);
    s.v.low_battery_active = true;
    ticks(&s, 40);
    CHECK(fabs(kmh(&s) - 30.0) < 1.0 && s.v.state == STATE_SLOW && (s.v.warnings & WARN_LOW_BATTERY));
    CHECK(kmh(&s) <= 30.5);

    /* Priority: obstacle outranks V2V and low battery at the same time. */
    s.v.v2v_cap_kmh = 20; s.v.v2v_ticks_left = 50; s.v.obstacle_active = true;
    ticks(&s, 6);
    CHECK(kmh(&s) == 0.0 && s.v.state == STATE_STOPPED);

    TEST_DONE("test_drive");
}
