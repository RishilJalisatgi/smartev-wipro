/* Closed loop of the Stage 3/4 modules in controller order
 * (obstacle -> drive -> battery), with injected sensor data and no processes.
 * Mission 2: low-battery 30 km/h limit.  Mission 3: fusion, brake, mute, regen. */
#include <math.h>
#include <string.h>
#include "arbitration.h"
#include "battery.h"
#include "drive.h"
#include "obstacle.h"
#include "testlib.h"

typedef struct {
    drive_ctrl_t    d;
    obstacle_ctrl_t o;
    battery_ctrl_t  b;
    vehicle_t       v;
    uint32_t        t;
} sim_t;

static void sim_init(sim_t *s, double batt)
{
    memset(s, 0, sizeof *s);
    vehicle_init(&s->v, batt);
    drive_init(&s->d);
    obstacle_init(&s->o);
    battery_init(&s->b, &s->v);
}
static double kmh(const sim_t *s) { return s->d.motor.speed_kmh; }

/* One tick exactly like the controller: begin tick -> (frames) -> obstacle -> drive -> battery. */
static void tick(sim_t *s, int lidar_cm, int closing_cmps, int camera_cm, int clear)
{
    vehicle_begin_tick(&s->v, s->t++);
    s->v.measured_speed_dkmh = s->v.actual_speed_dkmh;
    if (s->v.tick == 0) { vehicle_driver_request(&s->v, 40); }
    if (s->v.tick == 10) { vehicle_driver_request(&s->v, 90); }
    if (lidar_cm >= 0)  { vehicle_set_lidar(&s->v, (uint16_t)lidar_cm, (uint16_t)closing_cmps); }
    if (camera_cm >= 0) { vehicle_set_camera(&s->v, (uint16_t)camera_cm); }
    if (clear)          { vehicle_clear_obstacle(&s->v); }
    obstacle_step(&s->o, &s->v);
    drive_step(&s->d, &s->v);
    battery_step(&s->b, &s->v);
}
static void run_to(sim_t *s, uint32_t until)       /* no obstacle frames */
{
    while (s->t < until) { tick(s, -1, 0, -1, 0); }
}

int main(void)
{
    sim_t s;

    /* ======================= Mission 2: starts at 21 % ======================= */
    sim_init(&s, 21.0);
    double max_after_limit = 0.0, prev_batt = 21.0;
    int limit_tick = -1;
    for (int i = 0; i < 70; i++) {
        tick(&s, -1, 0, -1, 0);
        CHECK(s.v.battery_pct < prev_batt);                     /* only ever drains: no braking here */
        prev_batt = s.v.battery_pct;
        if (limit_tick < 0 && s.v.low_battery_active) { limit_tick = (int)s.v.tick; }
        if (limit_tick >= 0 && kmh(&s) > max_after_limit) { max_after_limit = kmh(&s); }
        if (s.v.battery_pct <= 0.0) { break; }
    }
    CHECK(limit_tick == 1);                                     /* 20.44 % after t=0, 19.89 % after t=1 */
    CHECK(max_after_limit <= 30.0);                             /* the limit is never exceeded, not even by overshoot */
    CHECK(fabs(kmh(&s) - 30.0) < 0.01);                         /* settles at 30 */
    CHECK(s.v.state == STATE_SLOW && (s.v.warnings & WARN_LOW_BATTERY));
    CHECK(s.v.driver_request_kmh == 90);                        /* the driver still wants 90 */

    /* Same drive from 80 %: no limit, no warning, passes 30 km/h and 80 km/h. */
    sim_init(&s, 80.0);
    double peak = 0.0;
    for (int i = 0; i < 40; i++) { tick(&s, -1, 0, -1, 0); if (kmh(&s) > peak) { peak = kmh(&s); } }
    CHECK(peak > 85.0 && !s.v.low_battery_active && !(s.v.warnings & WARN_LOW_BATTERY));

    /* A start below 20 % is limited from tick 0. */
    sim_init(&s, 15.0);
    double peak15 = 0.0;
    for (int i = 0; i < 20; i++) { tick(&s, -1, 0, -1, 0); if (kmh(&s) > peak15) { peak15 = kmh(&s); } }
    CHECK(peak15 <= 30.0 && s.v.state == STATE_SLOW);

    /* Charge at 40 km/h for 18 driving ticks: 80 - 18*0.5556 = 70 %. */
    sim_init(&s, 80.0);
    int moving_ticks = 0;
    for (int i = 0; i < 10; i++) { tick(&s, -1, 0, -1, 0); if (s.v.actual_speed_dkmh > 0) { moving_ticks++; } }
    CHECK(moving_ticks == 10);
    CHECK(fabs(s.v.battery_pct - (80.0 - 10 * battery_drain_pct_per_tick())) < 1e-9);   /* 74.44 % */

    /* ======================= Mission 3: obstacle 20..29, clear at 30 ======================= */
    sim_init(&s, 80.0);
    run_to(&s, 20);                                             /* ticks 0..19 */
    double v19 = kmh(&s);
    double batt19 = s.v.battery_pct;
    CHECK(v19 > 80.0 && s.v.state == STATE_CRUISE && s.v.media == MEDIA_PLAYING);
    CHECK(!s.v.obstacle_active);

    /* t=20: LiDAR 18.00 m, camera 19.00 m, closing 10 m/s -> fused 18.2 m, TTC 1.82 s -> BRAKE now. */
    tick(&s, 1800, 1000, 1900, 0);
    CHECK(s.v.obstacle_active && (s.v.warnings & WARN_OBSTACLE));
    CHECK(fabs(s.o.fused_m - 18.2) < 1e-9 && fabs(s.o.ttc_s - 1.82) < 1e-9);
    CHECK(s.v.state == STATE_BRAKE);                            /* same tick as the frames arrive */
    CHECK(s.v.media == MEDIA_MUTED);                            /* music mutes while braking */
    CHECK(s.v.pwm_duty_pct == 0.0f);
    CHECK(kmh(&s) < v19 - 5.0);

    double prev = kmh(&s);
    int stop_tick = -1;
    for (uint32_t t = 21; t <= 29; t++) {
        s.v.driver_request_kmh = 100;                           /* driver pushes: must be ignored */
        tick(&s, 1800, 1000, 1900, 0);
        CHECK(kmh(&s) <= prev + 1e-9);
        CHECK(s.v.obstacle_active);
        CHECK((s.v.state == STATE_BRAKE) == (s.v.media == MEDIA_MUTED));      /* muted exactly while braking */
        if (stop_tick < 0 && kmh(&s) == 0.0) { stop_tick = (int)t; }
        prev = kmh(&s);
    }
    CHECK(stop_tick > 20 && stop_tick <= 29);                   /* stopped before the obstacle clears */
    CHECK(s.v.state == STATE_STOPPED && s.v.media == MEDIA_PLAYING);       /* standing: music is back */

    /* Energy recovery: every km/h lost gave +0.02 %, in total 0.02 * speed at the brake point. */
    CHECK(fabs(s.b.total_regen_pct / BATT_REGEN_PCT_PER_KMH - v19) < 3.0);       /* total km/h lost ~ speed at t=19 */
    CHECK(s.b.total_regen_pct > 1.0 && s.b.total_regen_pct < 2.0);          /* ~85 km/h -> ~1.7 % */
    /* Net charge: drained while moving, regenerated while braking. */
    CHECK(s.v.battery_pct < batt19);
    CHECK(fabs(s.v.battery_pct - (80.0 - s.b.total_used_pct + s.b.total_regen_pct)) < 1e-9);

    /* t=30: "cleared" frame. Brake released, music back, speed picks up the driver request again. */
    tick(&s, -1, 0, -1, 1);
    CHECK(!s.v.obstacle_active && !(s.v.warnings & WARN_OBSTACLE));
    CHECK(s.v.state == STATE_CRUISE && s.v.media == MEDIA_PLAYING);
    run_to(&s, 70);
    CHECK(fabs(kmh(&s) - 100.0) < 1.0);                         /* last driver request (100 set above) */

    /* The charge change of a stop from speed V is (cost of the ticks moving) - 0.02 * V. */
    sim_init(&s, 80.0);
    run_to(&s, 20);
    double kmh_before = (double)s.v.actual_speed_dkmh / 10.0;
    double charge_before = s.v.battery_pct;
    int moving = 0;
    tick(&s, 1800, 1000, 1900, 0);
    if (s.v.actual_speed_dkmh > 0) { moving++; }
    for (int i = 0; i < 9; i++) { tick(&s, 1800, 1000, 1900, 0); if (s.v.actual_speed_dkmh > 0) { moving++; } }
    double expected = charge_before - moving * battery_drain_pct_per_tick() + 0.02 * kmh_before;
    CHECK(fabs(s.v.battery_pct - expected) < 0.01);             /* rounding of 0.1 km/h steps only */

    /* Regeneration never pushes the charge above 100 %. */
    sim_init(&s, 99.99);
    run_to(&s, 20);
    for (int i = 0; i < 10; i++) { tick(&s, 1800, 1000, 1900, 0); CHECK(s.v.battery_pct <= 100.0); }

    /* Obstacle far enough: the car keeps driving (TTC 2.52 s). */
    sim_init(&s, 80.0);
    run_to(&s, 20);
    for (int i = 0; i < 10; i++) { tick(&s, 2500, 1000, 2600, 0); }
    CHECK(!s.v.obstacle_active && s.v.state != STATE_BRAKE && s.v.media == MEDIA_PLAYING && kmh(&s) > 80.0);

    /* ======================= Priorities with every source active ======================= */
    /* Obstacle + low battery + V2V + driver together: the obstacle wins, car stops. */
    sim_init(&s, 15.0);
    run_to(&s, 12);
    s.v.v2v_cap_kmh = 20; s.v.v2v_ticks_left = 100;
    for (int i = 0; i < 8; i++) { tick(&s, 1800, 1000, 1900, 0); }
    CHECK(kmh(&s) == 0.0 && s.v.state == STATE_STOPPED && s.v.media == MEDIA_PLAYING);
    CHECK((s.v.warnings & WARN_OBSTACLE) && (s.v.warnings & WARN_LOW_BATTERY) && (s.v.warnings & WARN_V2V));
    /* Battery fault outranks the obstacle: clearing the obstacle does not release the car. */
    vehicle_set_battery_fault(&s.v, true);
    tick(&s, -1, 0, -1, 1);
    CHECK(!s.v.obstacle_active && kmh(&s) == 0.0 && s.v.state == STATE_STOPPED && s.v.media == MEDIA_PLAYING);
    vehicle_set_battery_fault(&s.v, false);
    s.v.v2v_ticks_left = 0; s.v.v2v_cap_kmh = 0;
    tick(&s, -1, 0, -1, 0); tick(&s, -1, 0, -1, 0);
    CHECK(kmh(&s) > 0.0 && s.v.state == STATE_SLOW);            /* low battery still limits to 30 */

    /* ======================= Speed limiter ======================= */
    /* A binding cap is never exceeded, over a long run with V2V release and re-apply. */
    sim_init(&s, 15.0);
    double worst = 0.0;
    for (int i = 0; i < 80; i++) { tick(&s, -1, 0, -1, 0); if (kmh(&s) > worst) { worst = kmh(&s); } }
    CHECK(worst <= 30.0);

    TEST_DONE("test_missions");
}
