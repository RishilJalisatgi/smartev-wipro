/* Unit tests of the obstacle module: inverse-variance fusion, TTC, brake decision. */
#include <math.h>
#include "obstacle.h"
#include "testlib.h"

static int near(double a, double b, double eps) { return fabs(a - b) <= eps; }

/* Feed one tick of sensor data the way the CAN handlers do. */
static void feed(vehicle_t *v, obstacle_ctrl_t *o, int lidar_cm, int closing_cmps, int camera_cm)
{
    v->tick++;
    vehicle_begin_tick(v, v->tick);
    if (lidar_cm >= 0)  { vehicle_set_lidar(v, (uint16_t)lidar_cm, (uint16_t)closing_cmps); }
    if (camera_cm >= 0) { vehicle_set_camera(v, (uint16_t)camera_cm); }
    obstacle_step(o, v);
}
static void idle(vehicle_t *v, obstacle_ctrl_t *o)   /* a tick with no sensor frames */
{
    v->tick++;
    vehicle_begin_tick(v, v->tick);
    obstacle_step(o, v);
}

int main(void)
{
    vehicle_t v;
    obstacle_ctrl_t o;
    double var;

    /* --- fusion maths --------------------------------------------------------- */
    /* Assignment: 18.0 m (var 0.04) and 19.0 m (var 0.16) -> 18.2 m, var 0.032. */
    double d = obstacle_fuse(18.0, 0.04, 19.0, 0.16, &var);
    CHECK(near(d, 18.2, 1e-9));
    CHECK(near(var, 0.032, 1e-9));
    CHECK(var < 0.04);                                     /* fusing never gets worse than the best sensor */
    CHECK(near(obstacle_fuse(10.0, 0.1, 20.0, 0.1, NULL), 15.0, 1e-9));   /* equal variance = mean */
    CHECK(near(obstacle_fuse(7.0, 0.04, 7.0, 0.16, NULL), 7.0, 1e-9));    /* agreeing sensors */
    d = obstacle_fuse(18.0, 0.04, 19.0, 0.16, NULL);
    CHECK(d > 18.0 && d < 19.0 && fabs(d - 18.0) < fabs(d - 19.0));       /* closer to the better sensor */
    CHECK(near(obstacle_fuse(18.0, 0.04, 19.0, 0.16, NULL), obstacle_fuse(19.0, 0.16, 18.0, 0.04, NULL), 1e-12));

    /* --- TTC ------------------------------------------------------------------- */
    CHECK(near(obstacle_ttc_s(18.2, 10.0), 1.82, 1e-9));
    CHECK(obstacle_ttc_s(18.2, 0.0) > 1e6);                /* not closing -> never */
    CHECK(obstacle_ttc_s(18.2, -3.0) > 1e6);               /* opening up   -> never */

    /* --- Mission 3 decision ------------------------------------------------------ */
    vehicle_init(&v, 80.0);
    obstacle_init(&o);
    feed(&v, &o, 1800, 1000, 1900);
    CHECK(v.obstacle_active);
    CHECK(near(o.fused_m, 18.2, 1e-9) && near(o.fused_var_m2, 0.032, 1e-9));
    CHECK(near(o.closing_mps, 10.0, 1e-9) && near(o.ttc_s, 1.82, 1e-9) && o.ttc_s < OBS_TTC_LIMIT_S);
    for (int i = 0; i < 9; i++) { feed(&v, &o, 1800, 1000, 1900); CHECK(v.obstacle_active); }
    /* The explicit "cleared" frame (0x122) wipes the readings; the next evaluation releases the brake. */
    vehicle_clear_obstacle(&v);
    idle(&v, &o);
    CHECK(!v.obstacle_active && !o.evaluated);

    /* --- threshold: strictly below 2.0 s ------------------------------------------ */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, 2000, 1000, 2000);                        /* 20.00 m at 10 m/s = exactly 2.0 s */
    CHECK(near(o.ttc_s, 2.0, 1e-12) && !v.obstacle_active);
    feed(&v, &o, 1999, 1000, 1999);                        /* 19.99 m -> 1.999 s */
    CHECK(v.obstacle_active);
    feed(&v, &o, 2000, 1000, 2000);                        /* back to 2.0 s with fresh data -> release */
    CHECK(!v.obstacle_active);

    /* Surprise-round style changes: the examiner changes one number. */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, 2500, 1000, 2600);                        /* farther: 2.52 s -> no brake */
    CHECK(!v.obstacle_active);
    feed(&v, &o, 1800, 800, 1900);                         /* slower closing 8 m/s: 18.2/8 = 2.275 s */
    CHECK(!v.obstacle_active && near(o.ttc_s, 2.275, 1e-9));
    feed(&v, &o, 1800, 990, 1900);                         /* 9.9 m/s: 1.838 s */
    CHECK(v.obstacle_active);
    feed(&v, &o, 1000, 1000, 1000);                        /* 10 m: 1.0 s */
    CHECK(v.obstacle_active && near(o.ttc_s, 1.0, 1e-9));

    /* Both sensors matter: the fused value, not LiDAR alone, decides near the limit. */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, 1990, 1000, 2100);                        /* lidar alone 1.99 s (<2); fused 20.02 m -> 2.002 s */
    CHECK(near(o.fused_m, (19.9 / 0.04 + 21.0 / 0.16) / (1 / 0.04 + 1 / 0.16), 1e-9));
    CHECK(o.fused_m > 20.0 && !v.obstacle_active);

    /* Not closing (closing speed 0): no brake however near. */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, 300, 0, 300);
    CHECK(!v.obstacle_active);

    /* --- single-sensor operation --------------------------------------------------- */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, 1800, 1000, -1);                          /* lidar only: 18 m / 10 = 1.8 s */
    CHECK(v.obstacle_active && near(o.fused_m, 18.0, 1e-9) && near(o.fused_var_m2, 0.04, 1e-9));
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, -1, 0, 500);                              /* camera only has no closing speed */
    CHECK(!v.obstacle_active && near(o.fused_m, 5.0, 1e-9) && near(o.fused_var_m2, 0.16, 1e-9));

    /* --- fail-safe: no new frames and no "cleared" -> hold the last decision ---------- */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, 1800, 1000, 1900);
    CHECK(v.obstacle_active);
    for (int i = 0; i < 20; i++) { idle(&v, &o); CHECK(v.obstacle_active); }
    /* ... and a hold in the safe direction also persists (no phantom braking). */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    feed(&v, &o, 5000, 1000, 5000);
    for (int i = 0; i < 5; i++) { idle(&v, &o); CHECK(!v.obstacle_active); }

    /* Idle car, no sensors: nothing happens. */
    vehicle_init(&v, 80.0); obstacle_init(&o);
    for (int i = 0; i < 5; i++) { idle(&v, &o); CHECK(!v.obstacle_active && !o.evaluated); }

    TEST_DONE("test_obstacle");
}
