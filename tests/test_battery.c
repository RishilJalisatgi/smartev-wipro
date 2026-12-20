/* Unit tests of the battery module: coulomb counting, regeneration, low-battery flag. */
#include <math.h>
#include "arbitration.h"
#include "battery.h"
#include "testlib.h"

static int near(double a, double b, double eps) { return fabs(a - b) <= eps; }

static void run_tick(battery_ctrl_t *b, vehicle_t *v, uint16_t speed_dkmh)
{
    v->tick++;
    /* Slowing down = braking (state BRAKE), which is when regeneration applies. */
    v->state = (speed_dkmh < v->actual_speed_dkmh) ? STATE_BRAKE : STATE_CRUISE;
    v->actual_speed_dkmh = speed_dkmh;
    battery_step(b, v);
}

int main(void)
{
    battery_ctrl_t b;
    vehicle_t v;

    /* --- constants: 50 Ah, 100 A, 10 s per tick ----------------------------- */
    /* 100 A * 10 s = 1000 C = 0.27778 Ah = 0.5556 % of 50 Ah */
    CHECK(near(battery_drain_pct_per_tick(), 100.0 * 10.0 / 3600.0 / 50.0 * 100.0, 1e-12));
    CHECK(near(battery_drain_pct_per_tick(), 0.555555556, 1e-8));
    CHECK(near(battery_regen_pct(1.0), 0.02, 1e-12));
    CHECK(near(battery_regen_pct(50.0), 1.0, 1e-12));
    CHECK(battery_regen_pct(0.0) == 0.0 && battery_regen_pct(-5.0) == 0.0);

    /* --- low-battery threshold is strictly below 20 % ------------------------ */
    CHECK(!battery_is_low(20.0) && !battery_is_low(20.001) && !battery_is_low(80.0));
    CHECK(battery_is_low(19.999) && battery_is_low(0.0));

    /* --- standing still draws nothing ---------------------------------------- */
    vehicle_init(&v, 80.0);
    battery_init(&b, &v);
    CHECK(!v.low_battery_active);
    for (int i = 0; i < 10; i++) { run_tick(&b, &v, 0); }
    CHECK(v.battery_pct == 80.0 && !v.low_battery_active);

    /* --- driving: 80 % - n * 0.5556 %, exactly like the assignment ------------ */
    for (int i = 0; i < 18; i++) { run_tick(&b, &v, 400); }          /* 40 km/h constant */
    CHECK(near(v.battery_pct, 80.0 - 18 * 0.5555555556, 1e-9));      /* 70.0 % */
    CHECK(near(v.battery_pct, 70.0, 1e-9));
    CHECK(near(b.total_used_pct, 10.0, 1e-9) && b.total_regen_pct == 0.0);
    CHECK(!v.low_battery_active);
    /* Accelerating also draws (moving), but never regenerates. */
    double before = v.battery_pct;
    run_tick(&b, &v, 900);
    CHECK(near(before - v.battery_pct, 0.5555555556, 1e-9));

    /* --- regeneration: +0.02 % per km/h lost, in addition to the drive draw --- */
    vehicle_init(&v, 50.0);
    battery_init(&b, &v);
    run_tick(&b, &v, 900);                                           /* 0 -> 90 km/h  */
    double c0 = v.battery_pct;
    run_tick(&b, &v, 400);                                           /* 90 -> 40: lost 50 km/h */
    CHECK(near(v.battery_pct - c0, -0.5555555556 + 50.0 * 0.02, 1e-9));
    CHECK(near(b.total_regen_pct, 1.0, 1e-9));
    c0 = v.battery_pct;
    run_tick(&b, &v, 0);                                             /* 40 -> 0: lost 40, stopped: no drain */
    CHECK(near(v.battery_pct - c0, 40.0 * 0.02, 1e-9));

    /* Regeneration only while braking: a slowdown in state SLOW (V2V, low battery) gives nothing. */
    vehicle_init(&v, 50.0);
    battery_init(&b, &v);
    run_tick(&b, &v, 900);
    c0 = v.battery_pct;
    v.tick++; v.state = STATE_SLOW; v.actual_speed_dkmh = 400;     /* 90 -> 40 km/h, not braking */
    battery_step(&b, &v);
    CHECK(near(v.battery_pct - c0, -0.5555555556, 1e-9) && b.total_regen_pct == 0.0);
    run_tick(&b, &v, 0);                                             /* leave a clean state for the next block */

    /* Regeneration is measured against the previous tick's speed only. */
    c0 = v.battery_pct;
    run_tick(&b, &v, 0);
    CHECK(v.battery_pct == c0);

    /* --- cap at 100 % ----------------------------------------------------------- */
    vehicle_init(&v, 99.9);
    battery_init(&b, &v);
    run_tick(&b, &v, 1000);
    run_tick(&b, &v, 0);                                             /* lost 100 km/h = +2 % */
    CHECK(v.battery_pct == 100.0);
    CHECK(near(b.total_regen_pct, 100.0 - (99.9 - 0.5555555556), 1e-9));  /* only what fit */
    vehicle_init(&v, 100.0);
    battery_init(&b, &v);
    run_tick(&b, &v, 1200);
    run_tick(&b, &v, 0);
    CHECK(v.battery_pct <= 100.0);
    vehicle_init(&v, 250.0);                                         /* out-of-range start is clamped */
    battery_init(&b, &v);
    CHECK(v.battery_pct == 100.0);

    /* --- floor at 0 % ------------------------------------------------------------ */
    vehicle_init(&v, 0.3);
    battery_init(&b, &v);
    run_tick(&b, &v, 300);
    CHECK(v.battery_pct == 0.0 && v.low_battery_active);
    run_tick(&b, &v, 300);
    CHECK(v.battery_pct == 0.0);
    CHECK(near(b.total_used_pct, 0.3, 1e-9));                        /* only what existed */

    /* --- Mission 2 low-battery flag ---------------------------------------------- */
    /* Start at 21 %: after tick 0 -> 20.44 % (not low), after tick 1 -> 19.89 % (low). */
    vehicle_init(&v, 21.0);
    battery_init(&b, &v);
    CHECK(!v.low_battery_active);
    run_tick(&b, &v, 115);
    CHECK(near(v.battery_pct, 20.4444444, 1e-6) && !v.low_battery_active);
    run_tick(&b, &v, 238);
    CHECK(near(v.battery_pct, 19.8888889, 1e-6) && v.low_battery_active);

    /* Starting below 20 % is limited from the very first tick (init sets the flag). */
    vehicle_init(&v, 19.0);
    battery_init(&b, &v);
    CHECK(v.low_battery_active);
    /* Exactly 20.0 is not low; one driving tick later it is. */
    vehicle_init(&v, 20.0);
    battery_init(&b, &v);
    CHECK(!v.low_battery_active);
    run_tick(&b, &v, 100);
    CHECK(v.low_battery_active);

    /* Regeneration can lift the charge back to 20 % or more: the flag follows the charge. */
    vehicle_init(&v, 19.9);
    battery_init(&b, &v);
    CHECK(v.low_battery_active);
    run_tick(&b, &v, 600);
    run_tick(&b, &v, 0);                                             /* +60 km/h * 0.02 = +1.2 % */
    CHECK(near(v.battery_pct, 19.9 - 0.5555555556 + 1.2, 1e-9) && !v.low_battery_active);

    /* The flag feeds arbitration: low battery gives a 30 km/h target. */
    arb_input_t in = { .awake = true, .driver_request_kmh = 90, .low_battery = true, .speed_kmh = 10.0 };
    arb_output_t out;
    arbitrate(&in, &out);
    CHECK(out.target_kmh == 30.0 && out.state == STATE_SLOW && out.limited);

    /* --- empty battery: 0 % stops the car (battery_empty) and holds it ------------- */
    vehicle_init(&v, 1.0);
    battery_init(&b, &v);
    CHECK(!v.battery_empty);
    run_tick(&b, &v, 300);                                           /* 1.0 - 0.5556 = 0.44 % */
    CHECK(!v.battery_empty && v.battery_pct > 0.4 && v.battery_pct < 0.5);
    run_tick(&b, &v, 300);                                           /* drains to exactly 0 */
    CHECK(v.battery_pct == 0.0 && v.battery_empty);
    /* Braking to a stop regenerates a little, but the stop is held until >= 5 %. */
    for (int i = 0; i < 4; i++) { run_tick(&b, &v, (uint16_t)(300 - 75 * (i + 1))); }
    CHECK(v.battery_pct > 0.0 && v.battery_pct < BATT_EMPTY_CLEAR_PCT && v.battery_empty);
    for (int i = 0; i < 5; i++) { run_tick(&b, &v, 0); }
    CHECK(v.battery_empty);                                          /* standing: nothing changes */
    /* Start at 0 %: empty from the first tick; start at 100 %: never empty. */
    vehicle_init(&v, 0.0);
    battery_init(&b, &v);
    CHECK(v.battery_empty && v.low_battery_active);
    vehicle_init(&v, 100.0);
    battery_init(&b, &v);
    CHECK(!v.battery_empty);
    /* Recovery above the clear threshold releases the hold (hysteresis, no flapping). */
    vehicle_init(&v, 0.0);
    battery_init(&b, &v);
    v.battery_pct = 4.9;  v.state = STATE_CRUISE; v.tick++;
    battery_step(&b, &v);
    CHECK(v.battery_empty);                                          /* 4.9 < 5.0: still held */
    v.battery_pct = 5.0;  v.tick++;
    battery_step(&b, &v);
    CHECK(!v.battery_empty);
    /* The flag feeds arbitration: stop and hold, driver cannot override, ranks below a fault. */
    arb_input_t ein = { .awake = true, .driver_request_kmh = 90, .battery_empty = true, .speed_kmh = 50.0 };
    arb_output_t eout;
    arbitrate(&ein, &eout);
    CHECK(eout.target_kmh == 0.0 && eout.state == STATE_BRAKE && eout.safety_hold && eout.source == SRC_BATTERY_EMPTY);
    ein.speed_kmh = 0.0;
    arbitrate(&ein, &eout);
    CHECK(eout.state == STATE_STOPPED && eout.target_kmh == 0.0);
    ein.battery_fault = true;
    arbitrate(&ein, &eout);
    CHECK(eout.source == SRC_BATTERY_FAULT);

    TEST_DONE("test_battery");
}
