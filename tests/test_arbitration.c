#include "arbitration.h"
#include "testlib.h"

static arb_output_t run(arb_input_t in)
{
    arb_output_t o;
    arbitrate(&in, &o);
    return o;
}

int main(void)
{
    arb_input_t base = { .awake = true, .driver_request_kmh = 90, .speed_kmh = 60.0,
                         .v2v_cap_kmh = 20 };
    arb_output_t o;

    /* Asleep: STOPPED, target 0, whatever is requested. */
    arb_input_t in = base; in.awake = false;
    o = run(in);
    CHECK(o.state == STATE_STOPPED && o.target_kmh == 0.0 && o.source == SRC_IDLE);

    /* Driver only. */
    o = run(base);
    CHECK(o.state == STATE_CRUISE && o.target_kmh == 90.0 && o.source == SRC_DRIVER && !o.brake);
    in = base; in.driver_request_kmh = 400;
    CHECK(run(in).target_kmh == SPEED_MAX_KMH);                 /* clamped */
    in = base; in.driver_request_kmh = 0; in.speed_kmh = 0.0;
    CHECK(run(in).state == STATE_STOPPED);
    in.speed_kmh = 30.0;
    o = run(in);
    CHECK(o.state == STATE_SLOW && o.brake);                    /* driver asked for 0 while moving */

    /* 5: low battery limits to 30 and reads as SLOW. */
    in = base; in.low_battery = true;
    o = run(in);
    CHECK(o.target_kmh == 30.0 && o.state == STATE_SLOW && o.source == SRC_LOW_BATTERY && o.brake);
    in.driver_request_kmh = 25;                                 /* driver already below the limit */
    o = run(in);
    CHECK(o.target_kmh == 25.0 && o.state == STATE_CRUISE);

    /* 3: V2V caps at 20 and beats low battery in priority, limits still combine. */
    in = base; in.v2v_active = true;
    o = run(in);
    CHECK(o.target_kmh == 20.0 && o.state == STATE_SLOW && o.source == SRC_V2V);
    in.low_battery = true;
    o = run(in);
    CHECK(o.source == SRC_V2V && o.target_kmh == 20.0);
    in.v2v_cap_kmh = 50;                                        /* weaker V2V cap: low battery limit still binds */
    CHECK(run(in).target_kmh == 30.0);

    /* 2: obstacle: brake to 0 and hold; driver, V2V, low battery cannot override. */
    in = base; in.obstacle = true; in.v2v_active = true; in.low_battery = true;
    o = run(in);
    CHECK(o.state == STATE_BRAKE && o.target_kmh == 0.0 && o.source == SRC_OBSTACLE &&
          o.safety_hold && o.brake);
    in.speed_kmh = 0.3;
    o = run(in);
    CHECK(o.state == STATE_STOPPED && o.target_kmh == 0.0 && o.safety_hold);
    in.driver_request_kmh = 120;                                /* driver pushes harder: still held */
    CHECK(run(in).target_kmh == 0.0);

    /* 1: battery fault beats everything. */
    in = base; in.battery_fault = true; in.obstacle = true; in.v2v_active = true;
    in.low_battery = true; in.driver_request_kmh = 120;
    o = run(in);
    CHECK(o.source == SRC_BATTERY_FAULT && o.state == STATE_BRAKE && o.target_kmh == 0.0 && o.safety_hold);

    /* Exhaustive: for every combination of conditions, enforce the rules. */
    for (unsigned mask = 0; mask < 16; mask++) {
        for (unsigned moving = 0; moving < 2; moving++) {
            in = base;
            in.battery_fault = mask & 1u;
            in.obstacle      = mask & 2u;
            in.v2v_active    = mask & 4u;
            in.low_battery   = mask & 8u;
            in.speed_kmh     = moving ? 60.0 : 0.0;
            o = run(in);

            if (in.battery_fault || in.obstacle) {
                CHECK(o.target_kmh == 0.0 && o.safety_hold);
                CHECK(o.state == (moving ? STATE_BRAKE : STATE_STOPPED));
                CHECK(o.source == (in.battery_fault ? SRC_BATTERY_FAULT : SRC_OBSTACLE));
            } else {
                CHECK(!o.safety_hold);
                if (in.v2v_active)  { CHECK(o.target_kmh <= 20.0); CHECK(o.source == SRC_V2V); }
                if (in.low_battery) { CHECK(o.target_kmh <= 30.0); }
                if (!in.v2v_active && !in.low_battery) { CHECK(o.state == STATE_CRUISE && o.target_kmh == 90.0); }
                else { CHECK(o.state == STATE_SLOW); }
            }
            CHECK(o.target_kmh <= base.driver_request_kmh);     /* nothing exceeds the request */
        }
    }

    TEST_DONE("test_arbitration");
}
