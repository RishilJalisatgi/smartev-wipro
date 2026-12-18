#include <string.h>
#include "vehicle.h"
#include "warnings.h"
#include "testlib.h"

int main(void)
{
    vehicle_t v;
    vehicle_init(&v, 21.0);
    CHECK(v.battery_pct == 21.0 && v.state == STATE_STOPPED && v.media == MEDIA_OFF);

    /* Transient CAN warnings clear every tick; persistent ones do not. */
    v.warnings = WARN_CAN_FLOOD | WARN_CAN_UNKNOWN_ID | WARN_LOW_BATTERY | WARN_OBSTACLE;
    vehicle_begin_tick(&v, 7);
    CHECK(v.tick == 7);
    CHECK(v.warnings == (WARN_LOW_BATTERY | WARN_OBSTACLE));

    /* Warning flag bits are distinct. */
    uint32_t all = WARN_OVERSPEED | WARN_LOW_BATTERY | WARN_OBSTACLE | WARN_V2V | WARN_BATTERY_FAULT |
                   WARN_CAN_UNKNOWN_ID | WARN_CAN_BAD_LENGTH | WARN_CAN_FLOOD | WARN_CAN_BAD_CHECKSUM;
    int bits = 0;
    for (int i = 0; i < 32; i++) { bits += (all >> i) & 1u; }
    CHECK(bits == 9);

    char buf[128];
    warnings_to_string(WARN_NONE, buf, sizeof buf);
    CHECK(strcmp(buf, "NONE") == 0);
    warnings_to_string(WARN_OVERSPEED | WARN_CAN_FLOOD, buf, sizeof buf);
    CHECK(strcmp(buf, "OVERSPEED|CAN_FLOOD") == 0);
    warnings_to_string(all, buf, 8);                 /* truncation is safe */
    CHECK(strlen(buf) < 8);

    /* Requests and raw readings. */
    vehicle_driver_request(&v, 40);
    CHECK(v.driver_request_kmh == 40 && v.driver_request_new);
    vehicle_begin_tick(&v, 8);
    CHECK(!v.driver_request_new && v.driver_request_kmh == 40);
    vehicle_set_lidar(&v, 1800, 1000);
    vehicle_set_camera(&v, 1900);
    CHECK(v.obstacle.lidar_valid && v.obstacle.camera_valid && v.obstacle.lidar_cm == 1800);
    vehicle_clear_obstacle(&v);
    CHECK(!v.obstacle.lidar_valid && !v.obstacle.camera_valid);

    /* Person B API. */
    vehicle_request_v2v_slowdown(&v, 20, 5);
    CHECK(v.v2v_cap_kmh == 20 && v.v2v_ticks_left == 5 && (v.warnings & WARN_V2V));
    vehicle_set_battery_fault(&v, true);
    CHECK(v.battery_fault && (v.warnings & WARN_BATTERY_FAULT));
    vehicle_info_t info;
    vehicle_get_info(&v, &info);
    CHECK(info.battery_fault && (info.warnings & WARN_BATTERY_FAULT) && info.tick == 8);
    vehicle_set_battery_fault(&v, false);
    CHECK(!v.battery_fault && !(v.warnings & WARN_BATTERY_FAULT) && (v.warnings & WARN_V2V));

    CHECK(strcmp(vehicle_state_name(STATE_BRAKE), "BRAKE") == 0);
    CHECK(strcmp(media_state_name(MEDIA_MUTED), "MUTED") == 0);

    TEST_DONE("test_vehicle");
}
