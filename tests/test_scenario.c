/* Unit tests of the scenario file (--scenario): defaults, parser, errors, and
 * that the sensor script follows a custom scenario. */
#include <stdio.h>
#include <string.h>
#include "can_ids.h"
#include "scenario.h"
#include "sensor_sim.h"
#include "testlib.h"

static const can_frame_t *find_id(const can_frame_t *f, size_t n, uint16_t id)
{
    for (size_t i = 0; i < n; i++) { if (f[i].id == id) { return &f[i]; } }
    return NULL;
}

static int write_file(const char *path, const char *text)
{
    FILE *fp = fopen(path, "w");
    if (!fp) { return -1; }
    fputs(text, fp);
    return fclose(fp);
}

int main(void)
{
    scenario_t s;
    char err[200];
    can_frame_t fr[SENSOR_SCRIPT_MAX_FRAMES];
    size_t n;

    /* --- defaults are the assignment's numbers ----------------------------- */
    scenario_defaults(&s);
    CHECK(s.req1_kmh == 40 && s.req2_kmh == 90 && s.req2_tick == 10);
    CHECK(s.lidar_m == 18.0 && s.camera_m == 19.0 && s.closing_mps == 10.0);
    CHECK(s.obstacle_start_tick == 20 && s.obstacle_clear_tick == 30);
    CHECK(s.closed_tick == 25 && s.closed_row == 4 && s.closed_col == 7);
    CHECK(s.flood_tick == 16 && s.flood_frames == 8 && s.attack_tick == 15 && s.checksum_tick == 17);
    CHECK(s.coolant_hot_c == 95.0 && s.coolant_cool_c == 78.0 && s.batt_hot_c == 65.0 && s.batt_cool_c == 40.0);
    CHECK(s.obd_read_tick == 60 && s.obd_clear_refused_tick == 61 && s.obd_clear_ok_tick == 65);

    /* --- scenario_set: good values, bad values, unknown key ---------------- */
    CHECK(scenario_set(&s, "lidar_m", "25.5", err, sizeof err) == 0 && s.lidar_m == 25.5);
    CHECK(scenario_set(&s, "road_closed_row", "6", err, sizeof err) == 0 && s.closed_row == 6);
    CHECK(scenario_set(&s, "coolant_hot_c", "-5", err, sizeof err) == 0 && s.coolant_hot_c == -5.0);
    CHECK(scenario_set(&s, "lidar_m", "abc", err, sizeof err) == -1 && strstr(err, "lidar_m"));
    CHECK(scenario_set(&s, "lidar_m", "0", err, sizeof err) == -1);               /* below 0.1 m */
    CHECK(scenario_set(&s, "lidar_m", "1000", err, sizeof err) == -1);            /* above 600 m */
    CHECK(scenario_set(&s, "road_closed_row", "8", err, sizeof err) == -1);       /* grid is 0..7 */
    CHECK(scenario_set(&s, "road_closed_col", "2.5", err, sizeof err) == -1);     /* must be whole */
    CHECK(scenario_set(&s, "driver_request_2_kmh", "200", err, sizeof err) == -1);
    CHECK(scenario_set(&s, "obstacle_start_tick", "-1", err, sizeof err) == -1);
    CHECK(scenario_set(&s, "flood_frames", "0", err, sizeof err) == -1);
    CHECK(scenario_set(&s, "flood_frames", "21", err, sizeof err) == -1);
    CHECK(scenario_set(&s, "no_such_key", "1", err, sizeof err) == -1 && strstr(err, "unknown key"));
    CHECK(scenario_set(&s, "lidar_m", "1x", err, sizeof err) == -1);              /* trailing junk */

    /* --- file loading ------------------------------------------------------- */
    CHECK(write_file("/tmp/scn_ok.scn",
                     "# comment\n\n  lidar_m = 30   # inline comment\ncamera_m=31\nclosing_mps = 5\n") == 0);
    CHECK(scenario_load("/tmp/scn_ok.scn", &s, err, sizeof err) == 3);
    CHECK(s.lidar_m == 30.0 && s.camera_m == 31.0 && s.closing_mps == 5.0 && s.req1_kmh == 40);  /* rest = defaults */
    CHECK(write_file("/tmp/scn_bad1.scn", "lidar_m = 30\nbogus = 1\n") == 0);
    CHECK(scenario_load("/tmp/scn_bad1.scn", &s, err, sizeof err) == -1 && strstr(err, ":2:") && strstr(err, "bogus"));
    CHECK(write_file("/tmp/scn_bad2.scn", "lidar_m 30\n") == 0);
    CHECK(scenario_load("/tmp/scn_bad2.scn", &s, err, sizeof err) == -1 && strstr(err, "key = value"));
    CHECK(write_file("/tmp/scn_bad3.scn", "obstacle_start_tick = 40\nobstacle_clear_tick = 30\n") == 0);
    CHECK(scenario_load("/tmp/scn_bad3.scn", &s, err, sizeof err) == -1 && strstr(err, "after"));
    CHECK(scenario_load("/tmp/definitely_missing.scn", &s, err, sizeof err) == -1 && strstr(err, "cannot open"));
    CHECK(scenario_load("scenarios/default.scn", &s, err, sizeof err) > 20);       /* the shipped example loads */
    scenario_t d;
    scenario_defaults(&d);
    CHECK(memcmp(&s, &d, sizeof s) == 0);                                          /* ... and equals the defaults */
    CHECK(scenario_load("scenarios/far_obstacle.scn", &s, err, sizeof err) == 2 && s.lidar_m == 40.0);
    CHECK(scenario_load("scenarios/slow_closing.scn", &s, err, sizeof err) == 1 && s.closing_mps == 8.0);
    CHECK(scenario_load("scenarios/early_hot_battery.scn", &s, err, sizeof err) == 6);

    /* --- the sensor script follows the scenario ------------------------------ */
    scenario_defaults(&s);
    sensor_set_scenario(&s);
    n = sensor_script_frames(20, 0, fr, 32);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_LIDAR)->data) == 1800);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_LIDAR)->data + 2) == 1000);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_CAMERA)->data) == 1900);

    scenario_defaults(&s);
    s.lidar_m = 12.5; s.camera_m = 13.0; s.closing_mps = 7.5;
    s.obstacle_start_tick = 3; s.obstacle_clear_tick = 5;
    s.closed_tick = 8; s.closed_row = 2; s.closed_col = 6;
    s.req2_tick = 4; s.req2_kmh = 70;
    s.flood_tick = 9; s.flood_frames = 12;
    s.coolant_hot_tick = 6; s.coolant_hot_c = 92.5; s.coolant_cool_tick = 7; s.coolant_cool_c = 60.0;
    sensor_set_scenario(&s);

    n = sensor_script_frames(2, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_LIDAR) == NULL);                                   /* not yet */
    n = sensor_script_frames(3, 0, fr, 32);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_LIDAR)->data) == 1250);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_LIDAR)->data + 2) == 750);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_CAMERA)->data) == 1300);
    n = sensor_script_frames(5, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_LIDAR) == NULL && find_id(fr, n, CAN_ID_OBSTACLE_CLEAR) != NULL);
    n = sensor_script_frames(4, 0, fr, 32);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_DRIVER_REQ)->data) == 70);
    n = sensor_script_frames(10, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_DRIVER_REQ) == NULL);                              /* default 10 s request moved */
    n = sensor_script_frames(8, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_ROAD_CLOSED)->data[0] == 2 && find_id(fr, n, CAN_ID_ROAD_CLOSED)->data[1] == 6);
    n = sensor_script_frames(9, 0, fr, 32);
    {
        size_t speed = 0;
        for (size_t i = 0; i < n; i++) { if (fr[i].id == CAN_ID_SPEED) { speed++; } }
        CHECK(speed == 12);                                                        /* flood of 12 at tick 9 */
    }
    n = sensor_script_frames(6, 0, fr, 32);
    CHECK((int16_t)can_get_u16(find_id(fr, n, CAN_ID_COOLANT_TEMP)->data) == 925);
    n = sensor_script_frames(7, 0, fr, 32);
    CHECK((int16_t)can_get_u16(find_id(fr, n, CAN_ID_COOLANT_TEMP)->data) == 600);
    n = sensor_script_frames(0, 0, fr, 32);
    CHECK((int16_t)can_get_u16(find_id(fr, n, CAN_ID_COOLANT_TEMP)->data) == 700);
    for (size_t i = 0; i < n; i++) { CHECK(fr[i].checksum == can_frame_compute_checksum(&fr[i])); }

    TEST_DONE("test_scenario");
}
