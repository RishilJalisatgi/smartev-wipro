#include "can_ids.h"
#include "sensor_sim.h"
#include "testlib.h"

static size_t count_id(const can_frame_t *f, size_t n, uint16_t id)
{
    size_t c = 0;
    for (size_t i = 0; i < n; i++) { if (f[i].id == id) { c++; } }
    return c;
}
static const can_frame_t *find_id(const can_frame_t *f, size_t n, uint16_t id)
{
    for (size_t i = 0; i < n; i++) { if (f[i].id == id) { return &f[i]; } }
    return NULL;
}

int main(void)
{
    can_frame_t fr[SENSOR_SCRIPT_MAX_FRAMES];
    size_t n;

    /* Normal tick: one speed frame, valid checksums, never above the buffer. */
    n = sensor_script_frames(3, 123, fr, SENSOR_SCRIPT_MAX_FRAMES);
    CHECK(count_id(fr, n, CAN_ID_SPEED) == 1);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_SPEED)->data) == 123);
    for (size_t i = 0; i < n; i++) { CHECK(fr[i].checksum == can_frame_compute_checksum(&fr[i])); }

    /* Mission 1/2 driver requests. */
    n = sensor_script_frames(0, 0, fr, 32);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_DRIVER_REQ)->data) == 40);
    n = sensor_script_frames(10, 0, fr, 32);
    CHECK(can_get_u16(find_id(fr, n, CAN_ID_DRIVER_REQ)->data) == 90);
    n = sensor_script_frames(11, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_DRIVER_REQ) == NULL);

    /* Mission 7 at 15 s: unknown ID and wrong-length speed frame, both with valid checksum. */
    n = sensor_script_frames(15, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_ATTACK_UNKNOWN) != NULL);
    int wrong_len = 0;
    for (size_t i = 0; i < n; i++) { if (fr[i].id == CAN_ID_SPEED && fr[i].len == 5) { wrong_len = 1; } }
    CHECK(wrong_len);

    /* 16 s: exactly 8 speed frames. */
    n = sensor_script_frames(16, 0, fr, 32);
    CHECK(count_id(fr, n, CAN_ID_SPEED) == 8);

    /* 17 s: one speed frame with a bad checksum. */
    n = sensor_script_frames(17, 0, fr, 32);
    size_t bad = 0;
    for (size_t i = 0; i < n; i++) { if (fr[i].checksum != can_frame_compute_checksum(&fr[i])) { bad++; } }
    CHECK(bad == 1);

    /* Mission 3: obstacle 20..29 with assignment values; cleared at 30. */
    n = sensor_script_frames(19, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_LIDAR) == NULL);
    n = sensor_script_frames(20, 0, fr, 32);
    const can_frame_t *l = find_id(fr, n, CAN_ID_LIDAR);
    const can_frame_t *c = find_id(fr, n, CAN_ID_CAMERA);
    CHECK(l && can_get_u16(&l->data[0]) == 1800 && can_get_u16(&l->data[2]) == 1000);
    CHECK(c && can_get_u16(c->data) == 1900);
    n = sensor_script_frames(29, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_LIDAR) != NULL);
    n = sensor_script_frames(30, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_LIDAR) == NULL && find_id(fr, n, CAN_ID_OBSTACLE_CLEAR) != NULL);

    /* Mission 4: road closed (4,7) at 25 s only. */
    n = sensor_script_frames(25, 0, fr, 32);
    const can_frame_t *rc = find_id(fr, n, CAN_ID_ROAD_CLOSED);
    CHECK(rc && rc->data[0] == 4 && rc->data[1] == 7);
    n = sensor_script_frames(26, 0, fr, 32);
    CHECK(find_id(fr, n, CAN_ID_ROAD_CLOSED) == NULL);

    /* Mission 6 temperatures. */
    n = sensor_script_frames(45, 0, fr, 32);
    CHECK((int16_t)can_get_u16(find_id(fr, n, CAN_ID_COOLANT_TEMP)->data) == 950);
    n = sensor_script_frames(50, 0, fr, 32);
    CHECK((int16_t)can_get_u16(find_id(fr, n, CAN_ID_COOLANT_TEMP)->data) == 780);
    n = sensor_script_frames(55, 0, fr, 32);
    CHECK((int16_t)can_get_u16(find_id(fr, n, CAN_ID_BATTERY_TEMP)->data) == 650);
    n = sensor_script_frames(65, 0, fr, 32);
    CHECK((int16_t)can_get_u16(find_id(fr, n, CAN_ID_BATTERY_TEMP)->data) == 400);

    /* OBD at 60 s: four requests, never a flood by itself. */
    n = sensor_script_frames(60, 0, fr, 32);
    CHECK(count_id(fr, n, CAN_ID_OBD_REQUEST) == 4);

    /* No tick in the whole drive overflows the buffer or floods another ID by accident. */
    for (uint32_t t = 0; t <= 70; t++) {
        n = sensor_script_frames(t, 0, fr, SENSOR_SCRIPT_MAX_FRAMES);
        CHECK(n < SENSOR_SCRIPT_MAX_FRAMES);
        for (size_t i = 0; i < n; i++) {
            if (fr[i].id != CAN_ID_SPEED) { CHECK(count_id(fr, n, fr[i].id) <= 5); }
        }
    }

    /* Truncation when max is small must not overflow. */
    n = sensor_script_frames(16, 0, fr, 3);
    CHECK(n == 3);

    TEST_DONE("test_sensor_script");
}
