#include <string.h>
#include "can_dispatch.h"
#include "can_ids.h"
#include "can_security.h"
#include "testlib.h"

static void noop(const can_frame_t *f, void *ctx) { (void)f; (void)ctx; }

static can_frame_t mk(uint16_t id, const uint8_t *d, uint8_t len)
{
    can_frame_t f;
    can_frame_build(&f, id, d, len);
    return f;
}

int main(void)
{
    can_dispatch_t t;
    can_security_t s;
    can_dispatch_init(&t);
    can_dispatch_register(&t, CAN_ID_SPEED, 2, noop, NULL, "speed");
    can_dispatch_register(&t, CAN_ID_LIDAR, 4, noop, NULL, "lidar");
    can_security_init(&s, &t, CAN_FLOOD_LIMIT);
    can_security_begin_tick(&s);

    uint8_t d[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };

    /* Good frames. */
    can_frame_t f = mk(CAN_ID_SPEED, d, 2);
    CHECK(can_security_inspect(&s, &f) == CAN_ACCEPT);
    f = mk(CAN_ID_LIDAR, d, 4);
    CHECK(can_security_inspect(&s, &f) == CAN_ACCEPT);

    /* Unknown ID (valid checksum) - assignment 15 s. */
    f = mk(CAN_ID_ATTACK_UNKNOWN, d, 2);
    CHECK(can_security_inspect(&s, &f) == CAN_REJECT_UNKNOWN_ID);

    /* Wrong lengths (valid checksum): too long and too short. */
    f = mk(CAN_ID_SPEED, d, 5);
    CHECK(can_security_inspect(&s, &f) == CAN_REJECT_LENGTH);
    f = mk(CAN_ID_SPEED, d, 1);
    CHECK(can_security_inspect(&s, &f) == CAN_REJECT_LENGTH);
    f = mk(CAN_ID_SPEED, d, 0);
    CHECK(can_security_inspect(&s, &f) == CAN_REJECT_LENGTH);

    /* Bad checksum - assignment 17 s. Each single bit flip is caught. */
    for (int bit = 0; bit < 8; bit++) {
        f = mk(CAN_ID_SPEED, d, 2);
        f.checksum ^= (uint8_t)(1u << bit);
        CHECK(can_security_inspect(&s, &f) == CAN_REJECT_CHECKSUM);
    }
    /* Corrupted data byte with the old checksum. */
    f = mk(CAN_ID_SPEED, d, 2);
    f.data[1] ^= 0x10;
    CHECK(can_security_inspect(&s, &f) == CAN_REJECT_CHECKSUM);

    /* Length field > 8 is malformed, even with a "matching" checksum. */
    f = mk(CAN_ID_SPEED, d, 2);
    f.len = 9;
    f.checksum = can_frame_compute_checksum(&f);
    CHECK(can_security_inspect(&s, &f) == CAN_REJECT_MALFORMED);

    /* Rejected frames never count toward flooding. */
    CHECK(!can_security_is_flooded(&s, CAN_ID_SPEED));

    /* Flood: exactly 5 is fine, 6 is a flood. Tick has 1 speed frame already. */
    can_security_begin_tick(&s);
    f = mk(CAN_ID_SPEED, d, 2);
    for (int i = 0; i < 5; i++) { CHECK(can_security_inspect(&s, &f) == CAN_ACCEPT); }
    can_flood_report_t rep[4];
    CHECK(can_security_collect_floods(&s, rep, 4) == 0);
    CHECK(can_security_inspect(&s, &f) == CAN_ACCEPT);       /* 6th: flood */
    CHECK(can_security_is_flooded(&s, CAN_ID_SPEED));
    CHECK(!can_security_is_flooded(&s, CAN_ID_LIDAR));

    /* Assignment: 8 speed frames in one tick. */
    can_security_begin_tick(&s);
    for (int i = 0; i < 8; i++) { can_security_inspect(&s, &f); }
    memset(rep, 0, sizeof rep);
    CHECK(can_security_collect_floods(&s, rep, 4) == 1);
    CHECK(rep[0].id == CAN_ID_SPEED && rep[0].count == 8);
    CHECK(can_security_should_drop(&s, &f) == 1);
    can_frame_t lf = mk(CAN_ID_LIDAR, d, 4);
    CHECK(can_security_should_drop(&s, &lf) == 0);

    /* Counters reset on the next tick. */
    can_security_begin_tick(&s);
    can_security_inspect(&s, &f);
    CHECK(!can_security_is_flooded(&s, CAN_ID_SPEED));
    CHECK(can_security_should_drop(&s, &f) == 0);

    /* Stats. */
    CHECK(s.stats.rejected_unknown_id == 1);
    CHECK(s.stats.rejected_length == 3);
    CHECK(s.stats.rejected_checksum == 9);
    CHECK(s.stats.rejected_malformed == 1);
    CHECK(s.stats.flood_events == 1);   /* only the 8-frame tick was collected while flooded */
    CHECK(s.stats.flood_frames_dropped == 1);

    TEST_DONE("test_security");
}
