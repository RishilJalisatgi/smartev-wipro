#include "can_dispatch.h"
#include "can_ids.h"
#include "testlib.h"

static int calls_a, calls_b;
static uint8_t last_byte;
static void handler_a(const can_frame_t *f, void *ctx) { calls_a++; last_byte = f->data[0]; *(int *)ctx += 1; }
static void handler_b(const can_frame_t *f, void *ctx) { (void)f; (void)ctx; calls_b++; }

int main(void)
{
    can_dispatch_t d;
    can_dispatch_init(&d);
    int ctx_a = 0;

    CHECK(can_dispatch_register(&d, 0x100, 2, handler_a, &ctx_a, "a") == 0);
    CHECK(can_dispatch_register(&d, 0x110, 2, handler_b, NULL, "b") == 0);
    CHECK(can_dispatch_register(&d, 0x100, 2, handler_b, NULL, "dup") == -1);      /* duplicate */
    CHECK(can_dispatch_register(&d, 0x800, 2, handler_b, NULL, "big") == -1);      /* id > 11 bit */
    CHECK(can_dispatch_register(&d, 0x120, 9, handler_b, NULL, "len") == -1);      /* len > 8 */
    CHECK(can_dispatch_register(&d, 0x120, 2, NULL, NULL, "null") == -1);          /* no handler */

    can_frame_t f;
    uint8_t data[2] = { 0x42, 0x00 };
    can_frame_build(&f, 0x100, data, 2);
    CHECK(can_dispatch_frame(&d, &f) == 0);
    CHECK(calls_a == 1 && calls_b == 0 && last_byte == 0x42 && ctx_a == 1);

    can_frame_build(&f, 0x110, data, 2);
    CHECK(can_dispatch_frame(&d, &f) == 0);
    CHECK(calls_a == 1 && calls_b == 1);

    can_frame_build(&f, 0x666, data, 2);
    CHECK(can_dispatch_frame(&d, &f) == -1);
    CHECK(calls_a == 1 && calls_b == 1);

    CHECK(can_dispatch_lookup(&d, 0x100) != NULL && can_dispatch_lookup(&d, 0x100)->expected_len == 2);
    CHECK(can_dispatch_lookup(&d, 0x666) == NULL);

    /* Table capacity. */
    can_dispatch_init(&d);
    int ok = 0;
    for (uint16_t id = 1; id <= CAN_MAX_HANDLERS + 3; id++) {
        if (can_dispatch_register(&d, id, 1, handler_b, NULL, "x") == 0) { ok++; }
    }
    CHECK(ok == (int)CAN_MAX_HANDLERS);

    TEST_DONE("test_dispatch");
}
