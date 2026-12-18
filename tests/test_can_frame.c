#define _POSIX_C_SOURCE 200809L
#include <string.h>
#include <unistd.h>
#include "can_frame.h"
#include "can_ids.h"
#include "testlib.h"

int main(void)
{
    can_frame_t f;
    uint8_t d[2] = { 0x03, 0xE8 };

    /* Checksum = id_hi ^ id_lo ^ len ^ data: 0x01^0x00^2^0x03^0xE8 = 0xE8 */
    CHECK(can_frame_build(&f, CAN_ID_SPEED, d, 2) == 0);
    CHECK(f.checksum == (0x01 ^ 0x00 ^ 0x02 ^ 0x03 ^ 0xE8));
    CHECK(f.checksum == 0xE8);

    /* Empty frame and full 8-byte frame. */
    CHECK(can_frame_build(&f, 0x666, NULL, 0) == 0);
    CHECK(f.checksum == (0x06 ^ 0x66 ^ 0x00));
    uint8_t d8[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    CHECK(can_frame_build(&f, 0x7DF, d8, 8) == 0);
    CHECK(f.checksum == (0x07 ^ 0xDF ^ 8 ^ 1 ^ 2 ^ 3 ^ 4 ^ 5 ^ 6 ^ 7 ^ 8));

    /* Invalid builds. */
    CHECK(can_frame_build(&f, 0x100, d8, 9) == -1);
    CHECK(can_frame_build(&f, 0x100, NULL, 2) == -1);

    /* Bytes beyond len do not influence the checksum. */
    can_frame_build(&f, 0x100, d, 2);
    uint8_t cs = f.checksum;
    f.data[5] = 0xFF;
    CHECK(can_frame_compute_checksum(&f) == cs);

    /* Encode/decode round trip. */
    can_frame_t a, b;
    uint8_t wire[CAN_WIRE_SIZE];
    can_frame_build(&a, 0x7DF, d8, 8);
    can_frame_encode(&a, wire);
    CHECK(wire[0] == 0x07 && wire[1] == 0xDF && wire[2] == 8 && wire[11] == a.checksum);
    can_frame_decode(&b, wire);
    CHECK(memcmp(&a, &b, sizeof a) == 0);

    /* u16 helpers. */
    uint8_t u[2];
    can_put_u16(u, 0xABCD);
    CHECK(u[0] == 0xAB && u[1] == 0xCD && can_get_u16(u) == 0xABCD);

    /* Pipe transport: two frames then clean EOF. */
    int p[2];
    CHECK(pipe(p) == 0);
    can_frame_t x, y, r;
    can_frame_build(&x, 0x100, d, 2);
    can_frame_build(&y, 0x120, d8, 4);
    CHECK(can_pipe_write(p[1], &x) == 0);
    CHECK(can_pipe_write(p[1], &y) == 0);
    close(p[1]);
    CHECK(can_pipe_read(p[0], &r) == 1 && memcmp(&r, &x, sizeof r) == 0);
    CHECK(can_pipe_read(p[0], &r) == 1 && r.id == 0x120 && r.len == 4);
    CHECK(can_pipe_read(p[0], &r) == 0);
    close(p[0]);

    /* Truncated frame -> error, not clean EOF. */
    CHECK(pipe(p) == 0);
    uint8_t half[5] = { 0 };
    CHECK(write(p[1], half, sizeof half) == 5);
    close(p[1]);
    CHECK(can_pipe_read(p[0], &r) == -1);
    close(p[0]);

    TEST_DONE("test_can_frame");
}
