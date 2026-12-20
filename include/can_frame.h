/* can_frame.h - CAN-style frame definition, checksum and pipe transport.
 *
 * Wire format (CAN_WIRE_SIZE = 12 bytes, fixed so a frame is one pipe write):
 *   [0] id high byte   [1] id low byte   [2] length (0..8)
 *   [3..10] data bytes (unused bytes are zero)   [11] checksum
 * Checksum = XOR of the two ID bytes, the length byte and the first `len`
 * data bytes (assignment: "XOR of ID bytes, length and all data bytes").
 */
#ifndef CAN_FRAME_H
#define CAN_FRAME_H

#include <stddef.h>
#include <stdint.h>

#define CAN_MAX_DATA   8u
#define CAN_WIRE_SIZE  12u
#define CAN_ID_MAX     0x7FFu   /* 11-bit standard identifier */

typedef struct {
    uint16_t id;
    uint8_t  len;                 /* number of valid data bytes, 0..8 */
    uint8_t  data[CAN_MAX_DATA];
    uint8_t  checksum;
} can_frame_t;

/* Big-endian helpers for multi-byte signals. */
static inline void can_put_u16(uint8_t *d, uint16_t v)
{
    d[0] = (uint8_t)(v >> 8);
    d[1] = (uint8_t)(v & 0xFFu);
}

static inline uint16_t can_get_u16(const uint8_t *d)
{
    return (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
}

/* XOR of ID bytes, length and data bytes. Safe for len > 8 (clamped). */
uint8_t can_frame_compute_checksum(const can_frame_t *f);

/* Build a frame with a correct checksum. Returns 0, or -1 if len > 8 or
 * data is NULL while len > 0. */
int can_frame_build(can_frame_t *f, uint16_t id, const uint8_t *data, uint8_t len);

void can_frame_encode(const can_frame_t *f, uint8_t wire[CAN_WIRE_SIZE]);
void can_frame_decode(can_frame_t *f, const uint8_t wire[CAN_WIRE_SIZE]);

/* Pipe transport (handles partial reads/writes and EINTR).
 * write: 0 ok, -1 error (errno set).
 * read : 1 frame read, 0 clean EOF (no bytes), -1 error / truncated frame. */
int can_pipe_write(int fd, const can_frame_t *f);
int can_pipe_read(int fd, can_frame_t *f);

#endif
