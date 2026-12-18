#define _POSIX_C_SOURCE 200809L
#include "can_frame.h"

#include <errno.h>
#include <string.h>
#include <unistd.h>

uint8_t can_frame_compute_checksum(const can_frame_t *f)
{
    uint8_t cs = (uint8_t)((f->id >> 8) ^ (f->id & 0xFFu) ^ f->len);
    size_t n = f->len > CAN_MAX_DATA ? CAN_MAX_DATA : f->len;
    for (size_t i = 0; i < n; i++) {
        cs ^= f->data[i];
    }
    return cs;
}

int can_frame_build(can_frame_t *f, uint16_t id, const uint8_t *data, uint8_t len)
{
    if (len > CAN_MAX_DATA || (len > 0 && data == NULL)) {
        return -1;
    }
    memset(f, 0, sizeof *f);
    f->id  = id;
    f->len = len;
    if (len > 0) {
        memcpy(f->data, data, len);
    }
    f->checksum = can_frame_compute_checksum(f);
    return 0;
}

void can_frame_encode(const can_frame_t *f, uint8_t wire[CAN_WIRE_SIZE])
{
    wire[0] = (uint8_t)(f->id >> 8);
    wire[1] = (uint8_t)(f->id & 0xFFu);
    wire[2] = f->len;
    memcpy(&wire[3], f->data, CAN_MAX_DATA);
    wire[11] = f->checksum;
}

void can_frame_decode(can_frame_t *f, const uint8_t wire[CAN_WIRE_SIZE])
{
    f->id  = can_get_u16(&wire[0]);
    f->len = wire[2];
    memcpy(f->data, &wire[3], CAN_MAX_DATA);
    f->checksum = wire[11];
}

int can_pipe_write(int fd, const can_frame_t *f)
{
    uint8_t wire[CAN_WIRE_SIZE];
    can_frame_encode(f, wire);

    size_t done = 0;
    while (done < sizeof wire) {
        ssize_t w = write(fd, wire + done, sizeof wire - done);
        if (w < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        done += (size_t)w;
    }
    return 0;
}

int can_pipe_read(int fd, can_frame_t *f)
{
    uint8_t wire[CAN_WIRE_SIZE];
    size_t done = 0;
    while (done < sizeof wire) {
        ssize_t r = read(fd, wire + done, sizeof wire - done);
        if (r < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (r == 0) {
            if (done == 0) {
                return 0;           /* clean EOF between frames */
            }
            errno = EPROTO;         /* EOF in the middle of a frame */
            return -1;
        }
        done += (size_t)r;
    }
    can_frame_decode(f, wire);
    return 1;
}
