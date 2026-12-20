/* can_handlers.c - Person A's CAN frame handlers. Each handler is called
 * through the function-pointer table only after the frame passed security
 * inspection, so lengths are already guaranteed. */
#include "can_ids.h"
#include "controller.h"
#include "logging.h"

static void handle_speed(const can_frame_t *f, void *ctx)
{
    vehicle_set_measured_speed((vehicle_t *)ctx, can_get_u16(f->data));
}

static void handle_driver_request(const can_frame_t *f, void *ctx)
{
    vehicle_t *v = ctx;
    uint16_t kmh = can_get_u16(f->data);
    vehicle_driver_request(v, kmh);
    ev_log(v->tick, "DRIVER", "request %u km/h", (unsigned)kmh);
}

static void handle_lidar(const can_frame_t *f, void *ctx)
{
    vehicle_t *v = ctx;
    uint16_t dist = can_get_u16(&f->data[0]);
    uint16_t closing = can_get_u16(&f->data[2]);
    vehicle_set_lidar(v, dist, closing);
    ev_log(v->tick, "LIDAR", "distance %.2f m, closing %.2f m/s",
           dist / 100.0, closing / 100.0);
}

static void handle_camera(const can_frame_t *f, void *ctx)
{
    vehicle_t *v = ctx;
    uint16_t dist = can_get_u16(f->data);
    vehicle_set_camera(v, dist);
    ev_log(v->tick, "CAMERA", "distance %.2f m", dist / 100.0);
}

static void handle_obstacle_clear(const can_frame_t *f, void *ctx)
{
    vehicle_t *v = ctx;
    (void)f;
    vehicle_clear_obstacle(v);
    ev_log(v->tick, "OBSTACLE", "sensors report obstacle cleared");
}

int can_handlers_register_core(can_dispatch_t *d, vehicle_t *v)
{
    int rc = 0;
    rc |= can_dispatch_register(d, CAN_ID_SPEED,          2, handle_speed,          v, "speed");
    rc |= can_dispatch_register(d, CAN_ID_DRIVER_REQ,     2, handle_driver_request, v, "driver_req");
    rc |= can_dispatch_register(d, CAN_ID_LIDAR,          4, handle_lidar,          v, "lidar");
    rc |= can_dispatch_register(d, CAN_ID_CAMERA,         2, handle_camera,         v, "camera");
    rc |= can_dispatch_register(d, CAN_ID_OBSTACLE_CLEAR, 1, handle_obstacle_clear, v, "obstacle_clear");
    return rc;
}
