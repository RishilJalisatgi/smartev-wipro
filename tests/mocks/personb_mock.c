#include "personb_mock.h"
#include <string.h>
#include "can_ids.h"
#include "integration.h"

personb_mock_state_t g_mock;
static vehicle_t *g_veh;

void personb_mock_reset(void)
{
    memset(&g_mock, 0, sizeof g_mock);
    g_mock.register_handlers = 1;
}

static void on_road(const can_frame_t *f, void *ctx)
{
    (void)ctx;
    g_mock.road_closed_calls++;
    g_mock.road_row = f->data[0];
    g_mock.road_col = f->data[1];
    g_mock.road_tick = g_veh->tick;
}
static void on_coolant(const can_frame_t *f, void *ctx) { (void)f; (void)ctx; g_mock.coolant_frames++; }
static void on_batt(const can_frame_t *f, void *ctx)    { (void)f; (void)ctx; g_mock.battery_temp_frames++; }
static void on_obd(const can_frame_t *f, void *ctx)     { (void)f; (void)ctx; g_mock.obd_requests++; }

/* A periodic B task. Exercises A's integration API like the real V2V and
 * thermal modules will, and checks it runs AFTER A's can_rx task. */
static void b_task(void *ctx, uint32_t tick)
{
    vehicle_t *v = ctx;
    g_mock.b_task_runs++;
    g_mock.last_task_tick = tick;
    if (v->tick != tick) {
        g_mock.b_task_saw_stale_data = 1;     /* can_rx has not run yet this tick */
    }
    if (tick == 35) {
        vehicle_request_v2v_slowdown(v, 20, 5);
    }
    if (tick == 55) {
        vehicle_set_battery_fault(v, true);
    }
    if (tick == 65) {
        vehicle_set_battery_fault(v, false);
    }
    vehicle_info_t info;
    vehicle_get_info(v, &info);
    if (tick < 128) {
        g_mock.trace_speed_dkmh[tick] = v->actual_speed_dkmh;
        g_mock.trace_state[tick] = v->state;
        g_mock.trace_media[tick] = v->media;
        g_mock.trace_warn[tick] = v->warnings;
    }
    if (info.tick == tick) {
        g_mock.info_snapshots_ok++;
    }
}

int personb_init(const smartev_services_t *svc)
{
    g_veh = svc->vehicle;
    int rc = 0;
    if (g_mock.register_handlers) {
        rc |= can_dispatch_register(svc->dispatch, CAN_ID_COOLANT_TEMP, 2, on_coolant, NULL, "m-coolant");
        rc |= can_dispatch_register(svc->dispatch, CAN_ID_BATTERY_TEMP, 2, on_batt, NULL, "m-batt");
        rc |= can_dispatch_register(svc->dispatch, CAN_ID_ROAD_CLOSED, 2, on_road, NULL, "m-road");
        rc |= can_dispatch_register(svc->dispatch, CAN_ID_OBD_REQUEST, 2, on_obd, NULL, "m-obd");
    }
    rc |= sched_add(svc->scheduler, "b_task", 1, 0, b_task, svc->vehicle);
    return rc;
}

void personb_shutdown(void) { g_veh = NULL; }
