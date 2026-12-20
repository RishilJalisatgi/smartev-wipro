/* personb_stub.c - TEMPORARY log-only stand-in for Person B's modules.
 *
 * Registers handlers for the CAN IDs Person B owns so they are "known" to
 * the security layer, and just logs what arrives. It implements NONE of B's
 * functionality (no A*, no GPS, no thermal, no DTCs, no OBD answers, no UDP).
 * Person B replaces this file with the real personb_init()/personb_shutdown().
 */
#include "can_ids.h"
#include "integration.h"
#include "logging.h"

static vehicle_t *g_vehicle;   /* stub-only; B's real module may keep its own state */

static void stub_road_closed(const can_frame_t *f, void *ctx)
{
    (void)ctx;
    ev_log(g_vehicle->tick, "B-STUB", "road closed frame: row %u col %u (forward to navigation)",
           f->data[0], f->data[1]);
}

static void stub_obd_request(const can_frame_t *f, void *ctx)
{
    (void)ctx;
    ev_log(g_vehicle->tick, "B-STUB", "OBD request mode 0x%02X pid 0x%02X (not answered by stub)",
           f->data[0], f->data[1]);
}

static void stub_temperature(const can_frame_t *f, void *ctx)
{
    (void)f; (void)ctx;   /* silent: arrives every tick */
}

int personb_init(const smartev_services_t *svc)
{
    g_vehicle = svc->vehicle;
    int rc = 0;
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_COOLANT_TEMP, 2, stub_temperature, NULL, "coolant(stub)");
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_BATTERY_TEMP, 2, stub_temperature, NULL, "batt_temp(stub)");
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_ROAD_CLOSED,  2, stub_road_closed, NULL, "road_closed(stub)");
    rc |= can_dispatch_register(svc->dispatch, CAN_ID_OBD_REQUEST,  2, stub_obd_request, NULL, "obd(stub)");
    return rc;
}

void personb_shutdown(void)
{
    g_vehicle = NULL;
}
