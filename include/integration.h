/* integration.h - the ONLY header Person B's modules need from Person A's
 * controller (plus can_ids.h, can_dispatch.h, scheduler.h, vehicle.h).
 *
 * Person B provides personb_init()/personb_shutdown(). The controller calls
 * personb_init() once after its own setup and before tick 0. Inside it, B:
 *   - registers CAN handlers for 0x140, 0x150, 0x160, 0x7DF with
 *     can_dispatch_register() (these IDs are *unknown* - and therefore
 *     rejected as attacks - until B registers them);
 *   - registers periodic tasks (A*, GPS, thermal, V2V poll, ...) with
 *     sched_add();
 *   - acts on the car only through the vehicle_* API in vehicle.h.
 *
 * integration/stub/personb_stub.c is a log-only stand-in so Person A's build
 * works standalone. Replace it by passing PERSON_B_SRC="..." to run.sh.
 */
#ifndef INTEGRATION_H
#define INTEGRATION_H

#include "can_dispatch.h"
#include "scheduler.h"
#include "vehicle.h"

typedef struct {
    vehicle_t      *vehicle;    /* act via vehicle_* API; read-only otherwise */
    can_dispatch_t *dispatch;   /* register B's frame handlers here */
    scheduler_t    *scheduler;  /* register B's periodic tasks here */
} smartev_services_t;

/* Returns 0 on success, non-zero aborts the run. */
int  personb_init(const smartev_services_t *svc);
void personb_shutdown(void);

#endif
