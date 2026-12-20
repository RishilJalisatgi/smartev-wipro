/* personb.h - Person B: navigation, communication and diagnostics.
 *
 * Implements the contract in include/integration.h (personb_init/shutdown).
 * B registers its CAN handlers (0x140, 0x150, 0x160, 0x7DF) and periodic
 * tasks with Person A's dispatch table and scheduler, and acts on the car
 * only through the vehicle_* API.
 *
 * B tasks run each tick after A's can_rx and before A's obstacle/drive/battery
 * steps, in this order: v2v -> thermal -> nav_replan -> nav_move (every 5 s)
 * -> gps (every 5 s) -> dtc_monitor -> obd.
 */
#ifndef PERSONB_H
#define PERSONB_H

#include <stdbool.h>
#include <stdio.h>
#include "dtc.h"
#include "integration.h"
#include "navigation.h"
#include "obd.h"
#include "thermal.h"
#include "v2v.h"

#define PERSONB_GPS_FILE  "gps.csv"
#define PERSONB_DTC_FILE  "dtc_report.txt"
#define PERSONB_OBD_QUEUE 8u
#define PERSONB_OBD_LOG   16u

typedef struct {
    uint32_t tick;
    uint8_t  mode, pid;
    char     name[48];
    char     request[32];                 /* request frame bytes, hex      */
    char     payload[3 * OBD_MAX_PAYLOAD];/* response payload bytes, hex   */
    char     frames[OBD_MAX_FRAMES][24];  /* 0x7E8 frames, hex             */
    size_t   nframes;
    char     decoded[200];
} obd_log_entry_t;

typedef struct {
    vehicle_t      *vehicle;
    nav_t           nav;
    thermal_t       thermal;
    v2v_t           v2v;
    bool            v2v_enabled;
    dtc_store_t     dtcs;
    FILE           *gps_fp;
    uint32_t        gps_rows;
    struct { uint8_t mode, pid; } obd_queue[PERSONB_OBD_QUEUE];
    size_t          obd_queued;
    uint32_t        obd_dropped;
    obd_log_entry_t obd_log[PERSONB_OBD_LOG];
    size_t          obd_log_n;
    uint32_t        prev_warnings;
    vehicle_state_t prev_state;
    bool            ready;
} personb_t;

/* Read-only view for telemetry and tests. */
const personb_t *personb_state(void);

#endif
