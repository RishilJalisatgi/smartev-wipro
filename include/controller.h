/* controller.h - main vehicle controller (parent process). */
#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>
#include "battery.h"
#include "can_dispatch.h"
#include "can_security.h"
#include "drive.h"
#include "obstacle.h"
#include "scheduler.h"
#include "sensor_sim.h"
#include "vehicle.h"

#define CTRL_RX_BUFFER_FRAMES 64u
#define CTRL_DEFAULT_DURATION_TICKS 70u   /* ticks 0..70 inclusive = 70 s drive */

typedef struct {
    uint32_t duration_ticks;     /* last tick to run (inclusive) */
    double   initial_battery_pct;
    uint32_t tick_delay_ms;      /* 0 = run as fast as possible */
    int      live;               /* 1 = live text dashboard (--live) */
} controller_config_t;

typedef struct {
    controller_config_t cfg;
    vehicle_t           vehicle;
    drive_ctrl_t        drive;
    obstacle_ctrl_t     obstacle;
    battery_ctrl_t      battery;
    can_dispatch_t      dispatch;
    can_security_t      security;
    scheduler_t         scheduler;
    sensor_sim_t        sensor;
    int                 sensor_running;
    int                 personb_ready;
    int                 fatal;                      /* set on pipe/process failure */
    can_frame_t         rx_buf[CTRL_RX_BUFFER_FRAMES];
    uint32_t            rx_overflow_dropped;
} controller_t;

void controller_config_default(controller_config_t *cfg);
/* 0 on success; -1 on failure (everything already started is torn down). */
int  controller_init(controller_t *c, const controller_config_t *cfg);
/* Runs ticks 0..duration. 0 on success, -1 on fatal error. */
int  controller_run(controller_t *c);
/* Stops the sensor child, prints the summary. Returns 0 if the child exited cleanly. */
int  controller_shutdown(controller_t *c);

/* Registers Person A's frame handlers (can_handlers.c). */
int  can_handlers_register_core(can_dispatch_t *d, vehicle_t *v);

#endif
