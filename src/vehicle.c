#include "vehicle.h"

#include <string.h>

void vehicle_init(vehicle_t *v, double initial_battery_pct)
{
    memset(v, 0, sizeof *v);
    v->state       = STATE_STOPPED;   /* stage 2 moves to CRUISE on wake-up */
    v->battery_pct = initial_battery_pct;
    v->media       = MEDIA_OFF;
}

void vehicle_begin_tick(vehicle_t *v, uint32_t tick)
{
    v->tick = tick;
    v->warnings &= ~WARN_TRANSIENT_MASK;
    v->driver_request_new = false;
}

void vehicle_set_measured_speed(vehicle_t *v, uint16_t dkmh)
{
    v->measured_speed_dkmh = dkmh;
}

void vehicle_driver_request(vehicle_t *v, uint16_t kmh)
{
    v->driver_request_kmh = kmh;
    v->driver_request_new = true;
}

void vehicle_set_lidar(vehicle_t *v, uint16_t dist_cm, uint16_t closing_cmps)
{
    v->obstacle.lidar_cm     = dist_cm;
    v->obstacle.closing_cmps = closing_cmps;
    v->obstacle.lidar_valid  = true;
}

void vehicle_set_camera(vehicle_t *v, uint16_t dist_cm)
{
    v->obstacle.camera_cm    = dist_cm;
    v->obstacle.camera_valid = true;
}

void vehicle_clear_obstacle(vehicle_t *v)
{
    memset(&v->obstacle, 0, sizeof v->obstacle);
}

void vehicle_request_v2v_slowdown(vehicle_t *v, uint16_t cap_kmh, uint32_t duration_ticks)
{
    v->v2v_cap_kmh    = cap_kmh;
    v->v2v_ticks_left = duration_ticks;
    v->warnings |= WARN_V2V;
}

void vehicle_set_battery_fault(vehicle_t *v, bool active)
{
    v->battery_fault = active;
    if (active) {
        v->warnings |= WARN_BATTERY_FAULT;
    } else {
        v->warnings &= ~WARN_BATTERY_FAULT;
    }
}

void vehicle_get_info(const vehicle_t *v, vehicle_info_t *out)
{
    out->tick          = v->tick;
    out->state         = v->state;
    out->speed_dkmh    = v->actual_speed_dkmh;
    out->battery_pct   = v->battery_pct;
    out->media         = v->media;
    out->warnings      = v->warnings;
    out->battery_fault = v->battery_fault;
}

const char *vehicle_state_name(vehicle_state_t s)
{
    switch (s) {
    case STATE_CRUISE:  return "CRUISE";
    case STATE_SLOW:    return "SLOW";
    case STATE_BRAKE:   return "BRAKE";
    case STATE_STOPPED: return "STOPPED";
    }
    return "?";
}

const char *media_state_name(media_state_t m)
{
    switch (m) {
    case MEDIA_OFF:     return "OFF";
    case MEDIA_PLAYING: return "PLAYING";
    case MEDIA_MUTED:   return "MUTED";
    }
    return "?";
}
