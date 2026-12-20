#include "drive.h"

#include "arbitration.h"
#include "logging.h"
#include "media.h"

static void set_flag(vehicle_t *v, uint32_t mask, bool on)
{
    if (on) { v->warnings |= mask; } else { v->warnings &= ~mask; }
}

void drive_init(drive_ctrl_t *d)
{
    pid_init(&d->pid, DRIVE_PID_KP, DRIVE_PID_KI, DRIVE_PID_KD, DRIVE_DT_S, 0.0, 100.0);
    motor_init(&d->motor);
    d->prev_state = STATE_STOPPED;
    d->was_braking = false;
    d->prev_overspeed = false;
    d->last_target_kmh = 0.0;
    d->last_source = SRC_IDLE;
    d->last_brake = false;
}

void drive_step(drive_ctrl_t *d, vehicle_t *v)
{
    /* Wake-up: first driver request while asleep starts the music. */
    if (!v->awake && v->driver_request_kmh > 0) {
        v->awake = true;
        media_wake(&v->media);
        ev_log(v->tick, "WAKE", "driver request %u km/h: vehicle awake, music started",
               (unsigned)v->driver_request_kmh);
    }

    bool v2v_active = v->v2v_ticks_left > 0;
    arb_input_t in = {
        .awake = v->awake,
        .driver_request_kmh = v->driver_request_kmh,
        .battery_fault = v->battery_fault,
        .obstacle = v->obstacle_active,
        .v2v_active = v2v_active,
        .v2v_cap_kmh = v->v2v_cap_kmh,
        .low_battery = v->low_battery_active,
        .battery_empty = v->battery_empty,
        .speed_kmh = d->motor.speed_kmh,
    };
    arb_output_t out;
    arbitrate(&in, &out);

    /* Speed loop: PID on the CAN-measured speed; friction brakes with PWM 0. */
    double duty;
    if (out.brake) {
        pid_reset(&d->pid);
        duty = 0.0;
    } else if (out.target_kmh <= 0.0 && d->motor.speed_kmh <= STOPPED_SPEED_KMH) {
        pid_reset(&d->pid);
        duty = 0.0;
    } else {
        if (d->was_braking) {   /* leaving the brakes: start the integrator at the holding duty */
            pid_preload(&d->pid, motor_equilibrium_duty(out.target_kmh));
        }
        duty = pwm_from_output(pid_update(&d->pid, out.target_kmh, v->measured_speed_dkmh / 10.0));
    }
    d->was_braking = out.brake;
    d->last_target_kmh = out.target_kmh;
    d->last_source = out.source;
    d->last_brake = out.brake;

    motor_step(&d->motor, duty, out.brake, out.target_kmh, DRIVE_DT_S);
    if (out.target_kmh <= 0.0 && d->motor.speed_kmh <= STOPPED_SPEED_KMH) {
        d->motor.speed_kmh = 0.0;     /* standing still */
    }
    /* Speed limiter: a binding cap (low battery 30 km/h, V2V) is a hard limit.
     * Friction brakes already floor the speed at the cap when it is exceeded by
     * more than the brake band; this trims the small PID overshoot below it. */
    if (out.limited && !out.brake && d->motor.speed_kmh > out.target_kmh) {
        d->motor.speed_kmh = out.target_kmh;
    }

    v->pwm_duty_pct = (float)duty;
    v->actual_speed_dkmh = motor_speed_dkmh(&d->motor);
    v->state = out.state;
    /* Music is muted only while the car is braking (state BRAKE), not while it stands. */
    media_update(&v->media, out.state == STATE_BRAKE);

    if (v2v_active && --v->v2v_ticks_left == 0) {
        v->v2v_cap_kmh = 0;
    }

    bool overspeed = d->motor.speed_kmh > SPEED_WARN_KMH;
    set_flag(v, WARN_OVERSPEED, overspeed);
    set_flag(v, WARN_V2V, v2v_active);
    set_flag(v, WARN_OBSTACLE, v->obstacle_active);
    set_flag(v, WARN_LOW_BATTERY, v->low_battery_active);
    set_flag(v, WARN_BATTERY_FAULT, v->battery_fault);
    set_flag(v, WARN_BATTERY_EMPTY, v->battery_empty);

    if (overspeed != d->prev_overspeed) {
        ev_log(v->tick, "WARNING", "%s: speed %.1f km/h (limit %.0f)",
               overspeed ? "OVERSPEED" : "overspeed cleared", d->motor.speed_kmh, SPEED_WARN_KMH);
        d->prev_overspeed = overspeed;
    }
    if (v->state != d->prev_state) {
        ev_log(v->tick, "STATE", "%s -> %s (source: %s, target %.0f km/h, speed %.1f km/h, music %s)",
               vehicle_state_name(d->prev_state), vehicle_state_name(v->state),
               speed_source_name(out.source), out.target_kmh, d->motor.speed_kmh,
               media_state_name(v->media));
        d->prev_state = v->state;
    }
}
