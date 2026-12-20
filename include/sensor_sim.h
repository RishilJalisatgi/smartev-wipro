/* sensor_sim.h - sensor simulator child process (fork + two pipes).
 *
 *   controller --cmd pipe (SYNC frame per tick)--> sensor child
 *   controller <--data pipe (frames, then TICK_END)-- sensor child
 *
 * Lock-step: the controller sends SYNC(tick, actual speed); the child answers
 * with that tick's scripted frames followed by one TICK_END(tick) frame.
 * The scripted scenario itself (sensor_script_frames) is pure and testable
 * without fork.
 */
#ifndef SENSOR_SIM_H
#define SENSOR_SIM_H

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#include "can_frame.h"
#include "scenario.h"

#define SENSOR_SCRIPT_MAX_FRAMES 32u

typedef struct {
    pid_t pid;
    int   cmd_fd;   /* parent writes SYNC frames here */
    int   rx_fd;    /* parent reads sensor frames here */
} sensor_sim_t;

/* Replaces the scenario (default = the assignment). Call before sensor_sim_start(),
 * because the forked child inherits it. */
void sensor_set_scenario(const scenario_t *s);

/* Scenario frames for one tick. Returns the number written (<= max). */
size_t sensor_script_frames(uint32_t tick, uint16_t actual_speed_dkmh,
                            can_frame_t *out, size_t max);

/* 0 on success, -1 on pipe()/fork() failure (errno set, nothing leaked). */
int sensor_sim_start(sensor_sim_t *s);
int sensor_sim_send_sync(sensor_sim_t *s, uint32_t tick, uint16_t actual_speed_dkmh);
/* Same return convention as can_pipe_read(). */
int sensor_sim_read_frame(sensor_sim_t *s, can_frame_t *f);
/* Closes pipes and reaps the child. Returns the child's exit status
 * (0 = clean), or -1 if it did not exit normally. Idempotent. */
int sensor_sim_stop(sensor_sim_t *s);

#endif
