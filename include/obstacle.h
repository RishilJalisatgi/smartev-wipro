/* obstacle.h - LiDAR + camera fusion, time-to-collision and auto-brake request
 * (Mission 3).
 *
 * Fusion: inverse-variance weighted mean of the two distance readings
 *   d = (d1/s1 + d2/s2) / (1/s1 + 1/s2),   var = 1 / (1/s1 + 1/s2)
 * with LiDAR variance 0.04 m^2 and camera variance 0.16 m^2.
 * 18.0 m / 19.0 m -> 18.20 m (variance 0.032 m^2); closing 10 m/s -> TTC 1.82 s.
 *
 * TTC = fused distance / closing speed (closing speed comes from the LiDAR).
 * TTC strictly below 2.0 s sets vehicle.obstacle_active; arbitration then
 * brakes to a stop and drive/media mute the music.
 *
 * Fail-safe: readings persist until the sensors explicitly report "cleared"
 * (frame 0x122). If frames simply stop arriving, the last data keeps being
 * evaluated, so a brake decision is held until "cleared" or new data shows TTC >= 2.0 s.
 */
#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <stdbool.h>
#include <stdint.h>
#include "vehicle.h"

#define OBS_LIDAR_VAR_M2   0.04
#define OBS_CAMERA_VAR_M2  0.16
#define OBS_TTC_LIMIT_S    2.0

typedef struct {
    double fused_m;          /* last fused distance, m            */
    double fused_var_m2;     /* its variance                      */
    double closing_mps;      /* closing speed used, m/s           */
    double ttc_s;            /* last TTC (large when not closing) */
    bool   evaluated;        /* fused_m / ttc_s are valid         */
} obstacle_ctrl_t;

void obstacle_init(obstacle_ctrl_t *o);
/* One tick, called BEFORE the drive step so braking starts the same tick the frames arrive. */
void obstacle_step(obstacle_ctrl_t *o, vehicle_t *v);

/* Pure helpers (unit-tested). */
double obstacle_fuse(double z1, double var1, double z2, double var2, double *fused_var);
/* TTC in seconds; a very large value (1e9) when closing_mps <= 0 (not approaching). */
double obstacle_ttc_s(double distance_m, double closing_mps);

#endif
