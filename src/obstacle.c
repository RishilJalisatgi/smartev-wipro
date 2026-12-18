#include "obstacle.h"

#include "logging.h"

#define TTC_NOT_CLOSING 1e9

double obstacle_fuse(double z1, double var1, double z2, double var2, double *fused_var)
{
    double w1 = 1.0 / var1;
    double w2 = 1.0 / var2;
    if (fused_var) {
        *fused_var = 1.0 / (w1 + w2);
    }
    return (z1 * w1 + z2 * w2) / (w1 + w2);
}

double obstacle_ttc_s(double distance_m, double closing_mps)
{
    if (closing_mps <= 0.0) {
        return TTC_NOT_CLOSING;
    }
    return distance_m / closing_mps;
}

void obstacle_init(obstacle_ctrl_t *o)
{
    o->fused_m = 0.0;
    o->fused_var_m2 = 0.0;
    o->closing_mps = 0.0;
    o->ttc_s = TTC_NOT_CLOSING;
    o->evaluated = false;
}

void obstacle_step(obstacle_ctrl_t *o, vehicle_t *v)
{
    const obstacle_raw_t *r = &v->obstacle;

    /* Sensors report nothing (never seen, or an explicit "cleared"): release. */
    if (!r->lidar_valid && !r->camera_valid) {
        if (v->obstacle_active) {
            ev_log(v->tick, "OBSTACLE", "obstacle cleared: braking released");
            v->obstacle_active = false;
        }
        obstacle_init(o);
        return;
    }
    /* Readings persist in the vehicle until the "cleared" frame wipes them, so a
     * tick without new frames re-evaluates the last data and keeps the same
     * decision: the brake is held (fail-safe) until the sensors say "cleared". */

    double var = 0.0;
    double dist_m;
    if (r->lidar_valid && r->camera_valid) {
        dist_m = obstacle_fuse(r->lidar_cm / 100.0, OBS_LIDAR_VAR_M2,
                               r->camera_cm / 100.0, OBS_CAMERA_VAR_M2, &var);
    } else if (r->lidar_valid) {
        dist_m = r->lidar_cm / 100.0;
        var = OBS_LIDAR_VAR_M2;
    } else {
        dist_m = r->camera_cm / 100.0;
        var = OBS_CAMERA_VAR_M2;
    }
    double closing = r->lidar_valid ? r->closing_cmps / 100.0 : 0.0;   /* only LiDAR measures it */
    double ttc = obstacle_ttc_s(dist_m, closing);

    o->fused_m = dist_m;
    o->fused_var_m2 = var;
    o->closing_mps = closing;
    o->ttc_s = ttc;
    o->evaluated = true;

    bool danger = ttc < OBS_TTC_LIMIT_S;
    if (danger != v->obstacle_active) {
        if (danger) {
            ev_log(v->tick, "OBSTACLE",
                   "FUSION lidar %.2f m (var %.2f) + camera %.2f m (var %.2f) -> %.2f m (var %.3f), "
                   "closing %.2f m/s, TTC %.2f s < %.1f s: BRAKE",
                   r->lidar_cm / 100.0, OBS_LIDAR_VAR_M2, r->camera_cm / 100.0, OBS_CAMERA_VAR_M2,
                   dist_m, var, closing, ttc, OBS_TTC_LIMIT_S);
        } else {
            ev_log(v->tick, "OBSTACLE", "TTC %.2f s >= %.1f s (distance %.2f m): braking released",
                   ttc, OBS_TTC_LIMIT_S, dist_m);
        }
        v->obstacle_active = danger;
    }
}
