/* Runs the real controller (fork + pipes + sensor simulator) in-process with
 * Person B's mock, and checks what each side saw. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
#include <errno.h>
#include "controller.h"
#include "mocks/personb_mock.h"
#include "testlib.h"

static int run_controller(controller_t *c, double battery, uint32_t ticks)
{
    controller_config_t cfg;
    controller_config_default(&cfg);
    cfg.initial_battery_pct = battery;
    cfg.duration_ticks = ticks;
    if (controller_init(c, &cfg) != 0) { return -1; }
    int rc = controller_run(c);
    CHECK(controller_shutdown(c) == 0);
    return rc;
}

int main(void)
{
    static controller_t c;

    /* --- Case 1: B registers its handlers ------------------------------ */
    personb_mock_reset();
    CHECK(run_controller(&c, 80.0, 70) == 0);

    CHECK(c.security.stats.rejected_unknown_id == 1);          /* only 0x666 */
    CHECK(c.security.stats.rejected_length == 1);
    CHECK(c.security.stats.rejected_checksum == 1);
    CHECK(c.security.stats.flood_events == 1);
    CHECK(c.security.stats.flood_frames_dropped == 8);
    CHECK(c.rx_overflow_dropped == 0);

    CHECK(g_mock.road_closed_calls == 1);                       /* forwarded once, at 25 s */
    CHECK(g_mock.road_row == 4 && g_mock.road_col == 7 && g_mock.road_tick == 25);
    CHECK(g_mock.coolant_frames == 71 && g_mock.battery_temp_frames == 71);
    CHECK(g_mock.obd_requests == 6);                            /* 4 reads + 2 clears */
    CHECK(g_mock.b_task_runs == 71 && g_mock.last_task_tick == 70);
    CHECK(g_mock.b_task_saw_stale_data == 0);                   /* B tasks run after A's rx task */
    CHECK(g_mock.info_snapshots_ok == 71);

    /* B's calls into A's API landed on the vehicle. */
    CHECK(c.vehicle.v2v_cap_kmh == 0 && c.vehicle.v2v_ticks_left == 0);   /* 5 s window over */
    CHECK(!c.vehicle.battery_fault);                            /* set at 55, cleared at 65 */
    CHECK(c.vehicle.driver_request_kmh == 90);                  /* 40 @0, 90 @10 */
    CHECK(!c.vehicle.obstacle.lidar_valid);                     /* cleared at 30 */

    /* Closed-loop timeline as seen by B's task (value at tick N = result of tick N-1's drive step). */
    CHECK(g_mock.trace_state[1] == STATE_CRUISE && g_mock.trace_media[1] == MEDIA_PLAYING);   /* woke at 0 s */
    CHECK(g_mock.trace_speed_dkmh[7] > 395 && g_mock.trace_speed_dkmh[7] < 415);              /* ~40 km/h */
    CHECK(g_mock.trace_speed_dkmh[35] > 895 && g_mock.trace_speed_dkmh[35] <= 905);           /* 90 km/h */
    CHECK(g_mock.trace_warn[35] & WARN_OVERSPEED);
    CHECK(!(g_mock.trace_warn[9] & WARN_OVERSPEED));
    /* The 16 s flood dropped all speed frames; the loop kept going on the last good value. */
    CHECK(g_mock.trace_speed_dkmh[17] > g_mock.trace_speed_dkmh[15]);
    /* V2V 20 km/h for 5 s starting 35 s. */
    CHECK(g_mock.trace_state[36] == STATE_SLOW && (g_mock.trace_warn[36] & WARN_V2V));
    CHECK(g_mock.trace_speed_dkmh[40] >= 195 && g_mock.trace_speed_dkmh[40] <= 205);
    CHECK(g_mock.trace_state[40] == STATE_SLOW);
    CHECK(g_mock.trace_state[41] == STATE_CRUISE && !(g_mock.trace_warn[41] & WARN_V2V));
    CHECK(g_mock.trace_media[38] == MEDIA_PLAYING);              /* V2V slowdown does not mute */
    /* Battery fault 55..65 s: stop, hold, music muted, resume with music. */
    CHECK(g_mock.trace_state[56] == STATE_BRAKE && g_mock.trace_media[56] == MEDIA_MUTED);
    CHECK(g_mock.trace_speed_dkmh[64] == 0 && g_mock.trace_state[64] == STATE_STOPPED);
    CHECK(g_mock.trace_speed_dkmh[66] > 0 && g_mock.trace_state[66] == STATE_CRUISE);
    CHECK(g_mock.trace_media[66] == MEDIA_PLAYING);
    for (int t = 56; t <= 65; t++) { CHECK(g_mock.trace_speed_dkmh[t] <= g_mock.trace_speed_dkmh[t - 1]); }

    /* Speed frames: 71 ticks, 1 each, minus 1 wrong-length + 8 flooded + 1 bad checksum,
     * plus the 16-s frames counted in 'accepted' before being dropped. */
    CHECK(c.security.stats.frames_seen == 71 * 1 + 7 /*16s extra*/ + 2 /*15s attacks*/ + 1 /*17s bad*/
                                       + 71 * 2 /*temps*/ + 10 * 2 /*lidar+cam*/ + 1 /*clear*/
                                       + 1 /*road*/ + 2 /*driver*/ + 6 /*obd*/);

    /* --- Case 2: B registers nothing -> its IDs are unknown, i.e. rejected --- */
    personb_mock_reset();
    g_mock.register_handlers = 0;
    CHECK(run_controller(&c, 80.0, 70) == 0);
    CHECK(g_mock.road_closed_calls == 0 && g_mock.coolant_frames == 0);
    CHECK(c.security.stats.rejected_unknown_id == 1 + 1 + 71 * 2 + 6);

    /* --- Case 3: short run & battery override ----------------------------- */
    personb_mock_reset();
    CHECK(run_controller(&c, 21.0, 12) == 0);
    CHECK(c.vehicle.battery_pct == 21.0);
    CHECK(g_mock.b_task_runs == 13);

    /* --- Case 4: no zombie / leaked descriptors after shutdown ------------- */
    CHECK(waitpid(-1, NULL, WNOHANG) == -1 && errno == ECHILD);
    CHECK(c.sensor.pid == -1 && c.sensor.cmd_fd == -1 && c.sensor.rx_fd == -1);

    TEST_DONE("test_controller_integration");
}
