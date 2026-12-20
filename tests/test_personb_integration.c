/* Runs the real controller (fork + pipes + sensor simulator) with the REAL
 * Person B modules (A*, GPS, UDP V2V with the neighbouring-vehicle process,
 * thermal, DTCs, OBD) and checks the closed-loop timeline tick by tick.
 * A probe task registered after controller_init runs last in every tick. */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
#include "controller.h"
#include "../src/personb/personb.h"
#include "testlib.h"

typedef struct {
    double   target[128], speed[128];
    int      state[128], source[128], media[128];
    bool     fault[128], fan[128], v2v[128];
    int      row[128], col[128];
} trace_t;

static trace_t g_tr;

static void probe(void *ctx, uint32_t tick)
{
    controller_t *c = ctx;
    const personb_t *b = personb_state();
    if (tick >= 128) { return; }
    g_tr.target[tick] = c->drive.last_target_kmh;
    g_tr.speed[tick] = c->vehicle.actual_speed_dkmh / 10.0;
    g_tr.state[tick] = c->vehicle.state;
    g_tr.source[tick] = c->drive.last_source;
    g_tr.media[tick] = c->vehicle.media;
    g_tr.fault[tick] = c->vehicle.battery_fault;
    g_tr.fan[tick] = b->thermal.fan_on;
    g_tr.v2v[tick] = (c->vehicle.warnings & WARN_V2V) != 0;
    g_tr.row[tick] = b->nav.pos.r;
    g_tr.col[tick] = b->nav.pos.c;
}

static int count_lines(const char *path)
{
    FILE *fp = fopen(path, "r");
    if (!fp) { return -1; }
    int n = 0, ch;
    while ((ch = fgetc(fp)) != EOF) { if (ch == '\n') { n++; } }
    fclose(fp);
    return n;
}

static controller_t c;

int main(void)
{
    CHECK(chdir("build/tests") == 0);                 /* gps.csv / dtc_report.txt land here */

    controller_config_t cfg;
    controller_config_default(&cfg);
    CHECK(controller_init(&c, &cfg) == 0);
    CHECK(sched_add(&c.scheduler, "probe", 1, 0, probe, &c) == 0);
    const personb_t *b = personb_state();
    CHECK(b->v2v_enabled);                            /* UDP 5005 bound, peer forked */
    CHECK(controller_run(&c) == 0);

    /* Values captured before shutdown frees B's lists. */
    CHECK(b->nav.replans == 1 && b->nav.grid[4][7] == CELL_CLOSED && !nav_route_contains(&b->nav, 4, 7));
    CHECK(b->gps_rows == 15);
    CHECK(b->v2v.rx_total == 3 && b->v2v.rx_brake == 1 && b->v2v.rx_ignored == 2);
    CHECK(b->v2v.window_start == 35 && b->v2v.window_end == 39);
    CHECK(b->v2v.tx_total == 2 && b->v2v.peer_rx == 2); /* our BRAKE broadcasts (obstacle, fault) arrived */
    CHECK(b->obd_log_n == 6);                         /* 4 reads @60, clear @61 (refused) and @65 */
    CHECK(b->obd_log[3].mode == 3 && strstr(b->obd_log[3].decoded, "P0A7E") != NULL);
    CHECK(strstr(b->obd_log[4].decoded, "NRC 0x22") != NULL && b->obd_log[4].tick == 61);
    CHECK(strcmp(b->obd_log[5].decoded, "DTCs cleared") == 0 && b->obd_log[5].tick == 65);
    CHECK(b->dtcs.stored.count == 0 && b->dtcs.cleared.count == 9);
    CHECK(dtc_find(&b->dtcs.cleared, "P0A7E") && dtc_find(&b->dtcs.cleared, "U2001") &&
          dtc_find(&b->dtcs.cleared, "B1601") && dtc_find(&b->dtcs.cleared, "U1004"));

    CHECK(controller_shutdown(&c) == 0);
    CHECK(waitpid(-1, NULL, WNOHANG) == -1 && errno == ECHILD);     /* sensor and peer reaped */
    CHECK(count_lines("gps.csv") == 16);              /* header + t=0,5,...,70 */
    CHECK(count_lines("dtc_report.txt") > 10);

    /* V2V: target capped at 20 km/h for exactly t=35..39, gradual braking, no mute. */
    for (int t = 30; t <= 45; t++) {
        bool in = t >= 35 && t <= 39;
        CHECK(g_tr.v2v[t] == in);
        if (in) { CHECK(g_tr.target[t] == 20.0 && g_tr.source[t] == SRC_V2V && g_tr.media[t] == MEDIA_PLAYING); }
        else    { CHECK(g_tr.target[t] > 20.0); }
    }
    CHECK(g_tr.speed[34] > 40.0 && g_tr.speed[35] > 20.0);           /* not an instant drop */
    CHECK(g_tr.speed[34] - g_tr.speed[35] <= 15.0);
    CHECK(g_tr.speed[37] <= 20.0 && g_tr.speed[39] <= 20.0);

    /* Thermal: fan on 45..49 (95 C), off from 50 (78 C). */
    for (int t = 40; t <= 55; t++) { CHECK(g_tr.fan[t] == (t >= 45 && t <= 49)); }
    /* Battery over-temperature 65 C at 55..64: fault, target 0, stop; cleared at 65 (40 C), resume. */
    for (int t = 50; t <= 70; t++) {
        bool f = t >= 55 && t <= 64;
        CHECK(g_tr.fault[t] == f);
        if (f) { CHECK(g_tr.target[t] == 0.0 && g_tr.source[t] == SRC_BATTERY_FAULT); }
        if (f) { CHECK((g_tr.state[t] == STATE_BRAKE) == (g_tr.media[t] == MEDIA_MUTED)); }   /* muted exactly while braking */
    }
    CHECK(g_tr.state[55] == STATE_BRAKE && g_tr.speed[64] == 0.0 && g_tr.state[64] == STATE_STOPPED);
    CHECK(g_tr.target[65] > 0.0 && g_tr.state[65] == STATE_CRUISE && g_tr.speed[66] > 0.0);

    /* Navigation: one 4-way step per 5 s while moving, hold while stopped. */
    for (int t = 1; t <= 70; t++) {
        int d = (g_tr.row[t] - g_tr.row[t - 1] < 0 ? -1 : 1) * (g_tr.row[t] - g_tr.row[t - 1]) +
                (g_tr.col[t] - g_tr.col[t - 1] < 0 ? -1 : 1) * (g_tr.col[t] - g_tr.col[t - 1]);
        CHECK(d == 0 || (d == 1 && t % 5 == 0));
    }
    CHECK(g_tr.row[25] == g_tr.row[30] && g_tr.col[25] == g_tr.col[30]);     /* held during the obstacle stop */

    /* 21 %: low battery and Person B together; V2V cap 20 is below the 30 km/h limit. */
    memset(&g_tr, 0, sizeof g_tr);
    cfg.initial_battery_pct = 21.0;
    CHECK(controller_init(&c, &cfg) == 0);
    CHECK(sched_add(&c.scheduler, "probe", 1, 0, probe, &c) == 0);
    CHECK(controller_run(&c) == 0);
    for (int t = 2; t <= 70; t++) { CHECK(g_tr.speed[t] <= 30.0); }
    for (int t = 35; t <= 39; t++) { CHECK(g_tr.target[t] == 20.0); }
    /* The pack is empty at t=46: the car brakes to a stop and stays stopped (even after the fault clears at 65 s). */
    CHECK(g_tr.state[50] == STATE_STOPPED && g_tr.speed[50] == 0.0);
    for (int t = 50; t <= 70; t++) { CHECK(g_tr.target[t] == 0.0 && g_tr.speed[t] == 0.0); }
    for (int t = 55; t <= 64; t++) { CHECK(g_tr.fault[t]); }
    CHECK(!g_tr.fault[65] && g_tr.target[65] == 0.0 && g_tr.source[65] == SRC_BATTERY_EMPTY);
    CHECK(dtc_find(&personb_state()->dtcs.cleared, "P0A7D") != NULL);       /* low-battery DTC recorded */
    CHECK(controller_shutdown(&c) == 0);
    CHECK(waitpid(-1, NULL, WNOHANG) == -1 && errno == ECHILD);

    TEST_DONE("test_personb_integration");
}
