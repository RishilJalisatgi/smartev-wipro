#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "controller.h"
#include "logging.h"
#include "scenario.h"

/* Provided by the telemetry module (src/personb/telemetry.c) when it is linked;
 * weak so the controller still links standalone with the Person B stub. */
int  telemetry_start(controller_t *c, const char *path) __attribute__((weak));
void telemetry_finish(controller_t *c, int run_rc) __attribute__((weak));

static void usage(const char *prog)
{
    fprintf(stderr,
            "usage: %s [--battery PCT] [--ticks N] [--tick-ms MS] [--telemetry FILE]\n"
            "          [--scenario FILE] [--live]\n"
            "  --battery PCT  initial battery charge, 0..100 (default 80)\n"
            "  --ticks N      last tick to simulate (default 70)\n"
            "  --tick-ms MS   real-time delay per tick (default 0 = as fast as possible)\n"
            "  --telemetry FILE  also write JSON Lines telemetry (used by the dashboard)\n"
            "  --scenario FILE   read the scripted drive (distances, times, temperatures) from FILE\n"
            "  --live         live text dashboard in the terminal (default pacing 250 ms/tick)\n",
            prog);
}

/* Accepts "--opt value" and "--opt=value". Returns the value or NULL. */
static const char *opt_value(const char *name, int argc, char **argv, int *i)
{
    size_t n = strlen(name);
    if (strcmp(argv[*i], name) == 0) {
        if (*i + 1 < argc) {
            return argv[++*i];
        }
        return NULL;
    }
    if (strncmp(argv[*i], name, n) == 0 && argv[*i][n] == '=') {
        return argv[*i] + n + 1;
    }
    return NULL;
}

static int parse_double(const char *s, double lo, double hi, double *out)
{
    char *end;
    errno = 0;
    double v = strtod(s, &end);
    if (errno != 0 || end == s || *end != '\0' || v < lo || v > hi) {
        return -1;
    }
    *out = v;
    return 0;
}

int main(int argc, char **argv)
{
    controller_config_t cfg;
    controller_config_default(&cfg);
    const char *telemetry_path = NULL;
    const char *scenario_path = NULL;
    int tick_ms_given = 0;

    for (int i = 1; i < argc; i++) {
        const char *val;
        double d;
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            usage(argv[0]);
            return 0;
        } else if (strncmp(argv[i], "--battery", 9) == 0) {
            val = opt_value("--battery", argc, argv, &i);
            if (!val || parse_double(val, 0.0, 100.0, &d) != 0) {
                fprintf(stderr, "invalid --battery value (expected 0..100)\n");
                usage(argv[0]);
                return 2;
            }
            cfg.initial_battery_pct = d;
        } else if (strncmp(argv[i], "--ticks", 7) == 0) {
            val = opt_value("--ticks", argc, argv, &i);
            if (!val || parse_double(val, 1.0, 65535.0, &d) != 0) {
                fprintf(stderr, "invalid --ticks value (expected 1..65535)\n");
                usage(argv[0]);
                return 2;
            }
            cfg.duration_ticks = (uint32_t)d;
        } else if (strncmp(argv[i], "--tick-ms", 9) == 0) {
            val = opt_value("--tick-ms", argc, argv, &i);
            if (!val || parse_double(val, 0.0, 10000.0, &d) != 0) {
                fprintf(stderr, "invalid --tick-ms value (expected 0..10000)\n");
                usage(argv[0]);
                return 2;
            }
            cfg.tick_delay_ms = (uint32_t)d;
            tick_ms_given = 1;
        } else if (strcmp(argv[i], "--live") == 0) {
            cfg.live = 1;
        } else if (strncmp(argv[i], "--scenario", 10) == 0) {
            val = opt_value("--scenario", argc, argv, &i);
            if (!val || *val == '\0') {
                fprintf(stderr, "invalid --scenario value (expected a file path)\n");
                usage(argv[0]);
                return 2;
            }
            scenario_path = val;
        } else if (strncmp(argv[i], "--telemetry", 11) == 0) {
            val = opt_value("--telemetry", argc, argv, &i);
            if (!val || *val == '\0') {
                fprintf(stderr, "invalid --telemetry value (expected a file path)\n");
                usage(argv[0]);
                return 2;
            }
            if (!telemetry_start) {
                fprintf(stderr, "--telemetry: this build has no telemetry module\n");
                return 2;
            }
            telemetry_path = val;
        } else {
            fprintf(stderr, "unknown argument: %s\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    scenario_t scn;
    int scn_values = -1;
    if (scenario_path) {
        char err[200];
        scn_values = scenario_load(scenario_path, &scn, err, sizeof err);
        if (scn_values < 0) {
            fprintf(stderr, "scenario error: %s\n", err);
            return 2;
        }
        sensor_set_scenario(&scn);      /* before fork: the sensor child inherits it */
    }
    if (cfg.live) {
        ev_log_set_quiet(1);            /* the panel shows the recent events instead */
        if (!tick_ms_given) { cfg.tick_delay_ms = 250; }
    }
    controller_t ctrl;
    if (controller_init(&ctrl, &cfg) != 0) {
        return 1;
    }
    if (scenario_path) {
        ev_log(0, "BOOT", "scenario loaded from %s (%d values set)", scenario_path, scn_values);
    }
    if (telemetry_path && telemetry_start(&ctrl, telemetry_path) != 0) {
        fprintf(stderr, "cannot start telemetry to %s\n", telemetry_path);
        controller_shutdown(&ctrl);
        return 1;
    }
    int run_rc = controller_run(&ctrl);
    if (telemetry_path) {
        telemetry_finish(&ctrl, run_rc);
    }
    int stop_rc = controller_shutdown(&ctrl);
    return (run_rc == 0 && stop_rc == 0) ? 0 : 1;
}
