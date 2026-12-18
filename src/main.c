#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "controller.h"

static void usage(const char *prog)
{
    fprintf(stderr,
            "usage: %s [--battery PCT] [--ticks N] [--tick-ms MS]\n"
            "  --battery PCT  initial battery charge, 0..100 (default 80)\n"
            "  --ticks N      last tick to simulate (default 70)\n"
            "  --tick-ms MS   real-time delay per tick (default 0 = as fast as possible)\n",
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
        } else {
            fprintf(stderr, "unknown argument: %s\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    controller_t ctrl;
    if (controller_init(&ctrl, &cfg) != 0) {
        return 1;
    }
    int run_rc = controller_run(&ctrl);
    int stop_rc = controller_shutdown(&ctrl);
    return (run_rc == 0 && stop_rc == 0) ? 0 : 1;
}
