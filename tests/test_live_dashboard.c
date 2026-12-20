/* Unit tests of the live text dashboard panel and the log ring buffer behind it. */
#include <string.h>
#include "live_dashboard.h"
#include "logging.h"
#include "testlib.h"

int main(void)
{
    vehicle_t v;
    char panel[2048];

    vehicle_init(&v, 56.15);
    v.tick = 50;
    v.actual_speed_dkmh = 831;
    v.pwm_duty_pct = 87.4f;
    v.state = STATE_CRUISE;
    v.media = MEDIA_PLAYING;
    v.warnings = WARN_OVERSPEED;

    ev_log_set_quiet(1);                                   /* stored, not printed */
    ev_log(49, "WARNING", "OVERSPEED: speed 80.8 km/h (limit 80)");
    ev_log(50, "THERMAL", "COOLING FAN OFF: coolant 78.0 C <= 80.0 C");
    CHECK(ev_log_recent_count() == 2);
    CHECK(strstr(ev_log_recent(0), "[t=049] WARNING") != NULL);
    CHECK(strstr(ev_log_recent(1), "COOLING FAN OFF") != NULL);
    CHECK(ev_log_recent(2)[0] == '\0');                    /* out of range: empty string */

    size_t n = live_dashboard_format(&v, 90.0, "driver", 70, panel, sizeof panel);
    CHECK(n == strlen(panel) && n > 100);
    CHECK(strstr(panel, "t =  50 / 70 s") != NULL);
    CHECK(strstr(panel, "83.1 km/h (target 90)") != NULL);
    CHECK(strstr(panel, "87.4 %") != NULL && strstr(panel, "56.15 %") != NULL);
    CHECK(strstr(panel, "CRUISE") != NULL && strstr(panel, "source: driver") != NULL);
    CHECK(strstr(panel, "PLAYING") != NULL && strstr(panel, "OVERSPEED") != NULL);
    CHECK(strstr(panel, "[t=050] THERMAL") != NULL);       /* recent events are listed */
    CHECK(strchr(panel, '\033') == NULL);                  /* format has no cursor codes */

    /* Speed bar: 83.1 / 120 of 30 cells = 21 filled. */
    const char *bar = strstr(panel, "Speed    [");
    CHECK(bar != NULL);
    if (bar) {
        bar += strlen("Speed    [");
        int filled = 0;
        while (bar[filled] == '#') { filled++; }
        CHECK(filled == 21 && bar[30] == ']');
    }

    /* The ring keeps only the newest 16 lines, oldest first. */
    for (int i = 0; i < 40; i++) { ev_log(60, "TEST", "line %d", i); }
    CHECK(ev_log_recent_count() == 16);
    CHECK(strstr(ev_log_recent(0), "line 24") != NULL && strstr(ev_log_recent(15), "line 39") != NULL);

    /* Panel shows at most 8 events and never overflows a tiny buffer. */
    n = live_dashboard_format(&v, 0.0, "idle", 70, panel, sizeof panel);
    int events = 0;
    for (const char *p = panel; (p = strstr(p, "[t=060]")) != NULL; p++) { events++; }
    CHECK(events == 8);
    char tiny[40];
    n = live_dashboard_format(&v, 0.0, "idle", 70, tiny, sizeof tiny);
    CHECK(n < sizeof tiny && strlen(tiny) < sizeof tiny);
    CHECK(live_dashboard_format(&v, 0.0, "idle", 70, tiny, 0) == 0);

    /* Extreme values are clamped inside the bars. */
    v.actual_speed_dkmh = 5000; v.pwm_duty_pct = 250.0f; v.battery_pct = -3.0;
    live_dashboard_format(&v, 0.0, "idle", 70, panel, sizeof panel);
    CHECK(strstr(panel, "[##############################]") != NULL);   /* full bar, not longer */
    CHECK(strstr(panel, "[------------------------------]") != NULL);  /* empty battery bar */

    TEST_DONE("test_live_dashboard");
}
