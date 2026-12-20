/* personb_mock.h - test double for Person B. Records what A's controller
 * delivers and exercises A's integration API (vehicle_* functions). */
#ifndef PERSONB_MOCK_H
#define PERSONB_MOCK_H
#include <stdint.h>

typedef struct {
    int      register_handlers;      /* test input: 0 = B registers nothing */
    int      road_closed_calls;
    uint8_t  road_row, road_col;
    uint32_t road_tick;
    int      coolant_frames;
    int      battery_temp_frames;
    int      obd_requests;
    int      b_task_runs;
    int      b_task_saw_stale_data;  /* B task ran before A's rx task? */
    int      info_snapshots_ok;
    uint32_t last_task_tick;
    /* Per-tick trace as seen by B's task (= results of the previous tick's drive step). */
    uint16_t trace_speed_dkmh[128];
    int      trace_state[128];
    int      trace_media[128];
    uint32_t trace_warn[128];
} personb_mock_state_t;

extern personb_mock_state_t g_mock;
void personb_mock_reset(void);
#endif
