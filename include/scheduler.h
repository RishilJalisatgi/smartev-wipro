/* scheduler.h - cooperative scheduler table.
 *
 * Tasks run to completion, in registration order, on the ticks where
 * tick >= offset and (tick - offset) % period == 0. Person B adds its own
 * tasks (thermal, GPS, V2V poll, ...) with sched_add().
 */
#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stddef.h>
#include <stdint.h>

#define SCHED_MAX_TASKS 16u

typedef void (*sched_task_fn)(void *ctx, uint32_t tick);

typedef struct {
    const char   *name;
    uint32_t      period;     /* in ticks, must be >= 1 */
    uint32_t      offset;     /* first tick the task may run */
    sched_task_fn fn;
    void         *ctx;
    uint32_t      run_count;
} sched_task_t;

typedef struct {
    sched_task_t tasks[SCHED_MAX_TASKS];
    size_t       count;
} scheduler_t;

void sched_init(scheduler_t *s);
/* 0 on success, -1 on bad argument (period 0, NULL fn) or full table. */
int  sched_add(scheduler_t *s, const char *name, uint32_t period, uint32_t offset,
               sched_task_fn fn, void *ctx);
/* Runs every task due at `tick`; returns the number run. */
size_t sched_run_tick(scheduler_t *s, uint32_t tick);

#endif
