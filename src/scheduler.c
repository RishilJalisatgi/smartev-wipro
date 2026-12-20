#include "scheduler.h"

void sched_init(scheduler_t *s)
{
    s->count = 0;
}

int sched_add(scheduler_t *s, const char *name, uint32_t period, uint32_t offset,
              sched_task_fn fn, void *ctx)
{
    if (period == 0 || fn == NULL || s->count >= SCHED_MAX_TASKS) {
        return -1;
    }
    sched_task_t *t = &s->tasks[s->count++];
    t->name      = name ? name : "?";
    t->period    = period;
    t->offset    = offset;
    t->fn        = fn;
    t->ctx       = ctx;
    t->run_count = 0;
    return 0;
}

size_t sched_run_tick(scheduler_t *s, uint32_t tick)
{
    size_t ran = 0;
    for (size_t i = 0; i < s->count; i++) {
        sched_task_t *t = &s->tasks[i];
        if (tick >= t->offset && (tick - t->offset) % t->period == 0) {
            t->fn(t->ctx, tick);
            t->run_count++;
            ran++;
        }
    }
    return ran;
}
