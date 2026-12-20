#include "scheduler.h"
#include "testlib.h"

static char order[64];
static size_t pos;
static void task_a(void *ctx, uint32_t t) { (void)t; order[pos++] = *(char *)ctx; }

int main(void)
{
    scheduler_t s;
    sched_init(&s);
    char a = 'A', b = 'B', c = 'C';
    CHECK(sched_add(&s, "every", 1, 0, task_a, &a) == 0);
    CHECK(sched_add(&s, "five",  5, 0, task_a, &b) == 0);
    CHECK(sched_add(&s, "late",  3, 4, task_a, &c) == 0);
    CHECK(sched_add(&s, "bad",   0, 0, task_a, &a) == -1);
    CHECK(sched_add(&s, "null",  1, 0, NULL,   &a) == -1);

    CHECK(sched_run_tick(&s, 0) == 2);   /* A B   */
    CHECK(sched_run_tick(&s, 1) == 1);   /* A     */
    CHECK(sched_run_tick(&s, 4) == 2);   /* A C (offset 4 reached) */
    CHECK(sched_run_tick(&s, 5) == 2);   /* A B   */
    CHECK(sched_run_tick(&s, 7) == 2);   /* A C   */
    order[pos] = '\0';
    CHECK(__builtin_strcmp(order, "ABAACABAC") == 0);   /* registration order each tick */
    CHECK(s.tasks[0].run_count == 5);

    for (int i = 0; i < 40; i++) { sched_add(&s, "x", 1, 0, task_a, &a); }
    CHECK(s.count == SCHED_MAX_TASKS);

    TEST_DONE("test_scheduler");
}
