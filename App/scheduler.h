#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdint.h>

/*
 * Cooperative multi-rate scheduler driven by a 1 ms tick. The ISR only
 * advances time; scheduler_poll() decides which tasks are due. A task that
 * falls more than one period behind is run once, counted as a deadline
 * miss, and resynchronized -- expired executions are dropped, never caught
 * up in a burst.
 */
typedef enum {
    SCHED_TASK_CONTROL = 0, /* 200 Hz: IMU + rate loop + mixer + PWM. */
    SCHED_TASK_OUTER,       /* 100 Hz: angle loop + safety arbitration. */
    SCHED_TASK_RC,          /* 50 Hz: RC receive/parse + gestures. */
    SCHED_TASK_SLOW,        /* 10 Hz: LED + telemetry. */
    SCHED_TASK_COUNT
} sched_task_t;

#define SCHED_DUE(task) (1U << (unsigned)(task))

typedef struct {
    uint32_t period_ms[SCHED_TASK_COUNT];
    uint32_t next_due_ms[SCHED_TASK_COUNT];
    uint32_t exec_count[SCHED_TASK_COUNT];
    uint32_t miss_count[SCHED_TASK_COUNT];
} scheduler_ctx_t;

void scheduler_init(scheduler_ctx_t *ctx, uint32_t now_ms);

/* Returns a SCHED_DUE bitmask of tasks to run now. */
uint32_t scheduler_poll(scheduler_ctx_t *ctx, uint32_t now_ms);

#endif /* SCHEDULER_H */
