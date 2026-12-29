#include "scheduler.h"

#include "fc_config.h"

#include <stddef.h>

void scheduler_init(scheduler_ctx_t *ctx, uint32_t now_ms)
{
    int i;

    if (ctx == NULL) {
        return;
    }
    ctx->period_ms[SCHED_TASK_CONTROL] = FC_TASK_CONTROL_PERIOD_MS;
    ctx->period_ms[SCHED_TASK_OUTER] = FC_TASK_OUTER_PERIOD_MS;
    ctx->period_ms[SCHED_TASK_RC] = FC_TASK_RC_PERIOD_MS;
    ctx->period_ms[SCHED_TASK_SLOW] = FC_TASK_SLOW_PERIOD_MS;
    for (i = 0; i < (int)SCHED_TASK_COUNT; i++) {
        ctx->next_due_ms[i] = now_ms + ctx->period_ms[i];
        ctx->exec_count[i] = 0;
        ctx->miss_count[i] = 0;
    }
}

uint32_t scheduler_poll(scheduler_ctx_t *ctx, uint32_t now_ms)
{
    uint32_t due = 0;
    int i;

    if (ctx == NULL) {
        return 0;
    }
    for (i = 0; i < (int)SCHED_TASK_COUNT; i++) {
        int32_t late_ms = (int32_t)(now_ms - ctx->next_due_ms[i]);

        if (late_ms < 0) {
            continue;
        }
        due |= SCHED_DUE(i);
        ctx->exec_count[i]++;
        if ((uint32_t)late_ms >= ctx->period_ms[i]) {
            /* At least one whole period was skipped. */
            ctx->miss_count[i] += (uint32_t)late_ms / ctx->period_ms[i];
            ctx->next_due_ms[i] = now_ms + ctx->period_ms[i];
        } else {
            ctx->next_due_ms[i] += ctx->period_ms[i];
        }
    }
    return due;
}
