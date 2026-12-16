#include "line_motion.h"

#include <stddef.h>

void motionInit(line_motion_t *m)
{
    if (m == NULL) {
        return;
    }
    m->state = LINE_MOTION_IDLE;
    m->startTravel = 0;
    m->targetCounts = 0;
    m->durationMs = 0;
    m->timeoutMs = 0;
    m->startMs = 0;
    m->speed = 0;
}

void motionAbort(line_motion_t *m)
{
    if (m == NULL) {
        return;
    }
    m->state = LINE_MOTION_IDLE;
}

void motionStartForward(line_motion_t *m, int32_t travelNow, int8_t speed,
                        int32_t counts, uint16_t durationMs,
                        uint32_t nowMs, uint16_t timeoutMs)
{
    if (m == NULL) {
        return;
    }

    m->state = LINE_MOTION_RUNNING;
    m->startTravel = travelNow;
    m->targetCounts = counts;
    m->durationMs = durationMs;
    m->timeoutMs = timeoutMs;
    m->startMs = nowMs;
    m->speed = speed;
}

line_motion_state_t motionStep(line_motion_t *m, int32_t travelNow,
                               uint32_t nowMs, chassis_cmd_t *cmd)
{
    if (cmd != NULL) {
        cmd->front = 0;
        cmd->lateral = 0;
        cmd->rotate = 0;
    }

    if ((m == NULL) || (cmd == NULL)) {
        return LINE_MOTION_FAULT;
    }

    if (m->state != LINE_MOTION_RUNNING) {
        return m->state;
    }

    uint32_t elapsed = (uint32_t)(nowMs - m->startMs);
    int32_t  delta = travelNow - m->startTravel;

    /* 硬超时优先：不管里程到没到，超时一律故障停车 */
    if ((m->timeoutMs > 0u) && (elapsed >= m->timeoutMs)) {
        m->state = LINE_MOTION_FAULT;
        return m->state;
    }

    uint8_t reached;
    if (m->targetCounts > 0) {
        reached = (delta >= m->targetCounts) ? 1u : 0u;  /* 带符号，不会把倒溜当进展 */
    } else {
        reached = (elapsed >= m->durationMs) ? 1u : 0u;
    }

    if (reached != 0u) {
        m->state = LINE_MOTION_DONE;
        return m->state;
    }

    cmd->front = m->speed;
    cmd->lateral = 0;
    cmd->rotate = 0;
    return m->state;
}

line_motion_state_t motionStatus(const line_motion_t *m)
{
    if (m == NULL) {
        return LINE_MOTION_FAULT;
    }
    return m->state;
}
