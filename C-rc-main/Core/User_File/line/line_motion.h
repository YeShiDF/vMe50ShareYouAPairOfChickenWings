
#ifndef C_RC_MAIN_LINE_MOTION_H
#define C_RC_MAIN_LINE_MOTION_H

#include <stdint.h>

#include "line_types.h"

/* 非阻塞直线/定时运动执行器：只算指令和状态，不碰 HAL、不写底盘。
 * 调用者每 10ms 调 motionStep()，再把 cmd 交给 chassis 的统一入口。 */
typedef struct {
    line_motion_state_t state;
    int32_t  startTravel;
    int32_t  targetCounts;  /* >0：按编码器里程完成；<=0：按 durationMs 完成 */
    uint16_t durationMs;
    uint16_t timeoutMs;
    uint32_t startMs;
    int8_t   speed;
} line_motion_t;

void motionInit(line_motion_t *m);
void motionAbort(line_motion_t *m);

void motionStartForward(line_motion_t *m, int32_t travelNow, int8_t speed,
                        int32_t counts, uint16_t durationMs,
                        uint32_t nowMs, uint16_t timeoutMs);

line_motion_state_t motionStep(line_motion_t *m, int32_t travelNow,
                               uint32_t nowMs, chassis_cmd_t *cmd);
line_motion_state_t motionStatus(const line_motion_t *m);

#endif // C_RC_MAIN_LINE_MOTION_H
