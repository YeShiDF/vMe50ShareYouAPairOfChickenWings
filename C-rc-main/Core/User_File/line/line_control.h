
#ifndef C_RC_MAIN_LINE_CONTROL_H
#define C_RC_MAIN_LINE_CONTROL_H

#include <stdint.h>

#include "line_types.h"

/* ---------------- 探测层：纯函数，不碰硬件 ---------------- */
line_routeType_t routeObserve(const line_frame_t *frame);
int8_t routeError(const line_frame_t *frame);

/* 去抖后的观测；第一帧立即生效，之后连续 confirmFrames 帧同类才确认 */
void lineObserveReset(void);
void lineObserve(const line_frame_t *frame, line_obs_t *obs);

/* ---------------- 控制层：纯算法，不碰 HAL/RTOS/底盘 ---------------- */
typedef enum {
    LINE_CTRL_STOP = 0,
    LINE_CTRL_FOLLOW,
    LINE_CTRL_GAP,          /* 虚线间隙：短时直行保持，等下一段线 */
    LINE_CTRL_SEARCH_LEFT,
    LINE_CTRL_SEARCH_RIGHT,
    LINE_CTRL_FAULT,
} line_ctrl_state_t;

typedef struct {
    line_ctrl_state_t state;
    int8_t   prevError;
    int8_t   lastErrorDir;      /* +1 最近一次偏向左边，-1 右边 */
    uint32_t gapSinceMs;
    uint32_t searchSinceMs;
    uint8_t  foundActive;          /* 找线时看到中间 M 压线，正在静止确认 */
    uint32_t foundSinceMs;
    uint32_t lostEvents;
} line_ctrl_t;

void lineControlStop(line_ctrl_t *ctrl);
void lineControlStart(line_ctrl_t *ctrl);
line_ctrl_state_t lineControlStep(line_ctrl_t *ctrl, const line_obs_t *obs,
                                  uint8_t allowSearch, uint8_t allowGap,
                                  uint32_t nowMs, chassis_cmd_t *cmd);

#endif // C_RC_MAIN_LINE_CONTROL_H
