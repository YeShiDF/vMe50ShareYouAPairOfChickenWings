
#ifndef C_RC_MAIN_LINE_MISSION_H
#define C_RC_MAIN_LINE_MISSION_H

#include <stdint.h>

#include "line_types.h"

typedef enum {
    LINE_STATE_WAIT_ROUTE = 0,   /* 原地等视觉锁存 1/2/3 */
    LINE_STATE_START_ADVANCE,    /* 起始格离线：直线前进找线，看到线立刻转 TO_FORK */
    LINE_STATE_TO_FORK,          /* 起步直行到第一个 Cross 岔道 */
    LINE_STATE_FORK_CHOOSE,      /* 按路线选择直行或原地转 */
    LINE_STATE_ROUTE_FOLLOW,     /* 在选中路线内循迹，拐角自动原地转 */
    LINE_STATE_CORNER_PIVOT,     /* 原地低速转，直到中线重新捕获 */
    LINE_STATE_CIRCLE_FOLLOW,    /* 绕圈：忽略前 N 个出口分支，再走出口 */
    LINE_STATE_TO_TUNNEL,        /* 绕圈出口后走向隧道等待点 */
    LINE_STATE_TUNNEL_WAIT,      /* 停稳等待稳定绿灯 */
    LINE_STATE_TUNNEL_CROSS,     /* 非阻塞直行通过隧道 */
    LINE_STATE_SEGMENT2,         /* 第二段循迹到建筑台 */
    LINE_STATE_AT_BUILDING,      /* 到达建筑台前，永久停车 */
    LINE_STATE_FAULT,            /* 任意故障：永久停车并记录原因 */
} line_state_t;

typedef enum {
    LINE_FAULT_NONE = 0,
    LINE_FAULT_WAIT_ROUTE,
    LINE_FAULT_START_TIMEOUT,
    LINE_FAULT_ROUTE_FOLLOW,
    LINE_FAULT_PIVOT_TIMEOUT,
    LINE_FAULT_CIRCLE_TIMEOUT,
    LINE_FAULT_TO_TUNNEL_TIMEOUT,
    LINE_FAULT_TUNNEL_WAIT_TIMEOUT,
    LINE_FAULT_MOTION,
    LINE_FAULT_SEGMENT2_TIMEOUT,
    LINE_FAULT_CONTROL_LOST,
    LINE_FAULT_START_ADVANCE,    /* 起始格直行找线到达上限仍未见线 */
} line_fault_t;

typedef struct {
    line_state_t state;
    line_state_t returnState;    /* CORNER_PIVOT 结束后回到哪里 */
    line_state_t faultOrigin;    /* 进入 FAULT 前所在的状态 */
    uint8_t faultCode;           /* line_fault_t */
    uint8_t route;               /* 锁存的路线 1/2/3 */
    int8_t  pivotDir;            /* +1 左，-1 右 */
    int32_t pivotStartTurn;      /* 本次原地转开始时的 turnCounts，编码器定角用 */
    uint8_t started;
    uint32_t stateSinceMs;
    int32_t  stateTravel;
    uint8_t crossArmed;          /* 离开岔道后，下一次 Cross 才算绕圈入口 */
    uint8_t crossSkipped;        /* 路线里已经忽略的 Cross 次数 */
    uint8_t cornerArmed;         /* 原地转完后需稳定看到严格中线才允许再次触发 Branch 转弯 */
    uint8_t cleanActive;         /* 正在连续看到严格正常中线 */
    uint32_t cleanSinceMs;       /* cleanActive 起始时刻（cornerRearmMs 稳定计时用） */
    uint8_t exitActive;          /* 绕圈出口分支的去重标志 */
    uint8_t exitCount;           /* 已忽略的出口分支次数 */
    uint8_t greenActive;
    uint32_t greenSinceMs;
} line_mission_t;

void lineMissionInit(line_mission_t *m);

/* 外部（控制层丢线 / 运动层超时）报告故障，进入 FAULT 并永久输出停车 */
void lineMissionFault(line_mission_t *m, uint8_t faultCode);

/* 每个 10ms 周期调用一次；pure 状态机，不碰硬件 */
void lineMissionStep(line_mission_t *m, const line_inputs_t *in, line_intent_t *intent);

#endif // C_RC_MAIN_LINE_MISSION_H
