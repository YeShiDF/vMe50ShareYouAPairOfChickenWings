
#ifndef C_RC_MAIN_LINE_TASK_H
#define C_RC_MAIN_LINE_TASK_H

#include <stdint.h>

#include "line_config.h"
#include "line_control.h"
#include "line_mission.h"
#include "line_motion.h"
#include "line_types.h"

/* 调试快照：只由 line 任务写，调试器直接看全局变量 g_lineDbg。
 * 状态字段都用枚举类型而不是 uint8_t，CLion/GDB 里会直接显示名字（如
 * LINE_STATE_TUNNEL_WAIT、LINE_CTRL_GAP、LINE_FAULT_PIVOT_TIMEOUT）。 */
typedef struct {
    uint32_t seq;                /* 每次 AUTO 周期 +1，用来判断任务有没有在跑 */
    uint32_t tickMs;             /* 最近一次执行的系统 tick(ms) */
    int32_t  travel;             /* 当前四轮带符号里程和（标定 count 用） */
    uint32_t overrunCount;       /* 10ms 周期超时重同步次数，正常应基本不涨 */

    uint8_t  rawBits;            /* bit0..4 = LL,LM,M,RM,RR；1=黑，先看这个判断传感器 */
    line_routeType_t kind;       /* 去抖后的线型：Lost/Center/Guide/Branch_L/Branch_R/Cross */
    int8_t   error;              /* 原始连续误差 -4..+4；+ 线偏左、应左转 */

    line_ctrl_state_t ctrlState; /* 巡线控制器状态：STOP/FOLLOW/GAP/SEARCH_LEFT/SEARCH_RIGHT/FAULT */
    line_state_t missionState;   /* 仅 debugMode=LINE_DBG_FULL 有意义 */
    line_intent_kind_t intentKind; /* 本拍意图：HOLD/FOLLOW/PIVOT/FORWARD/FAULT */
    line_motion_state_t motionState; /* 运动执行器：IDLE/RUNNING/DONE/FAULT */
    line_fault_t faultCode;      /* NONE 以外的值 = 当前停车原因 */
    line_state_t faultOrigin;    /* 仅完整流程：进入 FAULT 前所在的状态 */

    line_debug_mode_t debugMode; /* 当前调试模式：FULL/MONITOR/FOLLOW/CORNER/TURN/FORWARD/TUNNEL */
    uint8_t  debugStopped;       /* 单测模式：1=已完成或故障停车，输出保持 0 */

    uint8_t  route;              /* vision_route()：0=未识别，1/2/3=锁存路线 */
    uint8_t  light;              /* vision_light()：0=未知 1=红 2=绿 3=黄 */
    uint8_t  visionOnline;       /* 1=200ms 内收到过有效视觉帧 */

    int8_t   cmdFront;           /* 本拍实际准备提交的前进 % */
    int8_t   cmdRotate;          /* 本拍实际准备提交的转向 %（+左/-右） */
} line_dbg_t;

/* 调试器直接看这个全局变量；只由 line 任务写 */
extern line_dbg_t g_lineDbg;

void StartLineTask(void);
const line_dbg_t *lineDbgGet(void);

#endif // C_RC_MAIN_LINE_TASK_H
