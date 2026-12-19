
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
    int32_t  travel;             /* 当前四轮带符号里程和（直行/隧道里程标定用） */
    int32_t  turnCounts;         /* 当前左右差速转向累计计数（右-左，+左转；转向定角标定用） */
    int32_t  lastPivotCounts;    /* 最近一次原地转的 turnCounts 增量（右-左；用于 90° 定角标定） */
    uint32_t lastPivotMs;        /* 最近一次原地转实际持续时间 ms（对照 pivotTurnMs/pivotSpeed） */
    uint32_t overrunCount;       /* 10ms 周期超时重同步次数，正常应基本不涨 */

    uint8_t  rawBits;            /* 5CH: bit0..4=LL,LM,M,RM,RR；3CH: 最高只用 bit1/2/3=LM,M,RM；1=黑 */
    line_routeType_t kind;       /* 去抖后的线型：Lost/Center/Guide/Branch_L/Branch_R/Cross */
    int8_t   error;              /* 连续误差：5CH为 -4..+4；3CH为 -3/-1/0/+1/+3；+ 线偏左、应左转 */

    line_ctrl_state_t ctrlState; /* 巡线控制器状态：STOP/FOLLOW/GAP/SEARCH_LEFT/SEARCH_RIGHT/FAULT */
    line_state_t missionState;   /* 仅 debugMode=LINE_DBG_FULL 有意义 */
    line_intent_kind_t intentKind; /* 本拍意图：HOLD/FOLLOW/PIVOT/FORWARD/FAULT */
    line_motion_state_t motionState; /* 运动执行器：IDLE/RUNNING/DONE/FAULT */
    line_fault_t faultCode;      /* NONE 以外的值 = 当前停车原因 */
    line_state_t faultOrigin;    /* 仅完整流程：进入 FAULT 前所在的状态 */

    line_debug_mode_t debugMode; /* 当前调试模式：FULL/MONITOR/FOLLOW/CORNER/TURN/FORWARD/TUNNEL */
    line_sensor_mode_t sensorMode; /* 当前传感器模式：3CH=应急三路（只用LM/M/RM）；5CH=五路 */
    uint8_t  debugStopped;       /* 单测模式：1=已完成或故障停车，输出保持 0 */

    uint8_t  route;              /* vision_route()：0=未锁存，1/2/3=已确认路线（岔道选路用） */
    uint8_t  light;              /* vision_light()：过滤后的稳定灯色 0未知 1红 2绿 3黄 */
    uint8_t  visionOnline;       /* 1=frameTimeoutMs 内收到过有效视觉帧 */

    /* 视觉原始/调试信息（最后测视觉模块时先看这里） */
    uint8_t  visionRawId;        /* 最近有效帧原始号码牌 ID（0/1/2/3；掉线保留最后值） */
    uint8_t  visionRawLight;     /* 最近有效帧可信灯色（号码牌在画面 ID!=0 时按规则为 0） */
    uint8_t  visionRouteCand;    /* 未锁存时正在确认的号码牌数字，0=无候选 */
    uint8_t  visionRouteCandFrames; /* 候选已连续出现帧数；涨不动=视觉识别不稳 */
    uint32_t visionGreenAgeMs;   /* 稳定绿灯从首帧算起已持续 ms；非绿为 0 */
    uint32_t visionFrames;       /* 有效视觉帧总数；不涨=接线/波特率/模块问题 */
    uint32_t visionBadFrames;    /* CRC 错或值域非法帧数；大量增长=干扰/波特率不匹配 */

    int8_t   cmdFront;           /* 本拍实际准备提交的前进 % */
    int8_t   cmdRotate;          /* 本拍实际准备提交的转向 %（+左/-右） */
} line_dbg_t;

/* 调试器直接看这个全局变量；只由 line 任务写 */
extern line_dbg_t g_lineDbg;

void StartLineTask(void);
const line_dbg_t *lineDbgGet(void);

#endif // C_RC_MAIN_LINE_TASK_H
