#ifndef C_RC_MAIN_LINE_TYPES_H
#define C_RC_MAIN_LINE_TYPES_H

#include <stdint.h>

#define BLACK 1
#define WHITE 0

/* 传感器编号，同时就是 bits 的位号：bit = 1 表示压到黑线 */
typedef enum {
    LL = 0,
    LM,
    M,
    RM,
    RR,
} line_sensor_num_t;

#define LINE_BIT_LL (1u << LL)
#define LINE_BIT_LM (1u << LM)
#define LINE_BIT_M  (1u << M)
#define LINE_BIT_RM (1u << RM)
#define LINE_BIT_RR (1u << RR)

/**
 * @enum Lost    五路全白，真丢线
 * @enum Center  只有中间 M 压线，车正对线
 * @enum Cross   五路全黑（或四路外侧黑），十字/成圈交叉/停止标记
 * @enum Branch_L 左侧三路（LL/LM/M）压线、RR 白：左岔路或左直角
 * @enum Branch_R 右侧三路（M/RM/RR）压线、LL 白：右岔路或右直角
 * @enum Guide   其余单线引导图案（偏左/偏右/压到相邻两路等），由 error 连续纠偏
 */
typedef enum {
    Lost = 0,
    Center,
    Cross,
    Branch_L,
    Branch_R,
    Guide,
} line_routeType_t;

/* 一次控制周期里的唯一传感器快照 */
typedef struct {
    uint32_t tickMs;
    uint8_t bits;
} line_frame_t;

/* 观测结果：kind 已经过去抖；error 用当前原始图案算，正值=线偏左，应左转 */
typedef struct {
    line_routeType_t kind;
    line_routeType_t rawKind;
    int8_t error;
    uint8_t bits;
    uint8_t changed;
} line_obs_t;

/* 提交给底盘的一次性三轴指令，取值范围 -100..100 */
typedef struct {
    int8_t front;
    int8_t lateral;
    int8_t rotate;  /* 正=逆时针/左转 */
} chassis_cmd_t;

typedef enum {
    LINE_MOTION_IDLE = 0,
    LINE_MOTION_RUNNING,
    LINE_MOTION_DONE,
    LINE_MOTION_FAULT,
} line_motion_state_t;

typedef enum {
    LINE_INTENT_HOLD = 0,
    LINE_INTENT_FOLLOW,
    LINE_INTENT_PIVOT,
    LINE_INTENT_FORWARD,
    LINE_INTENT_FAULT,
} line_intent_kind_t;

/* 任务状态机给执行层的运动意图；控制/任务层只认这一种输出 */
typedef struct {
    line_intent_kind_t kind;
    int8_t dir;            /* PIVOT：+1 左转，-1 右转 */
    int8_t pivotForward;   /* PIVOT：同时叠加的前进速度 %；0=纯原地转，非0=边走边转的弧线 */
    int8_t speed;          /* FORWARD：前进速度 % */
    int32_t counts;        /* FORWARD：目标里程计数；0 表示按 durationMs 计时 */
    uint16_t durationMs;   /* FORWARD：counts==0 时的持续时间 */
    uint16_t timeoutMs;    /* FORWARD：硬超时 */
    uint8_t allowSearch;   /* FOLLOW：丢线后是否允许有界找线 */
    uint8_t allowGap;      /* FOLLOW：是否允许先直行跨过短虚线间隙（第二段用） */
} line_intent_t;

/* 任务状态机输入；mission 不直接碰 HAL/RTOS */
typedef struct {
    uint32_t nowMs;
    const line_obs_t *obs;
    int32_t travel;                 /* chassisGetTravelCounts() */
    int32_t turnCounts;             /* chassisGetTurnCounts()：右轮和-左轮和，+左转；编码器定角用 */
    uint8_t route;                  /* vision_route()：0/1/2/3 */
    uint8_t light;                  /* vision_light()：过滤后的稳定灯色 0/1/2/3 */
    uint8_t visionOnline;           /* vision_online() */
    uint32_t visionGreenAgeMs;      /* vision_green_age_ms()：稳定绿灯已持续 ms；非绿为 0 */
    line_motion_state_t motion;     /* 运动执行器状态 */
} line_inputs_t;

#endif // C_RC_MAIN_LINE_TYPES_H
