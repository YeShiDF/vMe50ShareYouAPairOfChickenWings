#include "app.h"
#include "servo.h"
#include "cmd_queue.h"

/* ============================================================
 * 配置区：以下几项要根据实机确认，改这里就行
 * ============================================================ */
#define SERVO_NUM      4u        /* 底座 / 肩 / 肘 / 爪 四颗舵机 */
#define DEG_MIN        0u
#define DEG_MAX        270u      /* 众灵舵机行程 0~270°，对应 PWM 500~2500 */
#define PWM_LO         500u
#define PWM_SPAN       2000u

#define JOG_DEG        2u        /* 按住时每 20ms 走 2° */
#define JOG_MS         20u       /* 走这 2° 用 20ms，和重发周期对齐 */
#define POSE_MS        500u      /* 回中位 / 收拢 的过渡时间 */

/* 中位姿态（09 回中位），单位：度 */
static const uint16_t s_mid_deg[SERVO_NUM] = { 135u, 135u, 135u, 135u };

/* 收拢姿态（0A 收拢），单位：度 —— 这里是旧工程的上电姿态，待实测确认 */
static const uint16_t s_fold_deg[SERVO_NUM] = { 135u, 108u, 238u, 135u };
/* ============================================================ */

static cmd_queue_t *s_q  = NULL;
static uint16_t     s_deg[SERVO_NUM] = { 135u, 135u, 135u, 135u };

/* 度 -> 舵机 PWM */
static uint16_t App_DegToPwm(uint16_t deg)
{
    return (uint16_t)(PWM_LO + (uint32_t)deg * PWM_SPAN / DEG_MAX);
}

/* 下发一个角度，并记住它 */
static void App_Send(uint8_t id, uint16_t deg, uint16_t ms)
{
    if ((id < 1u) || (id > SERVO_NUM)) return;

    if (deg < DEG_MIN) deg = DEG_MIN;
    if (deg > DEG_MAX) deg = DEG_MAX;

    s_deg[id - 1u] = deg;
    Servo_Move(id, App_DegToPwm(deg), ms);
}

/* 在当前角度上走一步（delta 可以是负的） */
static void App_Jog(uint8_t id, int16_t delta)
{
    int32_t next;

    if ((id < 1u) || (id > SERVO_NUM)) return;

    next = (int32_t)s_deg[id - 1u] + delta;
    if (next < (int32_t)DEG_MIN) next = (int32_t)DEG_MIN;
    if (next > (int32_t)DEG_MAX) next = (int32_t)DEG_MAX;

    App_Send(id, (uint16_t)next, JOG_MS);
}

/* 一次摆到某个姿态（四颗舵机依次发，Servo_Move 内部有 2ms 总线静默期） */
static void App_Pose(const uint16_t *deg, uint16_t ms)
{
    uint8_t i;

    for (i = 0u; i < SERVO_NUM; i++) {
        App_Send((uint8_t)(i + 1u), deg[i], ms);
    }
}

/* 命令码 -> 动作 */
static void App_Handle(uint8_t code)
{
    switch (code) {
    case 0x00: break;                          /* 松开 / 停 */
    case 0x01: App_Jog(1u, -(int16_t)JOG_DEG); break;  /* 底座左 */
    case 0x02: App_Jog(1u, +(int16_t)JOG_DEG); break;  /* 底座右 */
    case 0x03: App_Jog(2u, +(int16_t)JOG_DEG); break;  /* 肩抬 */
    case 0x04: App_Jog(2u, -(int16_t)JOG_DEG); break;  /* 肩压 */
    case 0x05: App_Jog(3u, +(int16_t)JOG_DEG); break;  /* 肘伸 */
    case 0x06: App_Jog(3u, -(int16_t)JOG_DEG); break;  /* 肘收 */
    case 0x07: App_Jog(4u, +(int16_t)JOG_DEG); break;  /* 爪开 */
    case 0x08: App_Jog(4u, -(int16_t)JOG_DEG); break;  /* 爪合 */
    case 0x09: App_Pose(s_mid_deg,  POSE_MS);  break;  /* 回中位 */
    case 0x0A: App_Pose(s_fold_deg, POSE_MS);  break;  /* 收拢 */
    default:   break;                                  /* 未知码，忽略 */
    }
}

void App_Init(UART_HandleTypeDef *huart)
{
    Servo_Init(huart);        /* 舵机总线（USART3 半双工 PB10） */

    s_q = CmdQueue_Handle();  /* 全工程唯一队列 */
    CmdQueue_Clear(s_q);      /* 上电从空队列开始 */
}

void App_Loop(void)
{
    uint8_t code;

    while (CmdQueue_Pop(s_q, &code) == 0) {
        App_Handle(code);
    }
}
