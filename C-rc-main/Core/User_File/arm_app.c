#include "arm_app.h"
#include "servo.h"
#include "arm_cmd_queue.h"
#include "cmsis_os2.h"
#include "log.h"

/* ============================================================
 * 配置区：行程按 2026-12-10 实物实测的 PWM 写
 * ============================================================ */
#define SERVO_NUM      4u        /* 底座 / 肩 / 肘 / 爪 四颗舵机 */

#define STEP_SHOULDER  15        /* 肩：按住时每 20ms 走 15 PWM */
#define STEP_ELBOW     30        /* 肘：每 20ms 走 30 PWM（比肩大一倍） */
#define STEP_GRIP      35        /* 爪：每 20ms 走 35 PWM（最大） */
#define JOG_MS         20u       /* 和重发周期对齐 */
#define POSE_MS        500u      /* 回中位 / 收拢 的过渡时间 */

/* 底座是 360° 连续旋转舵机：没有角度，只有转速
 * 1500 = 停，> 1500 正转，< 1500 反转
 * 不能沿用位置舵机那套慢积分：2° 只换算 14.8µs，落在舵机死区(±10~20µs)里，
 * 按下后要积累十几步才动，表现就是"有时候不动" */
#define BASE_PWM_STOP   (1500u)
#define BASE_PWM_OFFSET (290u)   /* 1500 ± 290，一下跨出死区；转太快/太慢就调这个 */

/* 每颗舵机的实测 PWM 行程
 *   pos = 0 对应 lo，pos 越大 PWM 越大，最大只允许走到 lo + span
 *   超出去就是结构限位，由 App_Send / App_Jog 夹住
 *   底座走速度模式，不用这张表 */
typedef struct {
    uint16_t lo;
    uint16_t span;
} joint_pwm_t;

static const joint_pwm_t s_pwm[SERVO_NUM] = {
    { 1500u,    0u },   /* 底座：不用 */
    { 1003u,  585u },   /* 肩：1003(压到底) ~ 1588(抬到底) */
    { 1039u, 1080u },   /* 肘：1039(收到底) ~ 2119(伸到底) —— 2026-12-11 重装后实测 */
    { 1708u,  312u },   /* 爪：1708(最紧) ~ 2020(最松) —— 2026-12-11 重装后实测 */
};

/* 中位姿态（0x09 回中位），单位是 pos
 * 肩 1003+297 = 1300；肘 1039+540 = 1579；爪 1708+156 = 1864 */
static const int16_t s_mid_pos[SERVO_NUM] = { 0, 297, 540, 156 };
/* ============================================================ */

static cmd_queue_t *s_q = NULL;
static int16_t      s_pos[SERVO_NUM] = { 0, 297, 540, 156 };

/* 每个关节一步走多少，下标和上面一致 */
static const int16_t s_step_pwm[SERVO_NUM] = {
    0, STEP_SHOULDER, STEP_ELBOW, STEP_GRIP
};

/* 临时实验版：不再按 span 夹紧，只把最终 PWM 限在协议的 500~2500
 * 目的是看"不动"到底是限位夹住造成的，还是舵机自己不动 */
static void App_Send(uint8_t id, int16_t pos, uint16_t ms)
{
    int32_t pwm;

    if ((id < 1u) || (id > SERVO_NUM)) return;

    /* 夹在关节自己的行程里，上电第一次和越界时都不会顶死 */
    if (pos < 0) pos = 0;
    if (pos > (int16_t)s_pwm[id - 1u].span) pos = (int16_t)s_pwm[id - 1u].span;

    s_pos[id - 1u] = pos;

    pwm = (int32_t)s_pwm[id - 1u].lo + pos;

    Servo_Move(id, (uint16_t)pwm, ms);
}

/* 在当前位置上走一步（delta 可以是负的） */
static void App_Jog(uint8_t id, int8_t dir)
{
    int32_t next;

    if ((id < 1u) || (id > SERVO_NUM)) return;

    next = (int32_t)s_pos[id - 1u] + (int32_t)dir * (int32_t)s_step_pwm[id - 1u];
    if (next < -2000) next = -2000;      /* 只防 int16 溢出，不做行程限制 */
    if (next >  2000) next =  2000;

    App_Send(id, (int16_t)next, JOG_MS);
}

/* 一次摆到某个姿态（四颗舵机依次发，Servo_Move 内部有 2ms 总线静默期） */
static void App_Pose(const int16_t *pos, uint16_t ms)
{
    uint8_t i;

    for (i = 0u; i < SERVO_NUM; i++) {
        App_Send((uint8_t)(i + 1u), pos[i], ms);
    }
}

/* 底座：直接给速度档位
 * dir = -1 反转 / 0 停 / +1 正转
 * 0 必须真的把 1500 发出去，否则舵机保持上一次的速度一直转 */
static void App_Base(int8_t dir)
{
    uint16_t pwm;

    if (dir == 0) {
        pwm = BASE_PWM_STOP;
    } else if (dir > 0) {
        pwm = (uint16_t)(BASE_PWM_STOP + BASE_PWM_OFFSET);
    } else {
        pwm = (uint16_t)(BASE_PWM_STOP - BASE_PWM_OFFSET);
    }

    Servo_Move(1u, pwm, 0u);   /* 速度模式，时间参数无意义 */
}

/* 命令码 -> 动作 */
static void App_Handle(uint8_t code)
{
    switch (code) {
    case 0x00: App_Base(0);   break;   /* 松开 -> 底座必须显式停 */
    case 0x01: App_Base(-1);  break;   /* 底座左（反转） */
    case 0x02: App_Base(+1);  break;   /* 底座右（正转） */
    case 0x03: App_Jog(2u, +1); break;  /* 肩抬 */
    case 0x04: App_Jog(2u, -1); break;  /* 肩压 */
    case 0x05: App_Jog(3u, +1); break;  /* 肘伸 */
    case 0x06: App_Jog(3u, -1); break;  /* 肘收 */
    case 0x07: App_Jog(4u, +1); break;  /* 爪开 */
    case 0x08: App_Jog(4u, -1); break;  /* 爪合 */
    case 0x09: App_Pose(s_mid_pos, POSE_MS);  break;   /* 回中位 */
    case 0x0A: App_Pose(s_mid_pos, POSE_MS);  break;   /* 收拢（暂与中位相同，待实测） */
    default:   break;                                  /* 未知码，忽略 */
    }
}

/* 任务入口：轮询队列执行机械臂指令 */
static void app_loop(void *argument)
{
    (void)argument;

    for (;;) {
        App_Loop();

        osDelay(JOG_MS);
    }
}

void App_Init(UART_HandleTypeDef *huart)
{
    Servo_Init(huart);        /* 舵机总线（USART3 半双工 PB10） */

    s_q = CmdQueue_Handle();  /* 全工程唯一队列 */
    CmdQueue_Clear(s_q);      /* 上电从空队列开始 */
}

/* 建任务：必须放在 osKernelInitialize() 之后调用（见 freertos.c 的 USER CODE Init）。
 * osThreadNew 内部会进临界区，而调度器启动前临界区计数的哨兵值 0xaaaaaaaa 永远归不了零，
 * BASEPRI 会一直停在 0x50 → 时基中断被屏蔽 → HAL_Delay / 串口超时全部死等。 */
void App_StartTask(void)
{
    static const osThreadAttr_t appLoopAttr = {
        .name       = "appLoop",
        .stack_size = 256 * 4,
        .priority   = (osPriority_t) osPriorityLow,
    };
    osThreadNew(app_loop, NULL, &appLoopAttr);
}

int App_Post(uint8_t code)
{
    /* 不依赖 s_q：App_Init 还没跑也能安全调用（队列是静态的） */
    return CmdQueue_Push(CmdQueue_Handle(), code);
}

void App_Loop(void)
{
    uint8_t code;

    while (CmdQueue_Pop(s_q, &code) == 0) {

        App_Handle(code);

    }
}
