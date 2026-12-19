#include "motor.h"
#include <math.h>
#include "tim.h"
#include "encoder.h"   /* Encoder_GetDelta()：计数的唯一来源 */

/* ---------------- 电机表 ----------------
 * 加一路电机只要在这里填一行，其余逻辑不用改。
 * htim 填 NULL 的条目会被所有接口自动跳过。
 * 字段顺序：PWM定时器, PWM通道, 方向口, 方向脚,
 *           duty, target, slew, 编码器定时器, rpm, 累计计数
 *
 * 本板按原理图接线（4 片 AT8236，一片一路）：
 *   M1：PWM TIM8_CH1(PC6)，方向 PC0，编码器 TIM1(PA8/PA9)
 *   M2：PWM TIM8_CH2(PC7)，方向 PC1，编码器 TIM5(PA0/PA1)
 *   M3：PWM TIM8_CH3(PC8)，方向 PC2，编码器 TIM3(PA6/PA7)
 *   M4：PWM TIM8_CH4(PC9)，方向 PC3，编码器 TIM4(PB6/PB7)
 * ---------------------------------------- */
Motor_t g_motor[MOTOR_NUM] = {
    { &htim8, TIM_CHANNEL_1, MTR1_DIR_PORT, MTR1_DIR_PIN, 0, 0, MOTOR_SLEW_DEF, 0, 0.0f, 0 },
    { &htim8, TIM_CHANNEL_2, MTR2_DIR_PORT, MTR2_DIR_PIN, 0, 0, MOTOR_SLEW_DEF, 1, 0.0f, 0 },
    { &htim8, TIM_CHANNEL_3, MTR3_DIR_PORT, MTR3_DIR_PIN, 0, 0, MOTOR_SLEW_DEF, 2, 0.0f, 0 },
    { &htim8, TIM_CHANNEL_4, MTR4_DIR_PORT, MTR4_DIR_PIN, 0, 0, MOTOR_SLEW_DEF, 3, 0.0f, 0 },
};

//初始化
/* 按端口打开对应 GPIO 时钟，CubeMX 的 MX_GPIO_Init 里没有使能 GPIOB */
static void Motor_Clock(GPIO_TypeDef *port)
{
    if      (port == GPIOA) __HAL_RCC_GPIOA_CLK_ENABLE();
    else if (port == GPIOB) __HAL_RCC_GPIOB_CLK_ENABLE();
    else if (port == GPIOC) __HAL_RCC_GPIOC_CLK_ENABLE();
    else if (port == GPIOD) __HAL_RCC_GPIOD_CLK_ENABLE();
}

//初始化端口引脚，等效配置MX
/* 方向脚统一配成推挽输出，初始低电平（高阻/滑行态） */
static void Motor_PinInit(Motor_t *m)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    Motor_Clock(m->dir_port);
    gpio.Pin = m->dir_pin;
    HAL_GPIO_Init(m->dir_port, &gpio);

    HAL_GPIO_WritePin(m->dir_port, m->dir_pin, GPIO_PIN_RESET);
}

void Motor_InitAll(void)
{
    /* AT8236 没有 STBY：方向脚在 Motor_PinInit() 里被拉低，
       此刻 IN1(PWM) 还没启动、输出恒为 0，所以电机不会动 */

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        Motor_t *m = &g_motor[i];
        if (m->htim == NULL) continue;//跳过没接线的

        Motor_PinInit(m);
        m->duty   = 0;
        m->target = 0;

        HAL_TIM_PWM_Start(m->htim, m->channel);

        /* 编码器不在这里启动：由 main.c 里的 Encoder_Init() 统一负责。
           两边都启动/清零同一个 TIM5，会让对方的"上一拍计数"失效。 */
        m->rpm = 0.0f;
        m->rpm_target = 0.0f;         /* 速度环：目标转速清零 */

        /* 速度环：给这台电机装一个 PID 实例。
         * 参数来自 motor.h 的默认宏，输出范围就是占空比范围 ±1000 */
        PID_Init(&m->speed_pid, MOTOR_KP_DEF, MOTOR_KI_DEF, 0.0f,
                 -(float)MOTOR_DUTY_MAX, (float)MOTOR_DUTY_MAX);
    }
}

//换芯片后不用使能，没啥用
void Motor_Enable(uint8_t on)
{
    /* AT8236 没有总使能脚；这里只保留"关的时候全部滑行"的行为 */
    if (!on) {
        for (uint8_t i = 0; i < MOTOR_NUM; i++) {
            if (g_motor[i].htim != NULL) Motor_Coast(&g_motor[i]);
        }
    }
}

void Motor_SetDuty(Motor_t *m, int16_t duty)//限幅，正转反转滑行，改变占空比
{
    if (m == NULL || m->htim == NULL) return;

    if (duty >  MOTOR_DUTY_MAX) duty =  MOTOR_DUTY_MAX;
    if (duty < -MOTOR_DUTY_MAX) duty = -MOTOR_DUTY_MAX;

    /* 负向补偿：高转速段负向效率是正向 1.73 倍（12-13 在 288 rpm 稳态实测），乘 0.58 拉平；
     * 但低速/静止时正反向力矩基本对称，若起步就乘 0.58，负向起步慢 ~40%，
     * 表现为前进时一侧先走、车往一侧偏（2026-12-18 阶跃实测确认）。
     * 所以系数随 |rpm| 过渡：<=30 rpm 不缩(1000)，>=250 rpm 缩到 580‰。 */
    if (duty < 0) {
        float ar = fabsf(m->rpm);
        int32_t sc;
        if (ar <= 30.0f)       sc = 1000;
        else if (ar >= 250.0f) sc = MOTOR_NEG_SCALE;
        else sc = 1000 - (int32_t)((1000 - MOTOR_NEG_SCALE) * (ar - 30.0f) / 220.0f);
        duty = (int16_t)((int32_t)(-duty) * sc / 1000);
        duty = (int16_t)(-duty);
    }

    m->duty = duty;

    /* 千分比换算成 CCR，自动适配当前 ARR，换定时器或改频率都不用动这里 */
    uint32_t span = __HAL_TIM_GET_AUTORELOAD(m->htim) + 1u;

    if (duty >= 0) {
        /* 正转：IN2=0，IN1 的占空比就是 duty */
        HAL_GPIO_WritePin(m->dir_port, m->dir_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(m->htim, m->channel,
                              (uint32_t)duty * span / MOTOR_DUTY_MAX);
    } else {
        /* 反转：IN2=1。此时 IN1=1 是"刹车"、IN1=0 才是"反转"，所以要反着算：
         *   duty=-100  -> CCR=90%  -> 90% 时间刹车 + 10% 时间反转 -> 净 10% 反转
         *   duty=-1000 -> CCR=0    -> 全程反转
         * 这就是常说的 locked anti-phase 驱动。 */
        HAL_GPIO_WritePin(m->dir_port, m->dir_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(m->htim, m->channel,
                              (uint32_t)(MOTOR_DUTY_MAX + duty) * span / MOTOR_DUTY_MAX);
    }
}

//调试用，闭环不走这里
void Motor_SetTarget(Motor_t *m, int16_t target)//记下目标值并限幅
{
    if (m == NULL || m->htim == NULL) return;

    if (target >  MOTOR_DUTY_MAX) target =  MOTOR_DUTY_MAX;
    if (target < -MOTOR_DUTY_MAX) target = -MOTOR_DUTY_MAX;
    m->target = target;
}

//调试用
void Motor_Update(Motor_t *m)//（slew限制）
{
    if (m == NULL || m->htim == NULL) return;

    int16_t slew = (int16_t)m->slew;
    if (slew <= 0) slew = MOTOR_SLEW_DEF;

    int16_t diff = (int16_t)(m->target - m->duty);
    if (diff >  slew) diff =  slew;
    if (diff < -slew) diff = -slew;
    if (diff == 0) return;

    int16_t next = (int16_t)(m->duty + diff);

    /* 换向必须经过 0：先停一拍让电流衰减，避免直接反接的电流冲击 */
    if ((m->duty > 0 && next < 0) || (m->duty < 0 && next > 0)) {
        Motor_SetDuty(m, 0);
        return;
    }

    Motor_SetDuty(m, next);
}

//短路制动
void Motor_Brake(Motor_t *m)
{
    if (m == NULL || m->htim == NULL) return;

    /* 短路制动：IN1=100%、IN2=1，两个输出都被拉低，绕组被短接 */
    __HAL_TIM_SET_COMPARE(m->htim, m->channel,
                          __HAL_TIM_GET_AUTORELOAD(m->htim) + 1u);
    HAL_GPIO_WritePin(m->dir_port, m->dir_pin, GPIO_PIN_SET);

    m->duty   = 0;
    m->target = 0;
}

//输出滑行
void Motor_Coast(Motor_t *m)
{
    if (m == NULL || m->htim == NULL) return;

    /* 滑行：IN1=0、IN2=0，输出高阻，靠惯性慢慢停 */
    __HAL_TIM_SET_COMPARE(m->htim, m->channel, 0);
    HAL_GPIO_WritePin(m->dir_port, m->dir_pin, GPIO_PIN_RESET);

    m->duty   = 0;
    m->target = 0;
}

void Motor_SetSpeed(uint8_t id, int16_t duty)
{
    if (id >= MOTOR_NUM) return;
    Motor_SetDuty(&g_motor[id], duty);
}

int16_t Motor_GetSpeed(uint8_t id)
{
    if (id >= MOTOR_NUM) return 0;
    return g_motor[id].duty;
}

/* 测速：按固定周期调用（周期必须等于 MOTOR_ENC_DT），不阻塞
 *
 *   rpm = Δcnt × 60 / (CPR × Δt)
 *       = Δcnt × 60 / (1060.8 × 0.01)
 *       = Δcnt × 5.656
 */
float Motor_UpdateRpm(Motor_t *m)
{
    if (m == NULL || m->enc_id >= ENC_NUM) return 0.0f;

    /* 计数只从 encoder.c 取：读 CNT、处理回绕都归它管，
       这里拿到的就是"上一拍到现在转了多少格" */
    int16_t d = Encoder_GetDelta(m->enc_id);
    m->enc_total += d;

    /* 符号统一：本车正占空比 → 负计数，乘 MOTOR_ENC_SIGN 翻正，
     * 这样「目标 200 rpm、实测 200 rpm」时误差真的是 0 */
    float raw = MOTOR_ENC_SIGN * (float)d * 60.0f / (MOTOR_ENC_CPR * MOTOR_ENC_DT);
    m->rpm += (raw - m->rpm) * 0.4f;              /* 一阶低通，≈25 ms 滞后 */
    return m->rpm;
}

float Motor_GetRpm(uint8_t id)
{
    if (id >= MOTOR_NUM) return 0.0f;
    return g_motor[id].rpm;
}

int32_t Motor_GetCount(uint8_t id)
{
    if (id >= MOTOR_NUM || g_motor[id].enc_id >= ENC_NUM) return 0;
    return g_motor[id].enc_total;
}

/* ============================================================
 *                        速度环（PID）
 * ------------------------------------------------------------
 * 为什么是「位置式」而不是「增量式」：
 *   位置式直接算 final = P + I，逻辑直观、好调；
 *   增量式算 Δduty，抗饱和更自然但公式绕。先学位置式。
 *
 * 为什么一开始没有 D：
 *   转速是编码器差出来的，本身带量化噪声，D 项对噪声放大 10 倍；
 *   而电机有惯性，本身就是一阶系统，P + I 已经够用。
 *   等以后做位置环（走直线）时再加 D，那是另一回事。
 * ============================================================ */

void Motor_SetRpm(uint8_t id, float rpm)
{
    if (id >= MOTOR_NUM) return;
    Motor_SetRpmPtr(&g_motor[id], rpm);
}

void Motor_SetRpmPtr(Motor_t *m, float rpm)
{
    if (m == NULL) return;

    /* 只在"起步"或"完全停下"时清积分，平时微调目标不要清。
     * 原写法每次换目标都清：推摇杆是连续变值的过程（64 -> 63 -> 62 ...），
     * 摇杆动一格四轮的积分就同时归零 -> 占空比塌一截再爬回来，
     * 表现就是"轻推摇杆速度掉一下又回升、四个轮子一起"，
     * 以及起步时两侧看起来不同步（各自按不同增益重新爬）。 */
    if ((m->rpm_target == 0.0f) != (rpm == 0.0f)) {
        PID_Reset(&m->speed_pid);
    }

    m->rpm_target = rpm;
}

/* ---------------- 速度环前馈 + 起步助力 --------------------------------------
 * 2026-12-19 地面实测（54~60rpm，四方向）：各轮保持目标所需占空比差异很大：
 *   正向：LF/LB 前进 ~445~450、平移 ~295；RF/RB 后退 ~300、平移 ~285~292
 *   负向：四轮都只要 ~98~107（负向效率高，s_ff 已经差不多够，再补一点偏置）
 * 所以：
 *   1) out = PID + s_ff*rpm_target + 静摩擦偏置（正向 s_off / 负向 s_offNeg）
 *      偏置取中间值，和实测的差值（±80）留给积分在 ~0.3s 内收掉。
 *   2) 起步助力：堵转(|rpm| 很小)时把输出抬到下限 s_kickDuty，转起来就撤，一次起步只抬一次。
 *      这样起步快（大约 70~300ms 到速），又不会像"叠加 450"那样冲饱和 / 冲过头 200rpm、
 *      再掉回来形成"一顿一顿"的极限环。
 * 对巡线：运行中轮子一直在 100rpm 以上，助力不触发；前馈/偏置让速度环在低速也更稳。 */
#define MOTOR_FF_MIN_RPM      1.0f   /* |目标| <= 它 就当没指令 */
#define MOTOR_FF_ON_RPM      30.0f   /* 开助力阈值上限（实际用 0.25*target） */
#define MOTOR_FF_OFF_RPM    100.0f   /* 撤助力阈值上限（实际用 0.35*target） */

static const float s_ff[4]  = { 1.20f, 1.20f, 1.10f, 1.00f };
/* 正向静摩擦偏置：按铺胶地面有载需求配（架空调试时 base 会偏高 ~140，积分会自己拉回来）。 */
static const float s_off[4] = { 370.0f, 320.0f, 520.0f, 520.0f };
/* 负向静摩擦偏置（输出时取负）：地面负向保持 54~60rpm 约 110~130‰，s_ff 给 60~72，补 45~55。 */
static const float s_offNeg[4] = { 45.0f, 45.0f, 50.0f, 55.0f };

/* 起步助力 = 堵转斜坡（不依赖地面/温度，自己找静摩擦门槛）：
 * 轮子堵着(|rpm| < on)时每拍(10ms)把叠加量 +KICK_RATE，直到转起来(|rpm| > off)就清零；
 * 一旦转起来本次起步就不再给（状态 2），只有完全停死(|rpm|<2)或目标归零才重新武装。
 * - 架空(静摩擦 ~480): base+~90 就起来，~30ms；铺胶地面(~870): ~100ms 起来；冷启动更涩也一样能顶开。
 * - 之前用"固定下限 650/叠加 450"：地面上限不够（650<870，抱死等积分）、架空又太大（冲 200rpm 再掉回来），
 *   两头顶不住；斜坡两头都自适应，而且不会反复触发（有锁存，不会形成锯齿极限环）。 */
#define MOTOR_KICK_RATE      50.0f   /* 每拍增量 ‰ (5000‰/s) */
#define MOTOR_KICK_MAX      600.0f   /* 叠加上限 ‰ */
static float   s_boost[4];
/* 状态：0=就绪 1=助力中 2=本次起步已用过 */
static uint8_t s_kick[4];

void Motor_SpeedLoop(Motor_t *m, float dt_s)
{
    if (m == NULL || m->enc_id >= ENC_NUM) return;

    /* 这一层不再有任何控制算法，只做三件事：
     *   把「目标、实测、时间」交给 PID，把算出来的量写给电机。
     * 算法相关的抗饱和、微分滤波、限幅全部在 pid.c 里。 */
    float out = PID_Update(&m->speed_pid, m->rpm_target, m->rpm, dt_s);

    int idx = (int)(m - g_motor);
    if (idx >= 0 && idx < MOTOR_NUM) {
        out += s_ff[idx] * m->rpm_target;          /* 比例前馈 */
        if (m->rpm_target > MOTOR_FF_MIN_RPM) {
            out += s_off[idx];                     /* 正向静摩擦偏置 */
        } else if (m->rpm_target < -MOTOR_FF_MIN_RPM) {
            out -= s_offNeg[idx];                  /* 负向静摩擦偏置 */
        }

        {
            float tgt = fabsf(m->rpm_target);
            float cur = fabsf(m->rpm);
            if (tgt <= MOTOR_FF_MIN_RPM) {
                s_kick[idx] = 0; s_boost[idx] = 0.0f;             /* 无指令 -> 重新武装 */
            } else if (s_kick[idx] == 2 && cur < 2.0f) {
                s_kick[idx] = 0; s_boost[idx] = 0.0f;             /* 已用过且完全停死 -> 重新武装 */
            } else {
                float on  = tgt * 0.25f; if (on  > MOTOR_FF_ON_RPM)  on  = MOTOR_FF_ON_RPM;
                float off = tgt * 0.35f; if (off > MOTOR_FF_OFF_RPM) off = MOTOR_FF_OFF_RPM;
                if (off < on + 2.0f) off = on + 2.0f;

                if (s_kick[idx] == 0 && cur < on) {
                    s_kick[idx] = 1; s_boost[idx] = MOTOR_KICK_RATE;  /* 堵转：开始斜坡 */
                } else if (s_kick[idx] == 1) {
                    if (cur > off) { s_kick[idx] = 2; s_boost[idx] = 0.0f; }
                    else if (cur < on) {
                        s_boost[idx] += MOTOR_KICK_RATE;
                        if (s_boost[idx] > MOTOR_KICK_MAX) s_boost[idx] = MOTOR_KICK_MAX;
                    }
                }
            }
        }

        if (s_kick[idx] == 1) {
            out += (m->rpm_target > 0.0f) ? s_boost[idx] : -s_boost[idx];
        }
    }

    /* 直接写占空比。不走 Motor_Update() 的斜坡，
     * 因为斜坡会额外引入 167 ms 的滞后，PID 会因此振荡 */
    Motor_SetDuty(m, (int16_t)out);
}