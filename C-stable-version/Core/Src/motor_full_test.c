/**
  ******************************************************************************
  * @file    motor_full_test.c
  * @brief   全速测试（调用工程自带的 motor / encoder / chassis / pid 驱动库）
  ******************************************************************************
  * 设计要点：
  *
  * 1. 目标转速给 CHASSIS_MAX_RPM（= 600 rpm），也就是"100%"，
  *    这是这套代码里能给出的最大值。速度环会自动把占空比顶到需要的位置，
  *    顶到 1000‰ 还追不上就说明电源/电机到极限了，这也是要观察的内容。
  *
  * 2. 每一个动作只调用一次 chassisSetVelocity()，然后进入 hold。
  *    ★不能每个循环都调★ —— chassisUpdate() 内部会调 Motor_SetRpm()，
  *    而 Motor_SetRpmPtr() 每次都 PID_Reset()，反复调用等于把积分器一直清零，
  *    转速会永远停在"纯 P"的水平上，看起来像"闭环不起作用"。
  *
  * 3. 单轮测试时先 chassisSetVelocity(0,0,0) 把四轮全清零，
  *    再单独给某一路 Motor_SetRpm()。顺序反了会被 chassisUpdate 覆盖掉。
  *
  * 4. 任务函数永不返回（FreeRTOS 的任务返回会进 prvTaskExitError，关中断死循环）。
  ******************************************************************************
  */

#include "main.h"
#include "motor.h"
#include "encoder.h"
#include "chassis.h"
#include "cmsis_os2.h"

#include "motor_full_test.h"

/* ==========================================================================
 * 一、测试参数 —— 只改这一段
 * ==========================================================================*/

/* 1 = 只做"四轮满速前进"并一直保持，用来测极限速度 / 电池带载能力
 * 0 = 完整序列：逐轮满速 → 前进 → 后退 → 左转 → 右转 */
#define FT_ONLY_FULL_FORWARD    1

/* ------------------- 开环模式（排查用，优先级最高） -------------------
 * 1 = 完全绕开速度环：把这四台电机的 enc_id 改成 ENC_NONE，
 *     速度环的任务就会跳过它们，然后直接写死一个占空比。
 *
 * 为什么需要它：IN1 上读到 0 V 有两种完全不同的原因，万用表分不出来——
 *   ① PWM 根本没启动（定时器/引脚/走线问题）
 *   ② PWM 启动了，但占空比算出来是 0（编码器/速度环/目标问题）
 * 开环模式下不给 PID 任何机会，CCR 是常量，可以把两件事分开。
 *
 * 用法：置 1 烧进去量 IN1
 *   量到 ≈1.65 V → 硬件通路是好的，问题在速度环/编码器/目标（回去看 enc、PID）
 *   量到 0 V     → PWM 没出来或走线断，跟 PID 无关
 * 排查完记得改回 0。 */
#define FT_OPENLOOP             0
#define FT_OPENLOOP_DUTY        500     /* 千分比，500 = 50% */

/* ------------------- 心跳模式（最容易先做的一条） -------------------
 * 1 = 只做心跳：四路方向脚（PC0~PC3）每秒一起翻转一次，PWM 一直是 0。
 *     板子上没有 PC13 LED，所以用万用表量方向脚代替看灯：
 *        量 PC0 对 GND，应看到 0 V ↔ 3.3 V 每秒来回变。
 *        电机不会动（占空比 0），可以放心接电机。
 *
 * 判读：
 *   来回变   → 固件在跑、任务在跑、Motor_InitAll 已经把方向脚配成输出
 *              （问题就落在 PWM/定时器这一层，看 PC6）
 *   一直不变 → 固件根本没跑到这里：烧录没成功 / HardFault / 任务没创建
 *
 * 排查顺序建议：先 FT_PROBE=1 确认"活着"，再 FT_OPENLOOP=1 看 PWM。
 * ---------------------------------------------------------------- */
#define FT_PROBE                0

#define FT_SINGLE_MS    3000u   /* 单轮满速保持多久 */
#define FT_ALL_MS       5000u   /* 四轮动作保持多久 */
#define FT_STOP_MS      2000u   /* 每次动作之间停多久 */
#define FT_LED_MS       500u    /* LED 翻转周期，确认任务在跑 */

/* 闭环模式下"前进"挡位（百分比，相对 CHASSIS_MAX_RPM=600）
 * 50 = 四轮统一追 300 rpm —— 实测 50% 占空比左右侧分别能跑到 ~300 / ~400 rpm，
 * 这个目标四路都够得着，PID 才有余量把快的压下来。
 * 别一上来填 100：600 rpm 已经贴着极限，够不着的路只能顶满占空比，
 * 四轮照样拉开差距，看不出"被拉平"的效果。 */
#define FT_FWD_PERCENT  50

/* 满速目标：CHASSIS_MAX_RPM 就是这套代码的 100% */
#define FT_RPM_MAX      ((float)CHASSIS_MAX_RPM)

/* ==========================================================================
 * 二、对外可见的观测变量
 * ==========================================================================*/

volatile int32_t g_ft_step   = 0;
volatile int32_t g_ft_target = 0;
volatile float   g_ft_rpm[MOTOR_NUM];
volatile int32_t g_ft_duty[MOTOR_NUM];

/* ==========================================================================
 * 三、内部实现
 * ==========================================================================*/

void MotorFullTest_Snapshot(void)
{
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        g_ft_rpm[i]  = Motor_GetRpm(i);       /* 滤波后的实测转速 */
        g_ft_duty[i] = Motor_GetSpeed(i);     /* 当前实际占空比 */
    }
}

static void ft_led_init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   /* 先灭（多数板子低电平点亮） */
}

/* 保持 ms 毫秒：期间只做采样 + 闪灯，绝不再碰底盘指令 */
static void ft_hold(uint32_t ms)
{
    uint32_t t0  = HAL_GetTick();
    uint32_t led = t0;

    while (HAL_GetTick() - t0 < ms) {
        MotorFullTest_Snapshot();

        if (HAL_GetTick() - led >= FT_LED_MS) {
            led = HAL_GetTick();
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }
        osDelay(20);
    }
}

/* 只在"完整序列"模式里用到 */
#if !FT_ONLY_FULL_FORWARD && !FT_OPENLOOP

/* 只让第 i 路满速，其余三路停住。
 * 顺序不能反：chassisSetVelocity 会把四路全部重算一遍。 */
static void ft_one_wheel(uint8_t i)
{
    chassisSetVelocity(0, 0, 0);
    Motor_SetRpm(i, FT_RPM_MAX);
    g_ft_target = (int32_t)FT_RPM_MAX;
}

#endif  /* !FT_ONLY_FULL_FORWARD && !FT_OPENLOOP */

/* 四轮一起：front 前后（%），circle 旋转（%，正=顺时针） */
#if !FT_PROBE && !FT_OPENLOOP
static void ft_all(int front, int circle)
{
    chassisSetVelocity(front, 0, circle);
    g_ft_target = (int32_t)FT_RPM_MAX;
}
#endif

/* ==========================================================================
 * 四、任务主体
 * ==========================================================================*/

void MotorFullTest_Task(void *argument)
{
    (void)argument;

    ft_led_init();

/* 心跳模式优先级最高：先确认固件在跑，再谈 PWM */
#if FT_PROBE
    g_ft_step = 98;

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        Motor_SetDuty(&g_motor[i], 0);      /* 占空比锁 0，电机不动 */
    }

    for (;;) {
        static uint8_t lv = 0;
        lv ^= 1u;
        for (uint8_t i = 0; i < MOTOR_NUM; i++) {
            HAL_GPIO_WritePin(g_motor[i].dir_port, g_motor[i].dir_pin,
                              lv ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
        osDelay(500);                        /* 万用表好读，1 Hz */
    }

#elif FT_OPENLOOP
    /* ---- 开环：屏蔽速度环，直接写死占空比 ----
     * enc_id 改成 ENC_NONE 之后，测速任务里的 Motor_SpeedLoop() 会直接跳过
     * 这些电机，所以我们写进去的 CCR 不会被 PID 覆盖掉。 */
    g_ft_step = 99;
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        g_motor[i].enc_id = ENC_NONE;
        Motor_SetDuty(&g_motor[i], FT_OPENLOOP_DUTY);
        g_ft_duty[i] = FT_OPENLOOP_DUTY;
    }
    g_ft_target = FT_OPENLOOP_DUTY;

    for (;;) {
        ft_hold(1000);          /* 只闪灯，不再改任何输出 */
    }

#elif FT_ONLY_FULL_FORWARD
    /* ---- 简版：四轮同一个目标转速一直跑（走速度环） ---- */
    g_ft_step = 50;
    ft_all(FT_FWD_PERCENT, 0);

    for (;;) {
        ft_hold(1000);
    }
#else
    for (;;) {
        /* ---- ① 逐轮满速：哪一路还有问题，一眼就看出来 ---- */
        for (uint8_t i = 0; i < MOTOR_NUM; i++) {
            g_ft_step = 1 + i;
            ft_one_wheel(i);
            ft_hold(FT_SINGLE_MS);

            chassisSetVelocity(0, 0, 0);
            g_ft_target = 0;
            ft_hold(500);
        }

        /* ---- ② 四轮满速前进 ---- */
        g_ft_step = 5;
        ft_all(100, 0);
        ft_hold(FT_ALL_MS);

        /* ---- ③ 停 ---- */
        g_ft_step = 6;
        chassisSetVelocity(0, 0, 0);
        g_ft_target = 0;
        ft_hold(FT_STOP_MS);

        /* ---- ④ 四轮满速后退 ---- */
        g_ft_step = 7;
        chassisSetVelocity(-100, 0, 0);
        g_ft_target = -(int32_t)FT_RPM_MAX;
        ft_hold(FT_ALL_MS);

        /* ---- ⑤ 停 ---- */
        g_ft_step = 8;
        chassisSetVelocity(0, 0, 0);
        g_ft_target = 0;
        ft_hold(FT_STOP_MS);

        /* ---- ⑥ 原地满速左转（正数 = 顺时针，实测确认方向） ---- */
        g_ft_step = 9;
        ft_all(0, 100);
        ft_hold(FT_ALL_MS);

        /* ---- ⑦ 停 ---- */
        g_ft_step = 10;
        chassisSetVelocity(0, 0, 0);
        ft_hold(FT_STOP_MS);

        /* ---- ⑧ 原地满速右转 ---- */
        g_ft_step = 11;
        ft_all(0, -100);
        ft_hold(FT_ALL_MS);

        /* ---- ⑨ 停，回到 ① ---- */
        g_ft_step = 12;
        chassisSetVelocity(0, 0, 0);
        g_ft_target = 0;
        ft_hold(FT_STOP_MS);
    }
#endif
}
