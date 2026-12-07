/**
  ******************************************************************************
  * @file    chassis_test.c
  * @brief   底盘硬件自检：开环 PWM + 方向脚 + 编码器读数
  ******************************************************************************
  * 设计原则：
  *   1. 不依赖工程里任何底盘驱动，只用 HAL 和 tim.h 里的句柄；
  *   2. 所有"可能要改的硬件参数"都集中在本文件顶部；
  *   3. 不修改 CubeMX 生成的 tim.c / gpio.c，PWM 频率在运行时覆盖；
  *   4. 结果通过 g_test_* 全局变量暴露，调试器里 Watch 即可，不需要串口。
  ******************************************************************************
  */

#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "chassis_test.h"

/* ==========================================================================
 * 一、硬件参数 —— 只改这一段
 * ==========================================================================*/

/* PWM 用的定时器：本工程 TIM8(CH1~4)=PC6~PC9，TIM3(CH1~4)=PA6/PA7/PB0/PB1
 * 两个都是 4 通道，接哪组就填哪组。 */
#define PWM_USE_TIM8        1

/* 目标开关频率：72 MHz / (3599+1) = 20 kHz
 * CubeMX 里现在是 ARR=65535 → 只有 1.1 kHz，会啸叫、低速抖，这里直接覆盖 */
#define PWM_ARR             3599u

/* 方向脚电平：IN2 = 低 → 正转，IN2 = 高 → 反转
 * 如果实测反了，把这两个宏对调即可，不要改别的 */
#define DIR_LEVEL_FWD       GPIO_PIN_RESET
#define DIR_LEVEL_REV       GPIO_PIN_SET

/* 方向脚有没有接？
 *   1 = 已接（本文件会自己初始化这几个脚，不用在 CubeMX 里加）
 *   0 = 没接（只测正转，反转步骤会被跳过） */
#define TEST_USE_DIR        1

/* 板载 LED（PC13）用于指示程序还活着；没有 LED 就置 0 */
#define TEST_USE_LED        1

/* ------------------- 定点单轮模式（排查用） -------------------
 * 正常循环测试每一步只有 1.5~2 秒，万用表还没搭稳就切走了。
 * 把 TEST_HOLD_INDEX 设成 0~3，就只让那一个轮子以 TEST_HOLD_DUTY 一直转，
 * 其余三个保持 0，方便从容地量电压/看接线。
 *   -1 = 关闭（默认，走正常循环）
 *   排查顺序建议：0 → 1 → 2 → 3 各看一次
 * 调完记得改回 -1。 */
#define TEST_HOLD_INDEX     (-1)
#define TEST_HOLD_DUTY      300

/* ===================== 电机口诊断模式 =====================
 * 1 = 进入诊断模式（此时上面两个宏、下面的自动循环都不生效）
 * 0 = 关闭，走原来的循环测试
 *
 * 进诊断模式后，程序只驱动"当前选中的一路"，其余三路保持 0，
 * 方便用万用表量这一个口的 MCU 引脚、驱动 IN1、驱动输出、VM。
 *
 * 两种用法：
 *   A. 自动轮询（不用调试器）
 *      DIAG_AUTO = 1，每 DIAG_STEP_MS 换一路，0→1→2→3→0 循环。
 *      换路时 LED 会闪 (通道号+1) 下：
 *        闪 1 下 = 0 号（左前，PC6/PC0）
 *        闪 2 下 = 1 号（右前，PC7/PC1）
 *        闪 3 下 = 2 号（左后，PC8/PC2）
 *        闪 4 下 = 3 号（右后，PC9/PC3）
 *      看着灯闪几下就知道现在量的是哪一路。
 *   B. 手动指定（用调试器）
 *      DIAG_AUTO = 0，在 Watch 里改 g_diag_ch / g_diag_duty / g_diag_dir，
 *      改完点继续运行，10~20 ms 内生效，不用重新烧录。
 *
 * 注意：诊断模式下不再自动让四个轮子动，请架空车轮。
 * ========================================================= */
#define TEST_PORT_DIAG      1
#define DIAG_AUTO           1        /* 1 = 自动轮询，0 = 由调试器变量控制 */
#define DIAG_STEP_MS        10000u   /* 自动模式每路停留多久（给万用表留时间） */
#define DIAG_DUTY_DEF       300      /* 默认占空比（千分比） */

/* ==========================================================================
 * 二、四轮映射 —— 按实际接线核对
 * --------------------------------------------------------------------------
 *   下标 0 = 左前 LF，1 = 右前 RF，2 = 左后 LB，3 = 右后 RB
 *   方向脚现在是占位值（PB12~PB15），必须改成你板上真正接的脚
 * ==========================================================================*/

typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           ch;
    GPIO_TypeDef      *dir_port;
    uint16_t           dir_pin;
} wheel_t;

/* 方向脚按原理图 2026-11-21：4 片 AT8236 的 IN2 分别接 PC0 / PC1 / PC2 / PC3，
   与 TIM8_CH1~CH4 一一对应（CH1↔PC0，CH2↔PC1，CH3↔PC2，CH4↔PC3） */
#if PWM_USE_TIM8
static wheel_t s_wheel[4] = {
    { &htim8, TIM_CHANNEL_1, GPIOC, GPIO_PIN_0 },   /* 0 左前  PWM=PC6  DIR=PC0 */
    { &htim8, TIM_CHANNEL_2, GPIOC, GPIO_PIN_1 },   /* 1 右前  PWM=PC7  DIR=PC1 */
    { &htim8, TIM_CHANNEL_3, GPIOC, GPIO_PIN_2 },   /* 2 左后  PWM=PC8  DIR=PC2 */
    { &htim8, TIM_CHANNEL_4, GPIOC, GPIO_PIN_3 },   /* 3 右后  PWM=PC9  DIR=PC3 */
};
#else
static wheel_t s_wheel[4] = {
    { &htim3, TIM_CHANNEL_1, GPIOC, GPIO_PIN_0 },   /* 0 左前 PA6  */
    { &htim3, TIM_CHANNEL_2, GPIOC, GPIO_PIN_1 },   /* 1 右前 PA7  */
    { &htim3, TIM_CHANNEL_3, GPIOC, GPIO_PIN_2 },   /* 2 左后 PB0  */
    { &htim3, TIM_CHANNEL_4, GPIOC, GPIO_PIN_3 },   /* 3 右后 PB1  */
};
#endif

/* ==========================================================================
 * 三、调试变量（调试器 Watch 窗口里看这几个）
 * ==========================================================================*/

volatile int32_t g_test_step  = 0;   /* 当前测试步骤编号 */
volatile int32_t g_test_duty  = 0;   /* 最近一次下发的占空比（千分比） */
volatile int32_t g_test_enc   = 0;   /* TIM1 当前计数 */
volatile int32_t g_test_enc_d = 0;   /* 10ms 内的计数增量（正转为正） */

/* ---- 电机口诊断模式的可调变量（DIAG_AUTO=0 时在调试器里改这几个） ---- */
volatile int32_t g_diag_ch    = -1;              /* -1 = 全停，0~3 = 只驱动这一路 */
volatile int32_t g_diag_duty  = DIAG_DUTY_DEF;   /* 千分比，负数为反转 */
volatile int32_t g_diag_dir   = 0;               /* 0 = 强制正转(IN2低)，1 = 强制反转(IN2高) */
volatile int32_t g_diag_live  = 0;               /* 心跳，每 20ms +1，确认程序在跑 */

/* ==========================================================================
 * 四、内部实现
 * ==========================================================================*/

static void led_init(void)
{
#if TEST_USE_LED
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   /* 先灭 */
#endif
}

static void dir_init(void)
{
#if TEST_USE_DIR
    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    for (int i = 0; i < 4; i++) {
        g.Pin = s_wheel[i].dir_pin;
        HAL_GPIO_Init(s_wheel[i].dir_port, &g);
        HAL_GPIO_WritePin(s_wheel[i].dir_port, s_wheel[i].dir_pin, DIR_LEVEL_FWD);
    }
    /* PB 时钟在 MX_GPIO_Init 里已经开了；这里再开一次是幂等的 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
#endif
}

static void pwm_init(void)
{
    for (int i = 0; i < 4; i++) {
        __HAL_TIM_SET_PRESCALER(s_wheel[i].htim, 0);
        __HAL_TIM_SET_AUTORELOAD(s_wheel[i].htim, PWM_ARR);
        __HAL_TIM_SET_COMPARE(s_wheel[i].htim, s_wheel[i].ch, 0);   /* 先给 0，避免上电瞬间满速 */
        HAL_TIM_PWM_Start(s_wheel[i].htim, s_wheel[i].ch);          /* TIM8 是高级定时器，这里会顺带开 MOE */
    }
}

/* 给某个轮子设占空比：permille = -1000 ~ +1000，正数前进 */
static void wheel_set(int i, int16_t permille)
{
    int rev = (permille < 0);
    if (rev) permille = (int16_t)-permille;
    if (permille > 1000) permille = 1000;

#if TEST_USE_DIR
    HAL_GPIO_WritePin(s_wheel[i].dir_port, s_wheel[i].dir_pin,
                      rev ? DIR_LEVEL_REV : DIR_LEVEL_FWD);
#else
    if (rev) permille = 0;      /* 没接方向脚就只跑正转 */
#endif

    __HAL_TIM_SET_COMPARE(s_wheel[i].htim, s_wheel[i].ch,
                          (uint32_t)permille * (PWM_ARR + 1u) / 1000u);
    g_test_duty = permille;
}

static void all_stop(void)
{
    for (int i = 0; i < 4; i++) wheel_set(i, 0);
    g_test_duty = 0;
}

/* 读一次编码器，更新增量 */
static void enc_sample(void)
{
    static int16_t last = 0;
    int16_t now  = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
    g_test_enc   = now;
    g_test_enc_d = (int16_t)(now - last);     /* int16 差值自动处理回绕和方向 */
    last = now;
}

/* 运行 ms 毫秒，期间持续采样编码器并闪灯 */
static void run_ms(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t blink = 0;

    while (HAL_GetTick() - t0 < ms) {
        enc_sample();

#if TEST_USE_LED
        if (++blink >= 50) {                  /* 约 500ms 翻转一次，说明程序还活着 */
            blink = 0;
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }
#endif
        HAL_Delay(10);
    }
}

/* ==========================================================================
 * 四半、电机口诊断
 * ==========================================================================*/

/* 只驱动第 ch 路（其余三路强制 0），方向可以用 force_dir 单独指定。
 * ch = -1 表示四路全停。 */
static void port_apply(int ch, int duty, int force_dir)
{
    for (int i = 0; i < 4; i++) {
        int rev = 0, mag = 0;

        if (i == ch) {
            mag = (duty < 0) ? -duty : duty;
            if (mag > 1000) mag = 1000;
            rev = force_dir ? 1 : (duty < 0);
        }

#if TEST_USE_DIR
        HAL_GPIO_WritePin(s_wheel[i].dir_port, s_wheel[i].dir_pin,
                          rev ? DIR_LEVEL_REV : DIR_LEVEL_FWD);
#endif
        __HAL_TIM_SET_COMPARE(s_wheel[i].htim, s_wheel[i].ch,
                              (uint32_t)mag * (PWM_ARR + 1u) / 1000u);
    }
    g_diag_ch   = ch;
    g_diag_duty = duty;
    g_test_duty = (ch >= 0) ? duty : 0;
}

/* 闪 n 下，用来告诉人"现在测的是第几路" */
static void blink_n(int n)
{
#if TEST_USE_LED
    for (int i = 0; i < n; i++) {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* 点亮（多数板子低有效） */
        HAL_Delay(120);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);     /* 熄灭 */
        HAL_Delay(200);
    }
#endif
}

static void port_diag_loop(void)
{
    int      ch = -1, duty = 0, dir = 0;
    uint32_t t_switch = HAL_GetTick();

#if DIAG_AUTO
    /* 自动模式不用 duty/dir 这两个变量，显式忽略，避免 -Wunused-variable */
    (void)duty;
    (void)dir;

    /* 自动轮询：先停稳，再从 0 号开始 */
    port_apply(-1, 0, 0);
    t_switch -= DIAG_STEP_MS;         /* 让第一轮立刻切到 0 号 */
#endif

    for (;;) {
#if DIAG_AUTO
        uint32_t now = HAL_GetTick();
        if (now - t_switch >= DIAG_STEP_MS) {
            t_switch = now;
            ch = (ch + 1) % 4;                     /* -1→0→1→2→3→0… */
            port_apply(ch, DIAG_DUTY_DEF, 0);
            blink_n(ch + 1);                       /* 闪 (通道号+1) 下 */
        }
#else
        /* 手动模式：只在调试器改了变量时才重写寄存器 */
        if (ch != g_diag_ch || duty != g_diag_duty || dir != g_diag_dir) {
            ch   = g_diag_ch;
            duty = g_diag_duty;
            dir  = g_diag_dir;
            port_apply(ch, duty, dir);
        }
#endif
        g_diag_live++;
        HAL_Delay(20);
    }
}

/* ==========================================================================
 * 五、测试主流程
 * ==========================================================================*/

void ChassisTest_Run(void)
{
    led_init();
    dir_init();
    pwm_init();

    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    enc_sample();                              /* 丢掉第一拍的无效基准 */

#if TEST_PORT_DIAG
    /* ---- 电机口诊断：只驱动当前选中那一路，其余停住 ---- */
    port_diag_loop();                          /* 不返回 */
#endif

#if (TEST_HOLD_INDEX >= 0)
    /* ---- 定点单轮：只转一个，其余停住，一直保持 ---- */
    g_test_step = 100 + TEST_HOLD_INDEX;
    for (int i = 0; i < 4; i++)
        wheel_set(i, (i == TEST_HOLD_INDEX) ? TEST_HOLD_DUTY : 0);

    for (;;) {
        run_ms(5000);          /* 内部每 10ms 采样编码器、每 500ms 翻灯 */
    }
#endif

    for (;;) {
        /* ① 四轮正转 30% */
        g_test_step = 1;
        for (int i = 0; i < 4; i++) wheel_set(i, 1000);
        run_ms(2000);

        /* ② 停 */
        g_test_step = 2;
        all_stop();
        run_ms(1000);

        /* ③ 四轮反转 30% */
        g_test_step = 3;
        for (int i = 0; i < 4; i++) wheel_set(i, -1000);
        run_ms(2000);

        /* ④ 停 */
        g_test_step = 4;
        all_stop();
        run_ms(1000);

        /* ⑤ 单轮巡检：第几个不动，就是那一路的接线/PWM/方向脚问题 */
        for (int i = 0; i < 4; i++) {
            g_test_step = 10 + i;
            wheel_set(i, 250);
            run_ms(1500);
            wheel_set(i, 0);
            run_ms(500);
        }

        /* ⑥ 原地转：左侧正转 + 右侧反转 */
        g_test_step = 20;
        wheel_set(0,  300);   /* 左前 */
        wheel_set(1, -300);   /* 右前 */
        wheel_set(2,  300);   /* 左后 */
        wheel_set(3, -300);   /* 右后 */
        run_ms(1500);

        g_test_step = 21;
        all_stop();
        run_ms(1000);
    }
}
