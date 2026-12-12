/**
 ******************************************************************************
 * @file    chassis_bench.c
 * @brief   底盘能力台架测试（闭环，跑在 FreeRTOS 里）
 ******************************************************************************
 *
 * 为什么要有这个文件：
 *   巡线之前，底盘必须先证明它能把这几件事做准：
 *     · 四个轮子方向一致、单轮能正反转
 *     · 走 400 mm 就是 400 mm（定距）
 *     · 横移是横移，不是画弧
 *     · 转 90° 就是 90°（定角）
 *     · 直行 800 mm 不跑偏（直线保持）
 *   这些能力不达标，循迹调出来的 PID 全是白调 —— 你永远分不清是"底盘歪"
 *   还是"算法错"。所以先把底盘测明白。
 *
 * 为什么不阻塞在 main 里跑：
 *   定距/定角/直线保持全部依赖 10 ms 速度环（motorTask 的 Motor_SpeedLoop）。
 *   在 osKernelStart() 之前跑，PID 根本不会执行，只能写死占空比 ——
 *   那就没法回答"转 90 度停在哪"这种问题。所以这里做成任务。
 *
 * 输出：USART2，115200，8N1。全是整数，方便串口助手看。
 *
 * 里程/角度的算法：
 *   · 每路计数先乘 chassisWheelDir(i) 统一成"前进为正"
 *     （右侧电机是反向驱动的，不乘符号四路会互相抵消）
 *   · 行程 = 四路平均 × ENC_MM_PER_COUNT
 *   · 角度 = 单轮行程 / (轮距/2)，弧度转角度
 *     轮距 CB_TRACK_MM 是唯一需要你量的常数，量准了定角才准
 ******************************************************************************
 */

#include "chassis_bench.h"

#if CHASSIS_BENCH_ENABLE

#include <stdio.h>

#include "cmsis_os2.h"
#include "main.h"
#include "chassis.h"
#include "motor.h"
#include "encoder.h"

/* ==========================================================================
 * 一、参数区 —— 一般只改这里
 * ==========================================================================*/

#define CB_WARMUP_MS        1500u   /* 上电先等一会儿，别一开机就窜 */
#define CB_RPM_DRIVE        300     /* 直行转速 */
#define CB_RPM_STRAFE       250     /* 横移转速（麦轮横移阻力大，别太快） */
#define CB_RPM_SPIN         200     /* 原地旋转转速 */

/* 左右轮中心距（mm）。定角精度的唯一来源，量一次：
 * 把两个前轮的中心点量出来，左右相减。填不准 → 转 90° 会变成 85° 或 95°。 */
#define CB_TRACK_MM         320.0f

#define CB_POLL_MS          10u     /* 轮询周期，跟速度环同频 */
#define CB_SETTLE_MS        350u    /* 停之后等车滑行停稳 */
#define CB_TIMEOUT_MS       8000u   /* 单个动作超时，防止顶住墙还在那儿使劲 */

/* 直线保持：每 CB_HEAD_K 个计数差修正 1% 的旋转量；上限 ±CB_HEAD_MAX% */
#define CB_HEAD_K           90
#define CB_HEAD_MAX         10
#define CB_HEAD_PERIOD_MS   400u    /* 修正周期。太密会不停复位 PID 积分 */

#define CB_STRAIGHT_MM      400
#define CB_STRAFE_MM        300
#define CB_HOLD_MM          800     /* 直线保持测试的行程 */

/* ==========================================================================
 * 二、里程计（全部基于四路编码器）
 * ==========================================================================*/

static int32_t s_base[4];       /* 每个动作开始时的计数基准 */

static void cb_snap(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        s_base[i] = Motor_GetCount(i);
    }
}

/* 单路增量，已按"前进为正"归一 */
static int32_t cb_delta(int i)
{
    return (int32_t)chassisWheelDir(i) * (Motor_GetCount(i) - s_base[i]);
}

/* 左侧两轮 / 右侧两轮的累计计数（前进为正） */
static int32_t cb_left_cnt(void)
{
    return cb_delta(leftFront) + cb_delta(leftBack);
}
static int32_t cb_right_cnt(void)
{
    return cb_delta(rightFront) + cb_delta(rightBack);
}

/* 四轮平均行程，前进为正（mm） */
static int32_t cb_dist_mm(void)
{
    int32_t s = 0;
    for (int i = 0; i < MOTOR_NUM; i++) s += cb_delta(i);
    return (int32_t)((float)s * 0.25f * ENC_MM_PER_COUNT);
}

/* 四轮平均行程的绝对值（横移用，横移时前进量本来就是 0） */
static int32_t cb_travel_mm(void)
{
    int32_t s = 0;
    for (int i = 0; i < MOTOR_NUM; i++) {
        int32_t d = cb_delta(i);
        s += (d < 0) ? -d : d;
    }
    return (int32_t)((float)s * 0.25f * ENC_MM_PER_COUNT);
}

/* 已经转过的角度（绝对值，度）。正反都取绝对值，方向由调用者记着 */
static int32_t cb_angle_deg(void)
{
    float travel = (float)cb_travel_mm();
    return (int32_t)(travel / (CB_TRACK_MM * 0.5f) * 57.29578f);
}

/* ==========================================================================
 * 三、基础动作
 * ==========================================================================*/

static int cb_pct(int rpm)
{
    int p = rpm * 100 / CHASSIS_MAX_RPM;
    if (p >  100) p =  100;
    if (p < -100) p = -100;
    return p;
}

static void cb_halt(void)
{
    chassisClear();             /* 三个分量清零 → 四轮目标 0 */
}

/**
 * @brief 直行指定距离（可带直线保持）
 * @param mm   正 = 前进，负 = 后退
 * @param hold 1 = 用左右行程差做纠偏
 * @return 实际走的距离（mm）
 */
static int32_t cb_run(int32_t mm, int rpm, int hold)
{
    int      pct   = cb_pct(rpm);
    uint32_t t0    = HAL_GetTick();
    uint32_t t_cor = 0;
    int32_t  l0 = 0, r0 = 0;
    int      last_corr = 0;
    int      timedout  = 0;

    cb_snap();
    if (hold) { l0 = cb_left_cnt(); r0 = cb_right_cnt(); }

    chassisSetSpdFront(pct);

    for (;;) {
        osDelay(CB_POLL_MS);

        int32_t d = cb_dist_mm();
        if ((mm >= 0 && d >=  mm) || (mm < 0 && d <= mm)) break;

        if (HAL_GetTick() - t0 > CB_TIMEOUT_MS) { timedout = 1; break; }

        if (hold && (HAL_GetTick() - t_cor) >= CB_HEAD_PERIOD_MS) {
            t_cor = HAL_GetTick();

            /* 左侧走得多 → 车头被推向右 → 要往左修，所以取负号 */
            int32_t err  = (cb_left_cnt() - l0) - (cb_right_cnt() - r0);
            int     corr = (int)(-err / CB_HEAD_K);
            if (corr >  CB_HEAD_MAX) corr =  CB_HEAD_MAX;
            if (corr < -CB_HEAD_MAX) corr = -CB_HEAD_MAX;

            if (corr != last_corr) {          /* 只在下发值变化时才调，避免复位 PID 积分 */
                last_corr = corr;
                chassisSetVelocity(pct, 0, corr);
            }
        }
    }

    cb_halt();
    osDelay(CB_SETTLE_MS);

    if (timedout) printf("    !!! 超时（可能顶住了什么东西）\r\n");
    return cb_dist_mm();
}

/**
 * @brief 横移指定距离
 * @param mm 正 = 指令方向（车是否真的往左，只能靠眼睛看）
 */
static int32_t cb_strafe(int32_t mm, int rpm)
{
    int      pct = cb_pct(rpm);
    int32_t  want = (mm >= 0) ? mm : -mm;
    uint32_t t0  = HAL_GetTick();
    int      timedout = 0;

    cb_snap();
    chassisSetVelocity(0, (mm >= 0) ? pct : -pct, 0);

    for (;;) {
        osDelay(CB_POLL_MS);
        if (cb_travel_mm() >= want) break;
        if (HAL_GetTick() - t0 > CB_TIMEOUT_MS) { timedout = 1; break; }
    }

    cb_halt();
    osDelay(CB_SETTLE_MS);

    if (timedout) printf("    !!! 超时\r\n");
    return cb_travel_mm();
}

/**
 * @brief 原地定角旋转
 * @param deg 正 = 顺时针（左轮前进、右轮后退），负 = 逆时针
 * @return 实测转过的角度（按指令方向取正）
 */
static int32_t cb_spin(int32_t deg, int rpm)
{
    int      pct  = cb_pct(rpm);
    int      dir  = (deg >= 0) ? 1 : -1;
    int32_t  want = (deg >= 0) ? deg : -deg;
    uint32_t t0   = HAL_GetTick();
    int      timedout = 0;

    cb_snap();

    for (;;) {
        int32_t now    = cb_angle_deg();
        int32_t remain = want - now;

        if (remain <= 2) break;               /* 留 2° 余量，剩下的靠滑行 */
        if (HAL_GetTick() - t0 > CB_TIMEOUT_MS) { timedout = 1; break; }

        /* 越接近目标越慢，减少惯性过冲 */
        int p = (remain > 30) ? pct
              : (remain > 10) ? (pct * 2) / 3
                              : (pct / 3);
        if (p < 1) p = 1;

        chassisSetVelocity(0, 0, dir * p);
        osDelay(CB_POLL_MS);
    }

    cb_halt();
    osDelay(CB_SETTLE_MS);

    int32_t got = cb_angle_deg();
    if (timedout) printf("    !!! 超时\r\n");
    return got * dir;
}

/* ==========================================================================
 * 四、测试项
 * ==========================================================================*/

/* ① 单轮正反转：方向 + 编码器 + 闭环，一次看四路 */
static void cb_test_wheels(void)
{
    printf("[1] 单轮检查  +-150rpm\r\n");

    for (int i = 0; i < MOTOR_NUM; i++) {
        /* 正数 = 该轮把车往前推，靠 chassisWheelDir 翻译成各轮的实际极性 */
        Motor_SetRpm(i, (float)(chassisWheelDir(i) * 150));
        osDelay(600);
        int32_t fwd_rpm = (int32_t)Motor_GetRpm(i) * chassisWheelDir(i);
        Motor_SetRpm(i, 0);
        osDelay(350);

        Motor_SetRpm(i, (float)(-chassisWheelDir(i) * 150));
        osDelay(600);
        int32_t rev_rpm = (int32_t)Motor_GetRpm(i) * chassisWheelDir(i);
        Motor_SetRpm(i, 0);
        osDelay(350);

        printf("    ch%d  前进=%4d rpm   后退=%4d rpm\r\n",
               i, (int)fwd_rpm, (int)rev_rpm);
    }

    cb_snap();
}

/* ② 定距直行 + 直线保持 */
static void cb_test_straight(void)
{
    int32_t d = cb_run(CB_STRAIGHT_MM, CB_RPM_DRIVE, 1);
    int32_t drift = cb_left_cnt() - cb_right_cnt();
    printf("[2] 直行 %dmm -> 实测 %dmm  左右计数差=%d\r\n",
           CB_STRAIGHT_MM, (int)d, (int)drift);
}

/* ③ 后退（不纠偏，看左右是否对称） */
static void cb_test_back(void)
{
    int32_t d = cb_run(-CB_STRAIGHT_MM, CB_RPM_DRIVE, 0);
    int32_t drift = cb_left_cnt() - cb_right_cnt();
    printf("[3] 后退 %dmm -> 实测 %dmm  左右计数差=%d\r\n",
           CB_STRAIGHT_MM, (int)d, (int)drift);
}

/* ④ 全向横移：左、右各一次 */
static void cb_test_strafe(void)
{
    int32_t d = cb_strafe(CB_STRAFE_MM, CB_RPM_STRAFE);
    printf("[4] 横移 +%d（指令方向 A）-> 单轮行程 %dmm\r\n", CB_STRAFE_MM, (int)d);

    d = cb_strafe(-CB_STRAFE_MM, CB_RPM_STRAFE);
    printf("    横移 -%d（指令方向 B）-> 单轮行程 %dmm\r\n", CB_STRAFE_MM, (int)d);
}

/* ⑤ 定角原地旋转 */
static void cb_test_spin(void)
{
    int32_t a;

    a = cb_spin(90, CB_RPM_SPIN);
    printf("[5] 顺时针  90° -> 实测 %d°\r\n", (int)a);

    a = cb_spin(-90, CB_RPM_SPIN);
    printf("    逆时针  90° -> 实测 %d°\r\n", (int)a);

    a = cb_spin(360, CB_RPM_SPIN);
    printf("    顺时针 360° -> 实测 %d°  (误差 = 累积漂移)\r\n", (int)a);
}

/* ⑥ 弧线：边走边转（巡线里过弯就是这种混合动作） */
static void cb_test_arc(void)
{
    uint32_t t0 = HAL_GetTick();

    cb_snap();
    chassisSetVelocity(30, 0, 20);      /* 前进 30% + 顺时针 20% */

    while (cb_angle_deg() < 90 && (HAL_GetTick() - t0) < 5000u) {
        osDelay(CB_POLL_MS);
    }
    cb_halt();
    osDelay(CB_SETTLE_MS);

    printf("[6] 弧线（前进30%+转20%）-> 转角 %d°  行程 %dmm\r\n",
           (int)cb_angle_deg(), (int)cb_dist_mm());
}

/* ⑦ 速度阶跃：看速度环的响应和稳态误差 */
static void cb_test_step(void)
{
    static const int steps[] = {100, 200, 300, 400, 0};

    printf("[7] 速度阶跃\r\n");

    for (unsigned k = 0; k < sizeof(steps) / sizeof(steps[0]); k++) {
        chassisSetSpdFront(cb_pct(steps[k]));
        osDelay(900);                    /* 给 900 ms 让积分站住 */

        int sum = 0;
        for (int i = 0; i < MOTOR_NUM; i++) {
            float r = Motor_GetRpm(i);
            if (r < 0.0f) r = -r;
            sum += (int)r;
        }
        printf("    目标 %3d rpm -> 四轮平均 %3d rpm\r\n", steps[k], sum / MOTOR_NUM);
    }
}

/* ==========================================================================
 * 五、任务主体
 * ==========================================================================*/

void ChassisBench_Task(void *argument)
{
    (void)argument;

    osDelay(CB_WARMUP_MS);

    printf("\r\n");
    printf("=================================\r\n");
    printf("  chassis bench  (闭环)\r\n");
    printf("  轮距 %dmm   每格 %d/1000 mm\r\n",
           (int)CB_TRACK_MM, (int)(ENC_MM_PER_COUNT * 1000.0f));
    printf("  目标转速 %d / 横移 %d / 旋转 %d rpm\r\n",
           CB_RPM_DRIVE, CB_RPM_STRAFE, CB_RPM_SPIN);
    printf("=================================\r\n");

    for (int round = 0; ; round++) {
        printf("\r\n---------- round %d ----------\r\n", round + 1);

        cb_test_wheels();
        cb_test_straight();
        cb_test_back();
        cb_test_strafe();
        cb_test_spin();
        cb_test_arc();
        cb_test_step();

        printf("---------- round %d 结束，车已停 ----------\r\n", round + 1);

#if !CHASSIS_BENCH_LOOP
        break;
#endif
        osDelay(2000);
    }

    printf("\r\n全部完成。车保持静止，复位才重新开始。\r\n");

    /* 停在这里，绝不再碰电机 —— 避免"跑完自己溜走" */
    for (;;) {
        cb_halt();
        osDelay(1000);
    }
}

#endif /* CHASSIS_BENCH_ENABLE */
