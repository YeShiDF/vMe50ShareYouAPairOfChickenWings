/**
 ******************************************************************************
 * @file    chassis_bench.h
 * @brief   底盘能力台架测试（闭环）—— 为巡线调试做准备
 ******************************************************************************
 * 和 chassis_test.c 的分工：
 *   chassis_test.c  ── 阻塞式、开环，跑在 osKernelStart() 之前，只回答"通不通"
 *   chassis_bench.c ── 任务式、闭环，跑在调度器里，回答"准不准"
 *
 * 为什么必须是任务：定距、定角、直线保持都依赖 10 ms 速度环
 * （motorTask 里的 Motor_SpeedLoop）。在调度器之前跑，PID 根本不会执行，
 * 只能靠写死占空比，那就没法测"转 90 度停在哪"这种事。
 *
 * 开关：CHASSIS_BENCH_ENABLE
 *   1 = 上电自动跑测试（此时 freertos.c 不再创建 motor_full_test 的任务，
 *       两者互斥，否则两边都想控电机）
 *   0 = 关闭，恢复平时行为
 ******************************************************************************
 */

#ifndef F103C8TX_CHASSIS_BENCH_H
#define F103C8TX_CHASSIS_BENCH_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- 总开关 ---------- */
#define CHASSIS_BENCH_ENABLE    1

/* 跑完一遍之后是否循环。0 = 跑一遍就停住（推荐，安全） */
#define CHASSIS_BENCH_LOOP      0

/**
 * @brief 台架测试任务入口（osThreadNew 的签名）
 * @note  依赖 main.c 里已经调用过 Encoder_InitAll / Motor_InitAll / chassisInit
 */
void ChassisBench_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* F103C8TX_CHASSIS_BENCH_H */
