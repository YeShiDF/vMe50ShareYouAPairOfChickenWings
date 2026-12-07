/**
  ******************************************************************************
  * @file    motor_full_test.h
  * @brief   全速测试：走完整驱动库链路（底盘解算 → 速度环 → PWM → 编码器）
  ******************************************************************************
  * 和 chassis_test.c 的区别：
  *   chassis_test.c   绕过驱动库，直接写 TIM8 的 CCR，只验证"硬件通不通"。
  *   本文件           走完整链路：chassisSetVelocity → Motor_SetRpm → PID 速度环
  *                    → 占空比，同时验证编码器测速和 PID 是否工作。
  *
  * 使用前提（缺一条都跑不起来）：
  *   1. main.c 里 CHASSIS_TEST_ENABLE 必须是 0，
  *      否则被阻塞式自检挡住，调度器都不会启动。
  *   2. main.c 必须在 osKernelStart() 之前调用：
  *          Encoder_InitAll();
  *          Motor_InitAll();
  *          chassisInit();
  *   3. freertos.c 的 USER CODE BEGIN RTOS_THREADS 里创建本任务：
  *          static const osThreadAttr_t ftAttr = {
  *              .name = "motorFullTest", .stack_size = 256 * 4,
  *              .priority = (osPriority_t) osPriorityBelowNormal };
  *          osThreadNew(MotorFullTest_Task, NULL, &ftAttr);
  *
  * 观测：轮子本身 + 调试器 Watch 下面四个全局变量
  *   g_ft_step      当前步骤号（1~4 单轮，5 前进，7 后退，9 左转，11 右转）
  *   g_ft_target    当前目标转速（rpm）
  *   g_ft_rpm[4]    四轮实测转速（rpm）
  *   g_ft_duty[4]   四轮实际占空比（千分比，±1000）
  ******************************************************************************
  */

#ifndef MOTOR_FULL_TEST_H
#define MOTOR_FULL_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/* 任务入口：永不返回，由 freertos.c 创建 */
void MotorFullTest_Task(void *argument);

/* 把四轮的转速/占空比抓一份到全局变量，供调试器看 */
void MotorFullTest_Snapshot(void);

extern volatile int32_t g_ft_step;      /* 当前步骤号 */
extern volatile int32_t g_ft_target;    /* 当前目标转速 rpm */
extern volatile float   g_ft_rpm[4];    /* 四轮实测转速 */
extern volatile int32_t g_ft_duty[4];   /* 四轮实际占空比 */

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_FULL_TEST_H */
