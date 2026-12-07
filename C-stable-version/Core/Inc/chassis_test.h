/**
  ******************************************************************************
  * @file    chassis_test.h
  * @brief   底盘硬件自检（自包含，不依赖 motor.c / chassis.c）
  ******************************************************************************
  * 用法：
  *   1. 把 chassis_test.c 加入工程（IAR 里右键 Add → Add Files；
  *      CMake 工程会自动 GLOB，无需操作）
  *   2. 在 main.c 的 USER CODE BEGIN 2 里加一行：
  *          ChassisTest_Run();
  *      （这一行之后不会再返回，调度器不会启动，属正常现象）
  *   3. 烧录，看四个轮子按顺序动作；配合调试器看 g_test_* 变量
  *
  * 测试顺序：
  *   ① 四轮正转 30%  2s      看四个轮子是不是都往前
  *   ② 停            1s
  *   ③ 四轮反转 30%  2s      验证方向脚
  *   ④ 停            1s
  *   ⑤ 单轮巡检      每轮 1.5s  定位接线（第几个轮子不动就是那一路的问题）
  *   ⑥ 原地转        1.5s      左正右反
  *   循环
  ******************************************************************************
  */

#ifndef CHASSIS_TEST_H
#define CHASSIS_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/* 阻塞式运行，不会返回。必须在 osKernelStart() 之前调用 */
void ChassisTest_Run(void);

/* ---------------- 电机口诊断模式的可调变量 ----------------
 * chassis_test.c 顶部 TEST_PORT_DIAG = 1 时启用，此时 ChassisTest_Run()
 * 只驱动"当前选中"的一路，其余三路保持 0，方便用万用表逐个口测量。
 *
 * 自动轮询（DIAG_AUTO = 1）：每 10s 换一路，LED 闪 (通道号+1) 下。
 *
 * 手动模式（DIAG_AUTO = 0）：在调试器 Watch 里改下面几个，继续运行即生效：
 *   g_diag_ch   = -1 全停 / 0~3 只驱动这一路
 *   g_diag_duty = -1000~+1000（千分比）
 *   g_diag_dir  = 0 强制正转 / 1 强制反转（想单独验证方向脚时用）
 *   g_diag_live 每 20ms +1，一直在涨说明程序没卡死
 * ------------------------------------------------------------ */
extern volatile int32_t g_diag_ch;
extern volatile int32_t g_diag_duty;
extern volatile int32_t g_diag_dir;
extern volatile int32_t g_diag_live;

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_TEST_H */
