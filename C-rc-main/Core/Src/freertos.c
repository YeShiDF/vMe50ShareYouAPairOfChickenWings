/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "cmd.h"          /* 遥控指令接收模块（自带任务创建） */
#include "line/line.h"     /* StartLineTask：循迹 */
#include "chassis.h"      /* 上电自检用 */
#include "arm.h"          /* Arm_Loop：机械臂处理 */
#include "pc_link.h"      /* PcLink_Loop：PC 透传 */
#include "log.h"          /* logInit：DMA 日志任务（USE_DMA_DEBUG=1 时才真正建任务） */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for mtrGetSpd */
osThreadId_t mtrGetSpdHandle;
const osThreadAttr_t mtrGetSpd_attributes = {
  .name = "mtrGetSpd",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void LineTaskEntry(void *argument);
static void ArmTaskEntry(void *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
extern void StartTaskMtrGetSpd(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* 指令接收模块自带任务，这里只调一次初始化。
   * 注意：必须在 osKernelInitialize() 之后（main.c 里就是先 Initialize 再调本函数）。 */
  (void)cmdInit();
  /* 机械臂 + PC 透传任务：Arm_Loop/PcLink_Loop 需要周期调用 */
  static const osThreadAttr_t armTask_attr = {
      .name       = "arm",
      .stack_size = 256 * 4,
      .priority   = (osPriority_t) osPriorityLow,
  };
  osThreadNew(ArmTaskEntry, NULL, &armTask_attr);
#if USE_DMA_DEBUG
  /* 日志 DMA 链路：给 huart5 挂 UART5_TX→DMA2_Channel1，并建日志泵任务。
   * 必须在 osKernelInitialize() 之后（osThreadNew/线程标志都依赖调度器已初始化），
   * 在 osKernelStart() 之前。启动前 main() 里打的日志此时还在环形缓冲里，
   * 等屏障任务第一次运行就会被泵出去。USE_DMA_DEBUG=0 时这里整段不编。 */
  logInit();
#endif
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of mtrGetSpd */
  mtrGetSpdHandle = osThreadNew(StartTaskMtrGetSpd, NULL, &mtrGetSpd_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* ---- 循迹：StartLineTask() 是 void(void) 且内部死循环，包一层入口 ---- */
  static const osThreadAttr_t lineTask_attr = {
      .name       = "line",
      .stack_size = 512 * 4,
      .priority   = (osPriority_t) osPriorityBelowNormal,
  };
  osThreadNew(LineTaskEntry, NULL, &lineTask_attr);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
/* 上电自检：四轮 25%（≈150 rpm）转 1.5 秒后自动停，用来确认电机链路。
 * 正式跑车请改成 0 —— 关掉之后上电轮子不动是正常的，要等遥控指令。
 * 2026-12-08：调试遥控期间先设 0。否则每次复位车都自己窜一下，
 * 很容易在接线/对码时突然冲出去。 */
#define APP_BOOT_SELFTEST   0

#if APP_BOOT_SELFTEST
  chassisSetVelocity(25, 0, 0);
  osDelay(1500);
  chassisSetVelocity(0, 0, 0);
#endif

  /* Infinite loop */
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/**
 * @brief 循迹任务入口。StartLineTask() 是 void(void) 且内部自己死循环，
 *        这里只是把签名适配成 osThreadNew 要的 void(void*)。
 */
static void LineTaskEntry(void *argument)
{
  (void)argument;
  StartLineTask();       /* 内部 lineInit + lineClear + 死循环，不会返回 */
}

/* 机械臂 + PC 透传任务入口：两个模块都要求"周期调用"的 Loop */
static void ArmTaskEntry(void *argument)
{
  (void)argument;
  for (;;)
  {
    Arm_Loop();          /* 处理指令队列、底座超时、限位检查 */
    PcLink_Loop();       /* PC( UART5 ) 透传到舵机总线 */
    osDelay(10);
  }
}

/* USER CODE END Application */

