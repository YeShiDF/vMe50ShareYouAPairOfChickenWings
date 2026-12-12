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
#include "motor_full_test.h"        /* 开环满速测试任务（CHASSIS_BENCH_ENABLE=0 时用） */
#include "chassis_bench.h"          /* 闭环底盘台架测试（含总开关 CHASSIS_BENCH_ENABLE） */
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
  .priority = (osPriority_t) osPriorityNormal,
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
  /* 两个测试任务互斥：它们都要控电机，同时开会互相抢目标（谁最后写谁赢），
   * 表现成"跑一半突然变成满速"。用同一个开关选择：
   *   chassis_bench.h 的 CHASSIS_BENCH_ENABLE = 1  -> 闭环台架测试
   *   = 0                                          -> 原来的开环满速测试 */
#if CHASSIS_BENCH_ENABLE
  static const osThreadAttr_t bench_attr = {
      .name       = "chassisBench",
      .stack_size = 384 * 4,       /* 1.5 KB：里面要 printf，栈不能省 */
      .priority   = (osPriority_t) osPriorityNormal,
  };
  osThreadNew(ChassisBench_Task, NULL, &bench_attr);
#else
  /* 全速测试任务：只负责按节奏给目标，速度环在 mtrGetSpd 里跑。
   * 优先级放低一档，保证 10 ms 的测速/PID 节拍不被它挤掉。
   * 栈 256 字（1 KB）：hold 里没有大数组，够用。 */
  static const osThreadAttr_t motorFullTest_attr = {
      .name       = "motorFullTest",
      .stack_size = 256 * 4,
      .priority   = (osPriority_t) osPriorityBelowNormal,
  };
  osThreadNew(MotorFullTest_Task, NULL, &motorFullTest_attr);
#endif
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
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

