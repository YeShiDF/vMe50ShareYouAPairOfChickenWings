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
#include "line.h"         /* StartLineTask：循迹 */
#include "servo_app.h"    /* ServoApp_Task：舵机总线刷新（阻塞式，单独开任务） */
#include "chassis.h"      /* 上电自检用 */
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
static void ServoTaskEntry(void *argument);
static void LineTaskEntry(void *argument);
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
  /* ---- 舵机总线：必须单独一个任务 --------------------------------------
   * ServoApp_Task() 内部走 BusServo → BspUart_Send，用的是**阻塞** HAL_UART_Transmit，
   * 超时给到 800 ms。放进 10 ms 的测速环里会把 PID 节拍直接拖崩，所以单独放这里，
   * 优先级压到 Low：它慢一点没关系，但不能挡住 mtrGetSpd。 */
  static const osThreadAttr_t servoTask_attr = {
      .name       = "servo",
      .stack_size = 256 * 4,
      .priority   = (osPriority_t) osPriorityLow,
  };
  osThreadNew(ServoTaskEntry, NULL, &servoTask_attr);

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
 * @brief 舵机任务入口。ServoApp_Task() 内部是阻塞串口，所以单独一个任务、低优先级。
 */
static void ServoTaskEntry(void *argument)
{
  (void)argument;
  for (;;)
  {
    ServoApp_Task();     /* 目标没变时直接返回，不占总线 */
    osDelay(10);
  }
}

/**
 * @brief 循迹任务入口。StartLineTask() 是 void(void) 且内部自己死循环，
 *        这里只是把签名适配成 osThreadNew 要的 void(void*)。
 */
static void LineTaskEntry(void *argument)
{
  (void)argument;
  StartLineTask();       /* 内部 lineInit + lineClear + 死循环，不会返回 */
}

/* USER CODE END Application */

