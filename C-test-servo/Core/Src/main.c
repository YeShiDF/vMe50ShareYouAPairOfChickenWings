/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "servo_app.h"
#include "arm.h"
#include "bsp_debug_uart.h"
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
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
  uint32_t t0 = HAL_GetTick();

  /* 直接写 DR：绕开 HAL 状态机。
     之前用 HAL_UART_Transmit，遇到 ORE 会直接返回错误，printf 的字节被吞掉，
     屏幕上就会出现乱码方框或者整行消失。 */
  while ((UART5->SR & USART_SR_TXE) == 0U)
  {
    if ((HAL_GetTick() - t0) > 5U)
    {
      return ch;                 /* 串口卡住就不死等，宁可丢一个字节 */
    }
  }
  UART5->DR = (uint8_t)ch;
  return ch;
}

/* 不经过 printf 的调试输出：直接写 UART5->DR */
static void dbg_str(const char *s)
{
  while (*s != '\0')
  {
    uint32_t t0 = HAL_GetTick();
    while ((UART5->SR & USART_SR_TXE) == 0U)//SR状态寄存器，TXE发送寄存器
    {
      if ((HAL_GetTick() - t0) > 5U) { break; }
    }
    UART5->DR = (uint8_t)(*s++);//数据寄存器，存入下一个字符
  }
}

static void dbg_num(const char *tag, uint8_t v)
{
  char    b[8];
  uint8_t n = 0U;

  while (*tag != '\0') { b[n++] = *tag++; }
  b[n++] = (char)('0' + (v % 10U));
  b[n++] = '\r';
  b[n++] = '\n';
  b[n]   = '\0';
  dbg_str(b);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  setvbuf(stdout, NULL, _IONBF, 0);
  DebugUart_Init();
  printf("hello world\r\n");

  /* ★ 必须在 DebugUart_Init() 之后才打印，否则字节直接丢掉 */
  ServoApp_Init(&huart3);   /* 舵机总线：USART3 半双工，PB10 */
  Arm_Init();               /* 关节表就位，四颗摆到开机姿态 */

  dbg_str("S\r\n");
  dbg_num("P1=", (uint8_t)BusServo_Ping(1U));
  dbg_num("P2=", (uint8_t)BusServo_Ping(2U));
  dbg_num("P3=", (uint8_t)BusServo_Ping(3U));
  dbg_num("P4=", (uint8_t)BusServo_Ping(4U));
  dbg_str("E\r\n");

  /* === 链路质量自检：对 001 连发 100 次 PRAD，统计成功率 === */
  {
    uint16_t ok = 0U;
    int16_t  v  = 0;
    uint8_t  k;
    for (k = 0U; k < 100U; k++)
    {
      if (BusServo_ReadPwm(1U, &v) == BUS_SERVO_OK) { ok++; }
    }
    printf("PRAD ok %u/100, last=%d\r\n", (unsigned)ok, (int)v);
  }


  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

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

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 真正的工作循环在 StartDefaultTask（USER CODE 5），这里不会被执行 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* 中断和回调都搬到 User/bsp/bsp_debug_uart.c 了 */
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  uint32_t tick = HAL_GetTick();
  uint32_t beat = HAL_GetTick();

  for(;;)
  {
    uint8_t c;

    /* ---------------- 1. 取指令：队列里有几个就处理几个 ---------------- */
    while (DebugUart_GetByte(&c))
    {
      printf("got %02X\r\n", c);

      if ((c >= 0xF1u) && (c <= 0xF8u))
      {
        /* F1..F8：设置 1 号（底座）工作模式 */
        uint8_t m = (uint8_t)(c - 0xF0u);
        (void)BusServo_SetMode(1u, m);
        printf("ID1 mode = %u\r\n", (unsigned)m);
      }
      else if ((c >= 0xC1u) && (c <= 0xC4u))
      {
        uint8_t sid = (uint8_t)(c - 0xC0u);
        int16_t pos = -1;
        if (BusServo_ReadPwm(sid, &pos) == BUS_SERVO_OK)
        {
          printf("ID %u pos = %d\r\n", (unsigned)sid, (int)pos);
        }
        else
        {
          printf("ID %u read fail\r\n", (unsigned)sid);
        }
      }
      else if ((c >= 0xD1u) && (c <= 0xD4u))
      {
        uint8_t sid = (uint8_t)(c - 0xD0u);
        (void)BusServo_Release(sid);
        printf("ID %u released, then send E%u\r\n", (unsigned)sid, (unsigned)sid);
      }
      else if ((c >= 0xE1u) && (c <= 0xE4u))
      {
        uint8_t sid = (uint8_t)(c - 0xE0u);
        (void)BusServo_Restore(sid);
        printf("ID %u restored\r\n", (unsigned)sid);
      }
      else
      {
        Arm_Cmd(c);
        printf("  B=%d S=%d E=%d G=%d\r\n",
               (int)Arm_GetAngle(0U), (int)Arm_GetAngle(1U),
               (int)Arm_GetAngle(2U), (int)Arm_GetAngle(3U));
      }
    }

    /* ---------------- 2. 10ms 周期任务 ---------------- */
    if ((HAL_GetTick() - tick) >= 10U)
    {
      tick += 10U;                 /* 累加而不是重新取，周期才不漂 */
      Arm_Task();
      ServoApp_Task();
    }

    /* ---------------- 3. 1s 心跳 ---------------- */
    if ((HAL_GetTick() - beat) >= 1000U)
    {
      beat = HAL_GetTick();
      printf("alive %lu\r\n", (unsigned long)beat);
    }

    osDelay(1);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
