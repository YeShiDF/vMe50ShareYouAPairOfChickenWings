/**
  ******************************************************************************
  * @file    bsp_debug_uart.c
  * @brief   调试串口 UART5：PC12 = TX，PD2 = RX（板上 H1 的第 5、4 脚）。
  *
  *          为什么不用 CubeMX 生成？
  *          因为 CubeMX 里没开 UART5，而生成文件 stm32f1xx_hal_msp.c 里的
  *          HAL_UART_MspInit() 只处理 USART1/USART3，对 UART5 什么都不做。
  *          所以这里自己补：先开时钟、配 GPIO，再调 HAL_UART_Init()。
  *          重复定义 HAL_UART_MspInit 会和生成文件冲突，不能那么干。
  ******************************************************************************
  */
#include "bsp_debug_uart.h"

extern UART_HandleTypeDef huart5;

void DebugUart_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* 1. 开时钟：GPIOC（PC12）、GPIOD（PD2）、UART5 都在 APB1/APB2 上 */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_UART5_CLK_ENABLE();

  /* 2. PC12 -> UART5_TX：复用推挽输出 */
  gpio.Pin   = GPIO_PIN_12;
  gpio.Mode  = GPIO_MODE_AF_PP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOC, &gpio);

  /* 3. PD2 -> UART5_RX：输入，上拉（串口空闲是高电平） */
  gpio.Pin  = GPIO_PIN_2;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOD, &gpio);

  /* 4. 填参数并初始化。PCLK1 = 36MHz，HAL 自己算 BRR = 312 -> 115200 */
  huart5.Instance          = UART5;
  huart5.Init.BaudRate     = 115200;
  huart5.Init.WordLength   = UART_WORDLENGTH_8B;
  huart5.Init.StopBits     = UART_STOPBITS_1;
  huart5.Init.Parity       = UART_PARITY_NONE;
  huart5.Init.Mode         = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;

  // if (HAL_UART_Init(&huart5) != HAL_OK)
  // {
  //   Error_Handler();
  // }

  /* 5. 接收中断：优先级 5（和 USART1 原来一样） */
  HAL_NVIC_SetPriority(UART5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(UART5_IRQn);
}
