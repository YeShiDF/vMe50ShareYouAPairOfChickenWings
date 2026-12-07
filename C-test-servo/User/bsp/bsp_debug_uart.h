/**
  ******************************************************************************
  * @file    bsp_debug_uart.h
  * @brief   调试串口：UART5（PC12=TX / PD2=RX），对应板上 H1 排针的第 5、4 脚。
  *          板子没把 USART1(PA9/PA10) 引出来，所以调试口改用 UART5。
  ******************************************************************************
  */
#ifndef __BSP_DEBUG_UART_H
#define __BSP_DEBUG_UART_H

#include "main.h"

/* UART5 句柄，printf 和指令接收都用它 */
extern UART_HandleTypeDef huart5;

/**
  * @brief  初始化 UART5：115200 8N1，NVIC 优先级 5。
  * @note   要在 main 里、printf 之前调用一次。
  */
void DebugUart_Init(void);

/**
  * @brief  从接收队列取一个字节（你自己在 while(1) 里调）。
  * @param  b  取到的字节放这里
  * @retval 1 = 取到，0 = 队列空
  */
uint8_t DebugUart_GetByte(uint8_t *b);

#endif /* __BSP_DEBUG_UART_H */
