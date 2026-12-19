/* 仅用于主机侧 vision_host_test.c 的 HAL 桩，不参与固件构建（tests/ 在 Core 之外） */
#ifndef VISION_TEST_STM32F1XX_HAL_H
#define VISION_TEST_STM32F1XX_HAL_H

#include <stdint.h>

typedef struct {
    uint8_t dummy;
} UART_HandleTypeDef;

#define USART2_IRQn 38

uint32_t HAL_GetTick(void);
void HAL_NVIC_SetPriority(int irqn, uint32_t priority, uint32_t subpriority);
void HAL_NVIC_EnableIRQ(int irqn);
int HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t size);

#endif
