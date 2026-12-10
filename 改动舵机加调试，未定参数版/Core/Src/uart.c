//
// Created by 38423 on 2026/12/8.
//

#include <stdint.h>

#include "main.h"
#include "uart.h"

static UART_HandleTypeDef *s_bus = NULL;
void Uart_Init(UART_HandleTypeDef *huart) {
    if (huart -> Instance == USART3 ) {
        s_bus = huart;
        Uart_DropRX();
    }
}

void Message_Send(uint8_t *msg,uint16_t len,uint32_t timeout) {
    HAL_UART_Transmit(s_bus,msg,len,timeout);
}

void Message_Receive(uint8_t *msg,uint16_t len,uint32_t timeout) {
    HAL_UART_Receive(s_bus,msg,len,timeout);
}
void Uart_DropRX(void) {
    volatile uint32_t tmp;

    if (s_bus == NULL)
    {
        return;
    }

    /* 1) 把接收寄存器里已经到达的字节读空（读 DR 会清 RXNE 标志） */
    while (__HAL_UART_GET_FLAG(s_bus, UART_FLAG_RXNE) != RESET)
    {
        tmp = s_bus->Instance->DR;
    }

    /* 2) 清溢出错误：STM32F1 的清法是"先读 SR 再读 DR" */
    tmp = s_bus->Instance->SR;
    tmp = s_bus->Instance->DR;
    (void)tmp;

}
