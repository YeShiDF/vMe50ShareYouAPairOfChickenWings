//
// Created by 38423 on 2026/12/8.
//

#ifndef NEW_ERROR_UART_H
#define NEW_ERROR_UART_H

#include "main.h"
#include<stdint.h>


void Uart_Init(UART_HandleTypeDef *huart);
void Message_Send( uint8_t *msg, uint16_t len,uint32_t timeout);
void Message_Receive(uint8_t *msg,uint16_t len,uint32_t timeout);
void Uart_DropRX(void);

#endif //NEW_ERROR_UART_H
