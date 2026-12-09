//
// Created by 38423 on 2026/12/8.
//

#ifndef NEW_ERROR_SERVO_H
#define NEW_ERROR_SERVO_H
#include "main.h"
#include "stdint.h"

#define SERVO_PWM_MIN (500U)
#define SERVO_PWM_MAX (2500U)

void Servo_Init(UART_HandleTypeDef *huart);
void Servo_Move(uint8_t id,uint16_t pwm,uint16_t ms);
#endif //NEW_ERROR_SERVO_H
