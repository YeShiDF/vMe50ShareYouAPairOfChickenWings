//
// Created by 38423 on 2026/12/8.
//
#include "servo.h"
#include <stdio.h>

#include "log.h"

static UART_HandleTypeDef *s_huart = NULL;
static uint32_t s_last_tick = 0u;

void Servo_Init(UART_HandleTypeDef *huart) {
    s_huart = huart;
}

void Servo_Move(uint8_t id,uint16_t pwm,uint16_t ms) {
    char cmd[24];
    int n;
    uint8_t junk;

    if (s_huart == NULL) return;
    if (pwm < SERVO_PWM_MIN) pwm = SERVO_PWM_MIN;
    if (pwm > SERVO_PWM_MAX) pwm = SERVO_PWM_MAX;
    if (ms > 9999u) ms = 9999;

    /* 总线静默期：距上一次发送不足 2ms 就先等一等，
       否则上一条命令的回复还没发完，这条就撞上去了 */
    while ((HAL_GetTick() - s_last_tick) < 2u) {
    }

    n = snprintf(cmd,sizeof(cmd),"#%03uP%04uT%04u!", id, pwm, ms);
    HAL_StatusTypeDef st =  HAL_UART_Transmit(s_huart, (uint8_t *) cmd, n, 20);

    char d[20] = {0};
    sprintf(d,"sv %s -> %d",cmd,(int)st);
    logInfo(d);

    s_last_tick = HAL_GetTick();

    while (__HAL_UART_GET_FLAG(s_huart, UART_FLAG_RXNE) != RESET) {
        junk = (uint8_t)s_huart->Instance->DR;
        (void)junk;
    }
}
