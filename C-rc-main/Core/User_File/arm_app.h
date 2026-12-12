#ifndef NEW_ERROR_APP_H
#define NEW_ERROR_APP_H

#include "main.h"
#include <stdint.h>

void App_Init(UART_HandleTypeDef *huart);
void App_StartTask(void);
void App_Loop(void);

/* 往队列里扔一条命令（队友的唯一入口）
 *   code : 0x00 ~ 0x0A，见 arm_app.c 的 App_Handle()
 *   返回 : 0 成功入队，-1 队列满或参数非法
 * 可在中断里调用，单生产者单消费者无锁 */
int  App_Post(uint8_t code);

#endif /* NEW_ERROR_APP_H */
