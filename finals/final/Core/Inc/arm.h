#ifndef ARM_H                                         // 头文件保护开始
#define ARM_H                                         // 定义保护宏
#include "main.h"                                     // 引入 HAL 类型
void Arm_Init(UART_HandleTypeDef *huart);             // 初始化机械臂：传舵机总线（USART3）句柄
void Arm_Post(uint8_t code);                          // 对外唯一入口：投递指令码（入环形队列，不阻塞）
void Arm_Loop(void);                                  // 主循环周期调用：处理队列、底座超时、读 PWM 判限位
#endif                                                // 头文件保护结束
