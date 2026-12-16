#ifndef SERVO_H                                        // 头文件保护：防止被重复包含
#define SERVO_H                                        // 定义保护宏
#include "main.h"                                      // 引入 HAL 类型 UART_HandleTypeDef、uint8_t 等
void Servo_Init(UART_HandleTypeDef *huart);            // 初始化舵机总线，传入 USART3 的串口句柄
void Servo_Send(const char *cmd);                      // 向总线原样发送一条字符串指令（含 2ms 静默与清回显）
void Servo_Move(uint8_t id, uint16_t pwm, uint16_t ms); // 发送运动指令：#IDPxxxxTxxxx!（位置或速度）
void Servo_Stop(uint8_t id);                           // 发送停止指令：#IDPDST!
int  Servo_ReadReply(char *buf, uint16_t size, uint32_t timeout_ms); // 读取一帧 '#' 开头 '!' 结尾的回复，返回长度
int  Servo_ReadPwm(uint8_t id, uint16_t *pwm);         // 读取舵机当前 PWM，成功返回 0 并写入 *pwm
#endif                                                 // 头文件保护结束
