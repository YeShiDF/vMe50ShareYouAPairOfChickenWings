#include "servo.h"                                     // 包含本模块对外函数声明
#include <stdio.h>                                     // 使用 snprintf
#include <string.h>                                    // 使用 strlen
static UART_HandleTypeDef *s_huart;                     // 保存舵机总线（USART3）的 HAL 句柄指针
static uint32_t s_last_ms;                              // 上一次总线活动(发送或收完回复)的时刻，用于 2ms 静默
static void drop_rx(void)                               // 清空接收寄存器残留（单线回显、溢出错误等）
{                                                       // 函数体开始
    while (__HAL_UART_GET_FLAG(s_huart, UART_FLAG_RXNE) != RESET) // 只要接收寄存器还有数据就继续读
        (void)s_huart->Instance->DR;                    // 读数据寄存器一次：把字节丢弃并清除 RXNE
    (void)s_huart->Instance->SR;                        // 先读状态寄存器
    (void)s_huart->Instance->DR;                        // 再读数据寄存器：STM32F1 清 ORE 溢出错误的固定顺序
}                                                       // 函数结束
void Servo_Init(UART_HandleTypeDef *huart)              // 初始化舵机驱动
{                                                       // 函数体开始
    s_huart = huart;                                    // 记住要操作的串口（主循环里传 &huart3）
    s_last_ms = HAL_GetTick();                          // 初始化时间戳，避免上电第一次 await 2ms 浪费
}                                                       // 函数结束
void Servo_Send(const char *cmd)                        // 底层发送函数：发一整条字符串到舵机总线
{                                                       // 函数体开始
    if (!s_huart || !cmd) return;                       // 未初始化或字符串为空时直接返回
    while ((HAL_GetTick() - s_last_ms) < 2u) { }        // 等待，保证距上次总线活动至少 2ms（半双工防冲突）
    HAL_UART_Transmit(s_huart, (uint8_t *)cmd, (uint16_t)strlen(cmd), 20u); // 阻塞发送整条命令，超时 20ms
    drop_rx();                                          // 半双工会把刚发的字节“收”回来，清掉这段回显
    s_last_ms = HAL_GetTick();                          // 记录本次发送完成的时刻
}                                                       // 函数结束
void Servo_Move(uint8_t id, uint16_t pwm, uint16_t ms)  // 组装并发送位置/速度运动指令
{                                                       // 函数体开始
    char cmd[24];                                       // 命令缓冲区（最长 16 字符，24 足够）
    if (pwm < 500u) pwm = 500u;                         // PWM 下限夹紧到 500
    if (pwm > 2500u) pwm = 2500u;                       // PWM 上限夹紧到 2500
    if (ms > 9999u) ms = 9999u;                         // 时间 T 最大 9999（协议 4 位数字）
    snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!", id, pwm, ms); // 拼协议帧：例 id=2,pwm=1300,ms=500 → #002P1300T0500!
    Servo_Send(cmd);                                    // 通过底层发送
}                                                       // 函数结束
void Servo_Stop(uint8_t id)                             // 由电平发送停止指令（PDST）
{                                                       // 函数体开始
    char cmd[16];                                       // 停止命令缓冲区
    snprintf(cmd, sizeof(cmd), "#%03uPDST!", id);       // 拼停止帧：例 #003PDST!
    Servo_Send(cmd);                                    // 发送
}                                                       // 函数结束
int Servo_ReadReply(char *buf, uint16_t size, uint32_t timeout_ms) // 等待舵机回一个完整回复帧
{                                                       // 函数体开始
    uint8_t ch;                                         // 暂存每次收到的 1 个字节
    uint16_t n = 0u;                                    // 已写入 buf 的字节数
    uint32_t start = HAL_GetTick();                     // 记录等待起点用于超时
    if (!s_huart || !buf || size < 2u) return -1;       // 参数无效返回 -1
    while ((HAL_GetTick() - start) < timeout_ms) {      // 在 timeout_ms 内循环收字节
        if (HAL_UART_Receive(s_huart, &ch, 1u, 2u) != HAL_OK) continue; // 阻塞最多 2ms 收 1 字节，没收到就继续
        if ((n == 0u) && (ch != '#')) continue;         // 帧头 '#' 之前的杂字节丢掉
        if (n >= (uint16_t)(size - 1u)) return -1;      // 缓冲区要溢出，判失败
        buf[n++] = (char)ch;                            // 存入缓冲区并计数
        if (ch == '!') { buf[n] = '\0'; s_last_ms = HAL_GetTick(); return (int)n; } // 收到帧尾：补 '\0'、更新时间并返回长度
    }                                                   // while 循环结束
    s_last_ms = HAL_GetTick();                          // 超时也要更新总线活动时间
    return -1;                                          // 超时/失败返回 -1
}                                                       // 函数结束
int Servo_ReadPwm(uint8_t id, uint16_t *pwm)            // 读取某颗舵机当前 PWM 位置
{                                                       // 函数体开始
    char cmd[16], rsp[32];                              // 命令缓冲区与回复缓冲区
    uint8_t i;                                          // 循环变量（校验 4 位数字）
    if (!pwm) return -1;                                // 输出指针为空判失败
    snprintf(cmd, sizeof(cmd), "#%03uPRAD!", id);       // 拼读位置指令：例 #003PRAD!
    Servo_Send(cmd);                                    // 发出去（内含 2ms 静默与清回显）
    if (Servo_ReadReply(rsp, sizeof(rsp), 35u) < 10) return -1; // 最多等 35ms；正常回复 #003P1500! 长 10，不足判失败
    if ((rsp[4] != 'P') || (rsp[9] != '!')) return -1;  // 校验第 5 个字符为 'P'、最后为 '!'
    for (i = 5u; i < 9u; i++) if ((rsp[i] < '0') || (rsp[i] > '9')) return -1; // 校验 4 位 PWM 都应数字字符
    *pwm = (uint16_t)((rsp[5] - '0') * 1000 + (rsp[6] - '0') * 100 + (rsp[7] - '0') * 10 + (rsp[8] - '0')); // 4 位 ASCII 数字转为整数
    return 0;                                           // 成功返回 0
}                                                       // 函数结束
