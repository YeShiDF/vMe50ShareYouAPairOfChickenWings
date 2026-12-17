#ifndef PC_LINK_H                                     // 头文件保护开始
#define PC_LINK_H                                     // 定义保护宏
#include "../Inc/main.h"
void PcLink_Init(UART_HandleTypeDef *pc);             // 初始化电脑串口（UART5）并开启中断接收
void PcLink_Loop(void);
void PcLink_RxCplt(void);
void PcLink_Error(void);                               // 主循环调用：拼命令、转发 USART3、把回复发回电脑
#endif                                                // 头文件保护结束
