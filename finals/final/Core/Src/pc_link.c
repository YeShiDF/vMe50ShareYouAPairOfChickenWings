#include "pc_link.h"                                  // 包含本模块对外接口
#include "servo.h"                                    // 使用 Servo_Send 与 Servo_ReadReply
#define PC_BUF 128u                                   // UART5 接收环形缓冲大小 128 字节
static UART_HandleTypeDef *s_pc;                      // 保存 UART5 的 HAL 句柄指针
static uint8_t s_rx;                                  // 中断接收的 1 字节临时变量
static volatile uint8_t s_ring[PC_BUF];               // 环形缓冲数组（中断写、主循环读）
static volatile uint8_t s_head, s_tail;               // 环形缓冲写指针（中断）与读指针（主循环）
static char s_cmd[64];                                // 当前一条透传命令的拼装缓冲（最长 63 字符）
static uint16_t s_len;                                // 当前命令已拼字符数
static void ring_push(uint8_t b)                      // 往环形缓冲塞 1 个字节
{                                                     // 函数体开始
    uint8_t next = (uint8_t)((s_head + 1u) % PC_BUF); // 下一个写入位置（留一空位判满）
    if (next != s_tail) { s_ring[s_head] = b; s_head = next; } // 未满则写入并推进写指针；满则丢弃
}                                                     // 函数结束
void PcLink_Init(UART_HandleTypeDef *pc)              // 初始化透传口
{                                                     // 函数体开始
    s_pc = pc;                                        // 记住 UART5 句柄
    s_head = s_tail = 0u;                             // 清空环形缓冲
    s_len = 0u;                                       // 清空命令拼装状态
    if (s_pc) HAL_UART_Receive_IT(s_pc, &s_rx, 1u);   // 启动单字节中断接收
}                                                     // 函数结束
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) // HAL 接收完成回调（中断上下文）
{                                                     // 函数体开始
    if (huart == s_pc) {                              // 只处理 UART5 的接收完成
        ring_push(s_rx);                              // 把收到的字节放进环形缓冲
        HAL_UART_Receive_IT(s_pc, &s_rx, 1u);         // 重新启动下一次单字节接收
    }                                                 // if 结束
}                                                     // 函数结束
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) // HAL 串口错误回调（如溢出 ORE）
{                                                     // 函数体开始
    if (huart == s_pc) HAL_UART_Receive_IT(s_pc, &s_rx, 1u); // 出错时重新开启接收，防止 UART5 停死
}                                                     // 函数结束
void PcLink_Loop(void)                                // 主循环处理（非中断）
{                                                     // 函数体开始
    uint8_t ch;                                       // 当前取出的字节
    char rsp[64];                                     // 舵机回复缓冲区
    int n;                                            // 回复长度
    while ((s_pc != NULL) && (s_tail != s_head)) {    // 缓冲有字节就循环取
        ch = s_ring[s_tail];                          // 读出一个字节
        s_tail = (uint8_t)((s_tail + 1u) % PC_BUF);   // 读指针后移
        if ((ch == '\r') || (ch == '\n')) continue;   // 丢弃换行符
        if ((s_len == 0u) && (ch != '#') && (ch != '{')) continue; // 命令开头必须是 '#' 或 '{'，其它杂字符丢掉
        if (s_len >= (uint16_t)(sizeof(s_cmd) - 1u)) { s_len = 0u; continue; } // 超过 63 字符丢弃并重新同步
        s_cmd[s_len++] = (char)ch;                    // 存入命令缓冲并长度加一
        if (((s_cmd[0] == '#') && (ch == '!')) ||     // 单条指令以 '!' 结束
            ((s_cmd[0] == '{') && (ch == '}'))) {     // 组合帧以 '}' 结束
            s_cmd[s_len] = '\0';                      // 补字符串结束符
            Servo_Send(s_cmd);                        // 原样转发到 USART3 舵机总线（内部有 2ms 静默、清回显）
            n = Servo_ReadReply(rsp, sizeof(rsp), 35u); // 最多等 35ms 读舵机回复
            if (n > 0) HAL_UART_Transmit(s_pc, (uint8_t *)rsp, (uint16_t)n, 20u); // 有回复就原样发回 UART5 电脑
            s_len = 0u;                               // 清空本次命令，准备下一条
            break;                                    // 本次只处理一条命令，退出循环避免卡主循环
        }                                             // if 结束
    }                                                 // while 结束
}                                                     // 函数结束
