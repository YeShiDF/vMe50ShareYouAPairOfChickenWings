#ifndef C_CONTROLLER_MAIN_LOG_H
#define C_CONTROLLER_MAIN_LOG_H
#include <stdint.h>

void logInit(void);                 /* 见 log.c：USE_DMA_DEBUG=1 时建日志任务（并按配置挂 DMA） */
uint32_t logGetDropped(void);       /* 缓冲满被丢掉的日志条数，比赛结束打一下 */

#define DEBUG 1
#if DEBUG

int logInfo(const char* info);

int logWarn(const char* info);

int logError(const char* info);

int logOrigin(const char* info);

int logHex( const uint8_t* d, int n);

#else

#define logInfo(a)
#define logWarn(a)
#define logError(a)
#define logOrigin(a)
#define logHex(a,n)

#endif

/* ==========================================================================
 * 日志输出口配置 —— 换板子 / 换串口 / 换 DMA 通道只改这一段，log.c 不用动
 * --------------------------------------------------------------------------
 * 取值示例（两块板子的 log.c 完全相同，只差下面这几行）：
 *
 *  C-controller（F103C8T6 遥控器）
 *      LOG_UART_HANDLE     huart1
 *      LOG_UART_INSTANCE   USART1
 *      LOG_UART_IRQn       USART1_IRQn
 *      LOG_DMA_HANDLE      hdma_usart1_tx         CubeMX 生成（usart.c）
 *      LOG_DMA_CHANNEL     DMA1_Channel4          USART1_TX -> DMA1_Ch4
 *      LOG_DMA_IRQn        DMA1_Channel4_IRQn     dma.c 已使能 NVIC，it.c 已有入口
 *      LOG_DMA_NEEDS_INIT  0                      CubeMX 已 Init + LinkDMA
 *
 *  C-rc-main（F103RCT6 主控）—— 当前临时：日志借用视觉的 USART2
 *      LOG_UART_HANDLE     huart2
 *      LOG_UART_INSTANCE   USART2
 *      LOG_UART_IRQn       USART2_IRQn
 *      LOG_DMA_HANDLE      hdma_usart2_tx         CubeMX 生成（usart.c）
 *      LOG_DMA_CHANNEL     DMA1_Channel7          USART2_TX -> DMA1_Ch7
 *      LOG_DMA_IRQn        DMA1_Channel7_IRQn     dma.c 已使能，it.c 已有入口
 *      LOG_DMA_NEEDS_INIT  0                      CubeMX 已 Init + LinkDMA
 *
 *  ★ 不能用 UART5 做 DMA 日志：F103 高密度（RCT6）的 UART5 没有 DMA 请求线
 *    （RM0008 Table 79 的 DMA2 表里只有 UART4_RX/UART4_TX，没有 UART5），
 *    DMA 通道永远等不到请求，日志一个字节都发不出去。要用 UART5 只能
 *    USE_DMA_DEBUG=0（阻塞发送）或改成 TXE 中断 + 环形缓冲。
 * ========================================================================== */
#define LOG_UART_HANDLE     huart2
#define LOG_UART_INSTANCE   USART2
#define LOG_UART_IRQn       USART2_IRQn
#define LOG_UART_IRQ_PRIO   5      /* 必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5) */
#define LOG_DMA_HANDLE      hdma_usart2_tx
#define LOG_DMA_CHANNEL     DMA1_Channel7
#define LOG_DMA_IRQn        DMA1_Channel7_IRQn
#define LOG_DMA_NEEDS_INIT  0
#define LOG_DMA_CLK_ENABLE()  __HAL_RCC_DMA1_CLK_ENABLE()   /* 仅 LOG_DMA_NEEDS_INIT=1 时用到 */
#define LOG_DMA_IRQ_PRIO    5      /* 同上 */

#define LOG_BUF_SIZE        1024   /* 环形缓冲字节数：要能装下调度器起来前的全部日志 */
#define LOG_TASK_STACK      (256 * 4)          /* 字节（CMSIS-RTOS2 的 stack_size 单位是字节） */
#define LOG_TASK_PRIO       osPriorityBelowNormal

/* 0 = HAL 阻塞发送（旧路径）
 * 1 = 环形缓冲入队 + 后台任务泵 DMA（log_basic 只入队，不阻塞） */
#define USE_DMA_DEBUG       1

/* UART5 没有 DMA 请求线，别再把日志口配回 huart5 + USE_DMA_DEBUG=1；
 * 切回 UART5 时把 USE_DMA_DEBUG 改成 0。 */

#endif //C_CONTROLLER_MAIN_LOG_H
