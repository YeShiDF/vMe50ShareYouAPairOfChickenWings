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
 *  C-controller（F103C8T6 遥控器）—— 走 DMA
 *      LOG_UART_HANDLE     huart1
 *      LOG_UART_INSTANCE   USART1
 *      LOG_UART_IRQn       USART1_IRQn
 *      LOG_DMA_HANDLE      hdma_usart1_tx         CubeMX 生成（usart.c）
 *      LOG_DMA_CHANNEL     DMA1_Channel4          USART1_TX -> DMA1_Ch4
 *      LOG_DMA_IRQn        DMA1_Channel4_IRQn     dma.c 已使能 NVIC，it.c 已有入口
 *      LOG_DMA_NEEDS_INIT  0                      CubeMX 已 Init + LinkDMA
 *      USE_DMA_DEBUG       1
 *
 *  C-rc-main（F103RCT6 主控）—— 走 UART5 阻塞（USART2 还给视觉模块）
 *      LOG_UART_HANDLE     huart5
 *      LOG_UART_INSTANCE   UART5
 *      LOG_UART_IRQn       UART5_IRQn
 *      USE_DMA_DEBUG       0
 *
 *  ★ 主控为什么没有 LOG_DMA_*：F103 高密度（RCT6）的 UART5 没有 DMA 请求线
 *    （RM0008 Table 79 的 DMA2 表里只有 UART4_RX/UART4_TX，没有 UART5），
 *    DMA 通道永远等不到请求，日志一个字节都发不出去。
 *    以后若想在主控上再上 DMA 日志：把日志口换到 USART2（hdma_usart2_tx /
 *    DMA1_Channel7），照遥控器那块补齐 LOG_DMA_* 五个宏，再把 USE_DMA_DEBUG 开 1。
 * ========================================================================== */
#define LOG_UART_HANDLE     huart5
#define LOG_UART_INSTANCE   UART5
#define LOG_UART_IRQn       UART5_IRQn
#define LOG_UART_IRQ_PRIO   5      /* 必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5) */

#define LOG_BUF_SIZE        1024   /* 环形缓冲字节数：要能装下调度器起来前的全部日志 */
#define LOG_TASK_STACK      (256 * 4)          /* 字节（CMSIS-RTOS2 的 stack_size 单位是字节） */
#define LOG_TASK_PRIO       osPriorityBelowNormal

/* 0 = HAL 阻塞发送（旧路径）
 * 1 = 环形缓冲入队 + 后台任务泵 DMA（log_basic 只入队，不阻塞） */
#define USE_DMA_DEBUG       0

#if USE_DMA_DEBUG
#error "rc-main: UART5 没有 DMA 请求线（RM0008 Table 79），USE_DMA_DEBUG 不能开；要 DMA 日志请改用 USART2 并补齐 LOG_DMA_* 宏"
#endif

#endif //C_CONTROLLER_MAIN_LOG_H
