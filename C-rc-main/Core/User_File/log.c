#include "log.h"

#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "main.h"      /* 必须从顶层进，直接包含 hal_xxx.h 会触发 HAL 循环包含 */
#include "usart.h"

#include "FreeRTOS.h"
#include "task.h"

/* ★ 只能"调度器已经在跑"的时候才用临界区。
 *
 * 坑：taskENTER_CRITICAL() 通过 BASEPRI(=configMAX_SYSCALL_INTERRUPT_PRIORITY) 屏蔽中断，
 *     taskEXIT_CRITICAL() 只有在 uxCriticalNesting 减到 0 时才恢复 BASEPRI。
 *     而 FreeRTOS 的 uxCriticalNesting 在调度器启动前是哨兵值 0xaaaaaaaa，
 *     进 1 次变 0xaaaaaaab，退 1 次又回到 0xaaaaaaaa —— 永远不等于 0，
 *     **BASEPRI 就再也恢复不了，所有低优先级中断被永久屏蔽**。
 *     后果：TIM6 的 HAL 时基中断进不来 → HAL_GetTick() 冻结 →
 *     之后任何 HAL_Delay() / 串口超时等待都会死等（实测卡在 HAL_UARTEx_ReceiveToIdle）。
 *     main() 里 lora_init() / ServoApp_Init() 这些都会打 log，正好踩中。
 *
 * 调度器启动前只有主线程在跑，本来就不需要互斥，所以直接跳过临界区即可。
 */
static int log_in_scheduler(void)
{
    return (osKernelGetState() == osKernelRunning);
}

static void log_Start() {
    if (log_in_scheduler()) {
        taskENTER_CRITICAL();
    }
}

static void log_End() {
    if (log_in_scheduler()) {
        taskEXIT_CRITICAL();
    }
}

static int log_basic(const char* info) {
    log_Start();
#if USE_DMA_DEBUG
    HAL_StatusTypeDef b = HAL_UART_Transmit_DMA(&DEBUG_UART_HANDLE, info, strlen(info));
#else
    HAL_StatusTypeDef b = HAL_UART_Transmit(&DEBUG_UART_HANDLE, info, strlen(info),100);
#endif
    log_End();
    return b == HAL_OK?1:0;
}

#if DEBUG
int logInfo(const char* info) {
    int a = strlen(info);
    uint8_t d[a+10];
    sprintf(d, "%s%s%s","[Info]" ,info,"\r\n");
    return log_basic(d);
}

int logWarn(const char* info) {

    int a = strlen(info);
    uint8_t d[a+10];
    sprintf(d, "%s%s%s","[Warn]" ,info,"\r\n");

    return log_basic(d);
}

int logError(const char* info) {
    int a = strlen(info);
    uint8_t d[a+10];
    sprintf(d, "%s%s%s","[Error]" ,info,"\r\n");

    return log_basic(d);
}

int logOrigin(const char* info) {

    int a = strlen(info);
    uint8_t d[a+10];
    sprintf(d, "%s%s",info,"\r\n");
    return log_basic(d);
}

int logHex( const uint8_t* d, int n)
{
    char s[3 * 16 + 1];
    int k = 0;
    for (int i = 0; i < n && i < 16; i++)
        k += sprintf(s + k, "%02X ", d[i]);
    s[k] = '\0';
    return logInfo(s);
}

#endif