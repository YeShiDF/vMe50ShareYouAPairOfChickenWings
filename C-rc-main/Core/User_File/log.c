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

/* LOG_BUF_SIZE：DMA 模式下 main() 里的初始化日志要全部先躺进缓冲，
 * 直到调度器起来、日志任务开始泵之前没人消费；给 1024 是为了装下整段开机日志。
 * 换板子时大小在 log.h 里改。 */
#define MAX_BUF_SIZE LOG_BUF_SIZE
uint8_t buf[MAX_BUF_SIZE] = {0};
static volatile int readIdx = 0;
static volatile int writeIdx = 0;
static volatile uint32_t dropCnt = 0;

static int addRdIdx(int len) {
    readIdx += len;
    readIdx %= MAX_BUF_SIZE;
    return readIdx;
}

static int addWrIdx(int len) {
    writeIdx += len;
    writeIdx %= MAX_BUF_SIZE;
    return writeIdx;
}

static int getBufLen(void) {
    return (writeIdx - readIdx + MAX_BUF_SIZE) % MAX_BUF_SIZE;
}

/* 环形缓冲最多装 MAX_BUF_SIZE-1 字节：写满时 writeIdx==readIdx 会被 getBufLen 当成"空"，
 * 所以留 1 字节空位。 */
static int getBufSpare(void) {
    return MAX_BUF_SIZE - 1 - getBufLen();
}

static int bufWrite(const uint8_t* data, int len) {

    if (len <= 0) return 0;
    if (getBufSpare() < len) { dropCnt++; return 0; }

    for (int i = 0; i < len; i++) {
        buf[writeIdx] = data[i];
        addWrIdx(1);
    }

    return 1;
}

static uint8_t bufGet(void) {
    if (getBufLen() == 0) return 0;

    uint8_t d = buf[readIdx];
    addRdIdx(1);
    return d;
}

uint32_t logGetDropped(void) {
    return dropCnt;
}

static int log_in_scheduler(void)
{
    return (osKernelGetState() == osKernelRunning);
}

static void log_Start(void) {
    if (log_in_scheduler()) {
        taskENTER_CRITICAL();
    }
}

static void log_End(void) {
    if (log_in_scheduler()) {
        taskEXIT_CRITICAL();
    }
}

/* ==========================================================================
 * DMA 发送链路（USE_DMA_DEBUG == 1 才编进来）
 *
 *   logInfo() → bufWrite() 只往环形缓冲里拷 → 叫醒日志任务
 *   日志任务 logTaskEntry → log_pump() 把 [readIdx, writeIdx) 的连续一段丢给 DMA
 *   DMA 发完 → 串口 TC 中断 → HAL_UART_TxCpltCallback() 推进 readIdx 并叫醒任务
 *
 * 约束：
 *   - DMA 不能跨数组尾，所以 log_pump 一次只发到 MAX_BUF_SIZE 边界为止，
 *     绕圈的部分留给下一轮（环形缓冲的固有代价，最多多发一次 DMA）。
 *   - readIdx 只在"确认这一段已经发完"之后才推进，中途出错重发这一段。
 *   - 串口 / DMA 句柄 / 通道 / 中断号 / 任务参数全部来自 log.h 的 LOG_* 宏，
 *     本文件不含任何板级硬编码。换板子只改 log.h。
 * ========================================================================== */
#if USE_DMA_DEBUG

#define LOG_WAKE_FLAG   0x01u

/* 句柄从哪来由 LOG_DMA_NEEDS_INIT 决定：
 *   0 = CubeMX 已在 usart.c 里定义并 LinkDMA（遥控器 USART1）
 *   1 = CubeMX 没配，本文件自己定义并挂上（主控 UART5） */
extern DMA_HandleTypeDef LOG_DMA_HANDLE;
#if LOG_DMA_NEEDS_INIT
DMA_HandleTypeDef LOG_DMA_HANDLE;
#endif

static osThreadId_t      s_logTaskId = NULL;
static volatile uint16_t s_dma_len   = 0;   /* 正在发的那一段长度 */
static volatile uint8_t  s_tx_busy   = 0;   /* 1 = DMA 正在搬 */

/* 把缓冲里从 readIdx 起连续的一段丢给 DMA；正在发就直接返回 */
static void log_pump(void)
{
    if (s_tx_busy) {
        /* 发送中途出错（DMA 错误等）时 HAL 只调 ErrorCallback 并且把 gState 置回 READY，
         * 不会走 TxCpltCallback；这里自愈一下，否则 s_tx_busy 卡死整条日志链路。
         * 不推进 readIdx —— 这一段下轮重发，宁可重复几个字节也不能丢。 */
        if (LOG_UART_HANDLE.gState == HAL_UART_STATE_READY) {
            s_dma_len = 0;
            s_tx_busy = 0;
        } else {
            return;
        }
    }

    int head = writeIdx;
    int tail = readIdx;
    if (head == tail) return;

    int len = (head > tail) ? (head - tail) : (MAX_BUF_SIZE - tail);

    s_dma_len = (uint16_t)len;
    s_tx_busy = 1;
    if (HAL_UART_Transmit_DMA(&LOG_UART_HANDLE, &buf[tail], (uint16_t)len) != HAL_OK) {
        /* 极少见：gState 还没回 READY 或 DMA 通道没就绪。清掉标记，下一拍再泵。 */
        s_dma_len = 0;
        s_tx_busy = 0;
    }
}

/* 一段发完（HAL 在串口 TC 中断里把 gState 置 READY 后才调到这里）。
 * 中断里只做"记账 + 叫醒任务"，下一次启动交给任务做。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != LOG_UART_INSTANCE) return;

    addRdIdx((int)s_dma_len);
    s_dma_len = 0;
    s_tx_busy = 0;
    if (s_logTaskId != NULL) {
        osThreadFlagsSet(s_logTaskId, LOG_WAKE_FLAG);   /* osThreadFlagsSet 内部区分 ISR，可在这里用 */
    }
}

static void logTaskEntry(void *argument)
{
    (void)argument;
    for (;;) {
        /* 有数据入队 / 上一段发完都会置标志；1ms 超时只是兜底（防止标志丢失时永久睡死） */
        osThreadFlagsWait(LOG_WAKE_FLAG, osFlagsWaitAny, 1);
        log_pump();
    }
}

void logInit(void)
{
#if LOG_DMA_NEEDS_INIT
    /* 1. 自己给串口挂 TX DMA（CubeMX 没配这个串口的 DMA 时才走这段） */
    LOG_DMA_CLK_ENABLE();
    LOG_DMA_HANDLE.Instance                 = LOG_DMA_CHANNEL;
    LOG_DMA_HANDLE.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    LOG_DMA_HANDLE.Init.PeriphInc           = DMA_PINC_DISABLE;
    LOG_DMA_HANDLE.Init.MemInc              = DMA_MINC_ENABLE;
    LOG_DMA_HANDLE.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    LOG_DMA_HANDLE.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    LOG_DMA_HANDLE.Init.Mode                = DMA_NORMAL;
    LOG_DMA_HANDLE.Init.Priority            = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&LOG_DMA_HANDLE) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&LOG_UART_HANDLE, hdmatx, LOG_DMA_HANDLE);

    /* 2. 该 DMA 通道的中断：入口要自己加到 stm32f1xx_it.c */
    HAL_NVIC_SetPriority(LOG_DMA_IRQn, LOG_DMA_IRQ_PRIO, 0);
    HAL_NVIC_EnableIRQ(LOG_DMA_IRQn);
#endif
    /* NEEDS_INIT=0 时 CubeMX 已把 DMA 句柄 Init + LinkDMA，DMA 通道的 NVIC 也在 dma.c 开了 */

    /* 2.5 串口全局中断必须开着：DMA 发完最后一个字节后 HAL 靠串口 TC 中断
     * （USARTx_IRQHandler → HAL_UART_IRQHandler）把 gState 置回 READY 并回调
     * TxCpltCallback。不开 NVIC 的话第一段发完就永远停在 BUSY_TX，后面的日志全堵在缓冲里。
     * 这里可能和别的模块（视觉）设的优先级不同，后设置的那个生效；只要都 >= 5 就行。 */
    HAL_NVIC_SetPriority(LOG_UART_IRQn, LOG_UART_IRQ_PRIO, 0);
    HAL_NVIC_EnableIRQ(LOG_UART_IRQn);

    /* 3. 建日志任务。优先级压低：它只是搬缓冲指针，不该打断控制环 */
    static const osThreadAttr_t logTask_attr = {
        .name       = "log",
        .stack_size = LOG_TASK_STACK,
        .priority   = (osPriority_t)LOG_TASK_PRIO,
    };
    s_logTaskId = osThreadNew(logTaskEntry, NULL, &logTask_attr);
}

#else

void logInit(void)
{
    /* 不开 DMA 调试时没有任务要建 */
}

#endif /* USE_DMA_DEBUG */

static int log_basic(const uint8_t* data, int len) {

#if USE_DMA_DEBUG
    /* 只入队。调度器起来之前也在入队，等日志任务起来统一泵出去 */
    log_Start();
    int r = bufWrite(data, len);
    log_End();
    if (r && s_logTaskId != NULL) {
        osThreadFlagsSet(s_logTaskId, LOG_WAKE_FLAG);
    }
    return r;
#else
    log_Start();
    HAL_StatusTypeDef b = HAL_UART_Transmit(&LOG_UART_HANDLE, data, len, 100);
    log_End();
    return b == HAL_OK?1:0;
#endif

}

#if DEBUG
int logInfo(const char* info) {
    int a = strlen(info);
    char d[a+10];
    int n = sprintf(d, "%s%s%s","[Info]" ,info,"\r\n");
    return log_basic((const uint8_t*)d, n);
}

int logWarn(const char* info) {

    int a = strlen(info);
    char d[a+10];
    int n = sprintf(d, "%s%s%s","[Warn]" ,info,"\r\n");
    return log_basic((const uint8_t*)d, n);
}

int logError(const char* info) {
    int a = strlen(info);
    char d[a+10];
    int n = sprintf(d, "%s%s%s","[Error]" ,info,"\r\n");

    return log_basic((const uint8_t*)d, n);
}

int logOrigin(const char* info) {

    int a = strlen(info);
    char d[a+10];
    int n = sprintf(d, "%s%s",info,"\r\n");
    return log_basic((const uint8_t*)d, n);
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
