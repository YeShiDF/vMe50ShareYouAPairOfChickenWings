#include "log.h"

#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "main.h"      /* 必须从顶层进，直接包含 hal_xxx.h 会触发 HAL 循环包含 */
#include "usart.h"

#include "FreeRTOS.h"
#include "task.h"

static void log_Start() {
    taskENTER_CRITICAL();

}

static void log_End() {
    taskEXIT_CRITICAL();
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

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {//剪切到itcallback
    if (huart == &DEBUG_UART_HANDLE) {

    }
}

#endif
