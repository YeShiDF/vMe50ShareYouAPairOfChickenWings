
#ifndef C_CONTROLLER_MAIN_LOG_H
#define C_CONTROLLER_MAIN_LOG_H
#include <stdint.h>

void log_Init();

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

#define DEBUG_UART_HANDLE huart1
#define USE_DMA_DEBUG 0

#if USE_DMA_DEBUG
#define DEBUG_DMA_TX_HANDLE hdma_usart1_tx
#endif


#endif //C_CONTROLLER_MAIN_LOG_H
