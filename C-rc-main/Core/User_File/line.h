
#ifndef C_RC_MAIN_LINE_H
#define C_RC_MAIN_LINE_H

#include "main.h"
#include "chassis.h"

#ifndef delay
#define delay(x) HAL_Delay(x)
#endif

#ifndef read
#define read(port,pin) HAL_GPIO_ReadPin(port,pin)
#endif

#ifndef write
#define write(port,pin,value) HAL_GPIO_WritePin(port,pin,value)
#endif

#define LINE_LL_PORT GPIOA
#define LINE_LL_PIN GPIO_PIN_11
#define LINE_LM_PORT GPIOA
#define LINE_LM_PIN GPIO_PIN_10
#define LINE_RM_PORT GPIOB
#define LINE_RM_PIN GPIO_PIN_13
#define LINE_RR_PORT GPIOB
#define LINE_RR_PIN GPIO_PIN_14
#define LINE_M_PORT  GPIOB
#define LINE_M_PIN GPIO_PIN_15

#define LINE_DEBUG 0

typedef enum {
    white,
    black,
} line_stat_t;

typedef enum {
    LL,
    LM,
    M,
    RM,
    RR,
} line_num_t;

typedef enum {
    none = 0,
    stopping,//永久停止
    follow,
    turnright,
    turnleft,
    autoturn,
    waituntil,//等待，直到主函数使用特定功能唤醒
    shortfrwd,
    atbranchWaituntil,
} action_t;


typedef enum {
    noneLine,
    normalLine,
    branchLine,
    gatherLine,
    circleLine,
    rightLine,
    leftLine,
} linetype_t;

typedef struct  {
    line_stat_t stat;
    line_num_t num;
    GPIO_TypeDef *port;
    uint16_t pin;
} line_t;

#define MAX_OPERATOR_SIZE 20

/* ==========================================================================
 * 对外接口
 * --------------------------------------------------------------------------
 * 以前这些全都没有声明，调用处靠"隐式声明"过编译（只报 warning），
 * 但隐式声明会假设返回 int、参数不定，一旦签名对不上就是未定义行为。
 * 这里补全，顺便让 freertos.c 里 StartLineTask 的调用不再是隐式声明。
 * ========================================================================== */
void        lineInit(void);
void        lineSchedule(void);
void        lineOperate(void);
void        lineSimpleFollow(void);
linetype_t  lineTypeDetect(void);
void        lineAddOperator(action_t action);
void        lineWake(void);
void        StartLineTask(void);

#endif //C_RC_MAIN_LINE_H
