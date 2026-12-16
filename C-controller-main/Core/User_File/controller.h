
#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "lora.h"
#include "log.h"
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    int16_t stat;
} trigger_t;

typedef struct {
    GPIO_TypeDef *horizontalPort;
    uint16_t horizontalPin;
    int16_t horizontalStat;

    GPIO_TypeDef *verticalPort;
    uint16_t verticalPin;
    int16_t verticalStat;
}stick_t;

typedef enum {
    motion,
    arm,
}stickType_t;

typedef enum {
    horizontal,
    vertical,
} stickDirType_t;

typedef enum {
    leftTurn,
    rightTurn,
    arm1,
    arm2,
    arm3,
    arm4,
    armStick,
    motionStick,
}triggerType_t;

#define STICK_ADC_HANDLE &hadc1
#define BTN_NUM 8//目前只用到6按钮+2摇杆按钮，后续要加需改动
/* 整帧长度：包头(1) + 长度(1) + 序号(2) + 数据(4) + 校验(1) = 9
 * ★ 必须和车端 cmd.h 里写的帧格式一致。原来是 8（漏了序号），
 *   车端 pacDivide() 会把 data[0] 解析成 vy 而不是 TYPE，
 *   cmdExecute 第一句 `if (data[0] != 0x10) return;` 就把每一帧都丢了。 */
#define DATAPAC_LEN 9
#define MAX_SPD 100
extern DMA_HandleTypeDef hdma_adc1;

void stickInit();
void updateStickAdc();
int isBtnPrs(trigger_t *btn);
int stickADCCalibration();

/* ---- FreeRTOS 任务 ---- */
void controllerTaskInit(void);          /* 建任务，osKernelStart() 之前调用一次 */
void stickScanTask(void *argument);     /* 任务1：扫 ADC + 死区判断 */
void controllerMain(void *argument);    /* 任务2：遥控主任务（组帧/发送） */

/* 事件标志：中断里也能直接置位（单字节写是原子的） */
extern volatile uint8_t evStickMoved;   /* 摇杆越过死区 */
extern volatile uint8_t evBtnPressed;   /* 按键按下，留给 EXTI 中断置位 */

extern stick_t volatile stick[2];
extern trigger_t trigger[BTN_NUM];
#endif

