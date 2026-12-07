
#include "controller.h"

#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "freq_def.h"



uint16_t databuf[4] = {0};

trigger_t trigger[BTN_NUM] = {
    {GPIOB,GPIO_PIN_7,1},
    {GPIOB,GPIO_PIN_6,1},
    {GPIOB,GPIO_PIN_5,1},
    {GPIOA,GPIO_PIN_8,1},
    {GPIOB,GPIO_PIN_15,1},
    {GPIOB,GPIO_PIN_14,1},
    {GPIOB,GPIO_PIN_0,1},
};

stick_t volatile stick[2] = {
    {GPIOA,GPIO_PIN_0,0,GPIOA,GPIO_PIN_1,0,},
    {GPIOA,GPIO_PIN_2,0,GPIOA,GPIO_PIN_3,0,},
};

void stickInit() {
    HAL_ADCEx_Calibration_Start(STICK_ADC_HANDLE);
    HAL_ADC_Start_DMA(STICK_ADC_HANDLE,(uint32_t*)databuf,4);
    __HAL_DMA_DISABLE_IT(&hdma_adc1,DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
}

void updateStickAdc() {
    for (int i = 0; i < 2; i++) {
        stick[i].horizontalStat = databuf[i*2 + horizontal] * 3300 / 4096;
        stick[i].verticalStat   = databuf[i*2 + vertical]   * 3300 / 4096;
    }
}

void updateBtn(trigger_t *t) {
    if (t->port == NULL) return;
    t->stat = read(t->port,t->pin);
}

uint8_t getBtnStatAll() {
    uint8_t s=0;
    for (int i = 0; i < BTN_NUM; i++) {
        updateBtn(trigger+i);
        s |= !trigger[i].stat<<i;
    }
    return s;
}

uint8_t getCircleCmd() {
    int c= 0;
    c = getBtnStatAll() & (1<<rightTurn|1<<leftTurn);
    c = (c&(1<<leftTurn)) - (c&(1<<rightTurn));
    return c==0||c==-1?0:c>0?0x01:0x02;
}

void encapsuleData(uint8_t* data) {
    uint8_t d[DATAPAC_LEN] = {
        PAC_HEAD,
        DATAPAC_LEN,
        data[0],
        data[1],
        data[2],
        data[3],
    };
    uint8_t sum = 0;
    for (int i = 0; i < DATAPAC_LEN-1; i++) {
        sum += d[i];
    }
    d[DATAPAC_LEN-1] = sum;
    memcpy(data,d,DATAPAC_LEN);
}

static int maxabs(int a,int b) {
    return abs(a)>abs(b)?a:b;
}

static int clampSpd(int a) {
    return abs(a)>MAX_SPD?(a>0?MAX_SPD:-MAX_SPD):a;
}

#define STICK_MIDDLE_VALUE 1600
#define STICK_MAX_VALUE 3200
#define STICK_TRIGGER_DELTAVALUE 800
#define IS_ARM_STICK_TRIGGER (abs(maxabs(stick[arm].horizontalStat- STICK_MIDDLE_VALUE,stick[arm].verticalStat- STICK_MIDDLE_VALUE))>STICK_TRIGGER_DELTAVALUE)
uint8_t getArmCmd() {
    uint8_t c = getBtnStatAll();
    switch (c) {
        case 1 << arm1:
            return 0x05<<4;
        case 1 << arm2:
            return 0x06<<4;
        case 1 << arm3:
            return 0x07<<4;
        case 1 << arm4:
            return 0x08<<4;
        case 1<<armStick:
            return 0x09<<4;
    }
    if (IS_ARM_STICK_TRIGGER) {
        if (abs(stick[arm].horizontalStat-STICK_MIDDLE_VALUE)>STICK_TRIGGER_DELTAVALUE) {
            return (stick[arm].horizontalStat - STICK_MIDDLE_VALUE>0?1:2)<<4;
        }
        return (stick[arm].verticalStat - STICK_MIDDLE_VALUE>0?3:4)<<4;
    }
    return 0;
}

/* ===========================================================================
 * FreeRTOS 任务
 * ---------------------------------------------------------------------------
 *   任务1 stickScanTask  ：每 10ms 采一次 ADC，越过死区就置 evStickMoved
 *   任务2 controllerMain ：有标志立刻发一帧；没标志每 50ms 发一帧心跳
 *   按键   ：EXTI 中断里置 evBtnPressed = 1 即可，主任务会当成"立即发送"
 *
 *   两个任务都在 osKernelStart() 之前由 controllerTaskInit() 建好；
 *   CMSIS-RTOS2 的 stack_size 单位是"字节"，不是字，别写成 128。
 * ===========================================================================*/

#define STICK_SCAN_MS      10       /* 摇杆采样周期(ms) */
#define STICK_DEADBAND_MV  50       /* 死区(mV)，回中抖动一般 10~30mV，按实测调 */
#define HEARTBEAT_MS       50       /* 无变化时的心跳周期(ms) */
#define CTRL_POLL_MS       1        /* 主任务轮询粒度(ms) */

#define ADC_TASK_STACK     (128 * 4)
#define CTRL_TASK_STACK    (192 * 4)

#define GET_SPD_HORIZONTAL  clampSpd((stick[motion].horizontalStat - 1600) *100 / 1600 )
#define GET_SPD_VERTICAL clampSpd((stick[motion].verticalStat - 1600) *100 / 1600 )

volatile uint8_t evStickMoved = 0;
volatile uint8_t evBtnPressed = 0;

osThreadId_t adcTaskHandle  = NULL;
osThreadId_t ctrlTaskHandle = NULL;

static const osThreadAttr_t adcTaskAttr = {
    .name       = "adcScan",
    .stack_size = ADC_TASK_STACK,
    .priority   = (osPriority_t)osPriorityLow,      /* 让着主任务和 cmd */
};

static const osThreadAttr_t ctrlTaskAttr = {
    .name       = "ctrlMain",
    .stack_size = CTRL_TASK_STACK,
    .priority   = (osPriority_t)osPriorityNormal,
};

#define ABS16(x)    ((x) < 0 ? -(x) : (x))

/**
 * @brief 任务1：扫 ADC 值变化
 * @note  比较对象是"上次上报过的值"，所以摇杆一直不动时 evStickMoved 不会
 *        反复置位；要改成"相对回中位置的死区"，把 lastH/lastV 换成开机时
 *        记录的居中值即可。
 */
void stickScanTask(void *argument)
{
    (void)argument;

    int16_t lastH[2], lastV[2];

    /* 先取一次初值，否则第一帧一定判成"变化" */
    updateStickAdc();
    for (int i = 0; i < 2; i++) {
        lastH[i] = stick[i].horizontalStat;
        lastV[i] = stick[i].verticalStat;
    }

    for (;;) {
        updateStickAdc();

        for (int i = 0; i < 2; i++) {
            int16_t h = stick[i].horizontalStat;
            int16_t v = stick[i].verticalStat;

            if (ABS16(h - lastH[i]) > STICK_DEADBAND_MV ||
                ABS16(v - lastV[i]) > STICK_DEADBAND_MV) {
                lastH[i] = h;
                lastV[i] = v;
                evStickMoved = 1;       /* 只置标志，发送交给主任务 */
            }
        }
        osDelay(STICK_SCAN_MS);
    }
}

/**
 * @brief 任务2：遥控主任务
 * @note  当前只做"何时发"，组帧和 lora_send 在 TODO 处接上。
 */
void controllerMain(void *argument)
{
    (void)argument;

    uint32_t lastSend = osKernelGetTickCount();

    for (;;) {
        if (evBtnPressed || evStickMoved ||
            (osKernelGetTickCount() - lastSend) >= HEARTBEAT_MS) {

            evBtnPressed = 0;
            evStickMoved = 0;
            lastSend = osKernelGetTickCount();

            /* TODO: 组帧 + lora_send()
             *   int16_t vx = stick[0].horizontalStat;   // 0 ~ 3300 mV
             *   int16_t vy = stick[0].verticalStat;
             *   int16_t rx = stick[1].horizontalStat;
             *   int16_t ry = stick[1].verticalStat;
             */
            uint8_t cmd_type = 0x10;
            int8_t vx = GET_SPD_HORIZONTAL;
            int8_t vy = GET_SPD_VERTICAL;
            uint8_t arm_cmd = getArmCmd();
            uint8_t circ_cmd = getCircleCmd();
            uint8_t cmd_pac[DATAPAC_LEN] = {
                cmd_type,
                vx,
                vy,
                arm_cmd | circ_cmd,
            };

            encapsuleData(cmd_pac);
            lora_send(cmd_pac,DATAPAC_LEN);

        }
        osDelay(CTRL_POLL_MS);
    }
}

/**
 * @brief 建两个任务，在 osKernelStart() 之前调用
 * @note  返回 NULL 说明 FreeRTOS 堆不够，先把 configTOTAL_HEAP_SIZE 调大。
 */
void controllerTaskInit(void)
{
    adcTaskHandle  = osThreadNew(stickScanTask,   NULL, &adcTaskAttr);
    ctrlTaskHandle = osThreadNew(controllerMain,  NULL, &ctrlTaskAttr);
}

int isBtnPrs(trigger_t *btn) {
    updateBtn(btn);
    return !btn->stat;
}

/*基本指令发送结构：
 *按钮中断触发--中断函数设置标志位--回归主函数
 *主函数：中断标志成立：立即发送（状态变化发送）
 *      不成立：每50ms发送（心跳发送）
 *摇杆：每10ms判断adc读取值是否超过死区，超过则中断标志置1
 */

/*指令帧构建思路
 * 1byte type(可能有用？)
 * + 1byte int vx (100 ~ -100)
 * + 1byte int vy (100 ~ -100)
 * + 1byte aux(0.5byte 机械臂
 * + 0.5byte 左右旋和额外功能)( 从低到高bit0:左旋，bit1:右旋 )
 */

/*机械臂指令对照表
 *0x00 空闲
 *0x01 0x02 底座左/右对应摇杆横向
 *0x03 0x04 肩抬/肩压 对应摇杆纵向
 *0x05 0x06 肘伸/肘收 对应按钮arm1-2
 *0x07 0x08 爪开/爪合 对应按钮arm3-4
 *0x09 回中 对应摇杆按下
 */
