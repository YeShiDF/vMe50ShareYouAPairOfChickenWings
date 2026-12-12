
#include "controller.h"

#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "freq_def.h"



extern uint16_t databuf[4];

trigger_t trigger[BTN_NUM] = {
    {GPIOB,GPIO_PIN_7,1},
    {GPIOB,GPIO_PIN_6,1},
    {GPIOB,GPIO_PIN_5,1},
    {GPIOA,GPIO_PIN_8,1},
    {GPIOB,GPIO_PIN_15,1},
    {GPIOB,GPIO_PIN_14,1},
{GPIOB,GPIO_PIN_1,1},
{GPIOB,GPIO_PIN_0,1},


};

extern stick_t volatile stick[2];

void stickInit() {
    HAL_ADCEx_Calibration_Start(STICK_ADC_HANDLE);
    HAL_ADC_Start_DMA(STICK_ADC_HANDLE,(uint32_t*)databuf,4);
    __HAL_DMA_DISABLE_IT(&hdma_adc1,DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
}

void updateStickAdc(const int *x) {
    for (int i = 0; i < 2; i++) {
        stick[i].horizontalStat = x[i*2 + horizontal];
        stick[i].verticalStat   = x[i*2 + vertical];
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

uint8_t getModeCmd() {
    int c= 0;
    c = getBtnStatAll() & (1<<motionStick);
    return c?1:0;
}
#define MODE_BIT 2
uint8_t getAuxCmd() {
    int c= 0;
    c = getCircleCmd() | getModeCmd()<<MODE_BIT;
    return c;
}

/* 帧序号：每发一帧 +1。车端用 (readBuf[2]<<8)|readBuf[3] 取它，
 * 靠"序号是否更新"来过滤重帧/乱序帧，所以不能省。 */
static uint16_t s_tx_seq = 0;

void encapsuleData(uint8_t* data) {
    /* 数据区 4 字节：TYPE | vx | vy | AUX */
    uint8_t d[DATAPAC_LEN] = {
        PAC_HEAD,
        DATAPAC_LEN,
        (uint8_t)(s_tx_seq >> 8),       /* 序号高字节 */
        (uint8_t)(s_tx_seq & 0xFF),     /* 序号低字节 */
        data[0],
        data[1],
        data[2],
        data[3],
    };
    s_tx_seq++;


    uint8_t sum = 0;
    for (int i = 0; i < DATAPAC_LEN-1; i++) {
        sum += d[i];
    }
    d[DATAPAC_LEN-1] = sum;
    memcpy(data,d,DATAPAC_LEN);
    logInfo("encapsule cplt.");
}

static int maxabs(int a,int b) {
    return abs(a)>abs(b)?a:b;
}

static int clampSpd(int a) {
    return abs(a)>MAX_SPD?(a>0?MAX_SPD:-MAX_SPD):a;
}

#define STICK_MIDDLE_VALUE_PRESET 1600
int STICK_MIDDLE_VALUE = STICK_MIDDLE_VALUE_PRESET;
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
    return 0x00;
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
#define HEARTBEAT_MS       200       /* 无变化时的心跳周期(ms) */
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
#define STICK_DEADBAND_AT_MIDDLE_MV 400
#define STICK_ADC_MAX_DELTA_VALUE 100 //滤波器梯度限位值

#define IF_STICK_LEAVE_MIDDLE_SINGLE_DIRECTION(x) (ABS16(x - STICK_MIDDLE_VALUE)>STICK_DEADBAND_AT_MIDDLE_MV)
#define IF_STICK_LEAVE_MIDDLE(h,v) (IF_STICK_LEAVE_MIDDLE_SINGLE_DIRECTION(h)||IF_STICK_LEAVE_MIDDLE_SINGLE_DIRECTION(v))

/*摇杆扫描思路：
 *扫描任务每个周期扫描一次并记录（小区间）
 *一阶滤波器将所有扫描值检查，设置梯度上限并将变化率过大的扫描值限制在梯度内
 *二阶滤波器对每一定个（5个）周期的扫描值求均值并导出（大区间）
 *三阶滤波器负责对二阶导出的数据做中位死区处理，当数值在中位区内且变化率很小时直接归零，
 *若变化较大或超出中位区则记录并导出
 *四阶滤波器主要负责平滑化处理，目前暂不启用
 *
 *初始校准：
 *init函数内对摇杆进行多次（大概100-500）次小区间采样，
 *过滤明显超过中位死区范围的值，对所有值求平均并记为校准中位值
 *若采样到的有效值总数小于总采样次数的一定比例（75%），即判断此刻摇杆不处于中位，不设置校准值
 */

/*重构思路：stat应当是mv的二次函数
 */

#define STICK_VALUE_DETECTION_DELTA_RATE 10
#define STICK_AVER_COUNT_PERIOD_TIME 10
#define STICK_ADCV_TO_MV(v) (v * 3300 / 4096)

int stickADCCalibration() {
    uint32_t sum[4] = {0};
    int m = 0;

    for (int i = 0; i < 100; i++) {
        for (int j=0; j<4; j++) {
            sum[j] += databuf[j];
        }
        HAL_Delay(1);
    }

    for (int j=0; j<4; j++) {
        m += sum[j] / 100;
    }
    m /= 4;

    if (abs(m-STICK_MIDDLE_VALUE_PRESET) < 200) {
        STICK_MIDDLE_VALUE = m;
        return 1;
    }
    return 0;
}

void stickFilter() {
    static uint16_t s_mv[STICK_AVER_COUNT_PERIOD_TIME][4] = {0};
    static uint16_t prev[4] = {0};
    static int idx = 0;

    for (int i = 0; i < 4; i++) {
        s_mv[idx][i] = STICK_ADCV_TO_MV(databuf[i]);
    }
    idx ++;

    if (idx > STICK_AVER_COUNT_PERIOD_TIME - 1) {
        //平均处理
        int aver[4] = {0};
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < STICK_AVER_COUNT_PERIOD_TIME; j++) {
                aver[i] += s_mv[j][i];
            }
            aver[i] /= STICK_AVER_COUNT_PERIOD_TIME;
            aver[i] /= 2;//量化
            aver[i] *= 2;
            if (abs(prev[i] - aver[i])>STICK_DEADBAND_MV
                ) {
                evStickMoved = 1;
                if (!IF_STICK_LEAVE_MIDDLE_SINGLE_DIRECTION(aver[i])) {
                    aver[i] = STICK_MIDDLE_VALUE;
                }
            }
            prev[i] = aver[i];
        }
        updateStickAdc(aver);
        idx = 0;
    }

}


void stickScanTask(void *argument)
{
    (void)argument;




    for (;;) {

        stickFilter();


        static uint8_t rawBtn = 0, stableBtn = 0;
        uint8_t s = getBtnStatAll();
        if (s == rawBtn && s != stableBtn) {
            stableBtn = s;
            evBtnPressed = 1;
        }
        rawBtn = s;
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

            logInfo("Sending start...");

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
            uint8_t aux_cmd = getAuxCmd();
            uint8_t cmd_pac[DATAPAC_LEN] = {
                cmd_type,
                vx,
                vy,
                arm_cmd | aux_cmd,
            };

            encapsuleData(cmd_pac);
            lora_state_t a = lora_send(cmd_pac,DATAPAC_LEN);
            if (a == normal) {
                logInfo("send cplt with data:");
                logHex(cmd_pac,DATAPAC_LEN);
            }
            else {
                logError("send failed");
            }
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
 * bit 2 : 模式切换（待机-自动巡线-遥控）
 */

/*机械臂指令对照表
 *0x00 底座停
 *0x01 0x02 底座左/右对应摇杆横向
 *0x03 0x04 肩抬/肩压 对应摇杆纵向
 *0x05 0x06 肘伸/肘收 对应按钮arm1-2
 *0x07 0x08 爪开/爪合 对应按钮arm3-4
 *0x09 回中 对应摇杆按下
 */
