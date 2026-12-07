#include "cmd.h"

#include <stdint.h>
#include "buffer.h"
#include "string.h"
#include "chassis.h"
#include "cmsis_os2.h"

/*构建思路
 *拆分层：拆分序号和指令
 *控流层：对比序号，丢弃序列低的包
 *解析层：解析筛选过的包中指令和参数，将参数发给状态机或队列
 *保活层：每空闲200ms接收一次心跳，如果心跳超时太多说明丢了一帧，超时过久停车
 *
 */

static uint8_t readBuf[64] = {};

/* ---------------- 任务创建 ----------------
 * 放在这里的好处：换工程/重新生成代码时，不用在 CubeMX 里重新配任务，
 * 只要在 freertos.c 的 USER CODE BEGIN Init 里留一行 cmdInit() 即可。
 * stack_size 的单位是【字节】（CMSIS-RTOS2 约定，CubeMX 写成 128*4 也是字节）。 */
#define CMD_TASK_STACK_BYTES    1024u

static osThreadId_t s_cmdTask = NULL;

int cmdInit(void)
{
    if (s_cmdTask != NULL) return 0;      /* 幂等：重复调用不建第二个任务 */

    static const osThreadAttr_t attr = {
        .name       = "cmdRx",
        .stack_size = CMD_TASK_STACK_BYTES,
        .priority   = (osPriority_t) osPriorityAboveNormal,
    };

    s_cmdTask = osThreadNew(StartTaskCmdRx, NULL, &attr);
    return (s_cmdTask != NULL) ? 0 : -1;
}

static int pacGet() {//获取验证后的包，包括包头，帧长，校验位等
    memset(readBuf, 0, sizeof(readBuf));
    int a = bufGet(readBuf);
    return a == 0? 0:a;
}

static int cmdIsNew(int num) {
    static uint16_t last_seq = 0;
    static int lost_cnt = 0;
    if (lost_cnt>4) {
        lost_cnt=0;
        last_seq = num;
        return 1;
    }
    if (num - last_seq >=0) {
        last_seq = num;
        return 1;
    }
    lost_cnt++;
    return 0;
}

static int pacDivide(uint8_t* data,int len) {//拆分层
    uint8_t pac[len] = {};
    memset(pac, 0, sizeof(pac));
    for (int i = 0; i < len-5; i++) {
        pac[i] = readBuf[i+4];
    }
    int num = (readBuf[2]<<8) + readBuf[3];
    memcpy(data,pac,sizeof(pac)-5);
    return num;
}

static void cmdExecute(uint8_t* data) {
    if (data[0] == 0x10) {
        uint8_t c = data[3] & 0b00000011;
        c = c%3 ? c:0;
        chassisSetVelocity((int8_t)data[1],(int8_t)data[2],
            90*(c>0?(c == 2? -1:1):0));
        //TODO:给机械臂传参
    }
}

static int cmdHeartBeat(int if_cmd_rx_cplt) {
    //计时200ms，有指令传入则重置
    static uint32_t prev_rx_time = 0;
    if (!if_cmd_rx_cplt) {
        if ((int16_t)(HAL_GetTick() - prev_rx_time) > 400) {
            return 0;
        }
        return 1;
    }
    prev_rx_time = HAL_GetTick();
    return 1;
}

void StartTaskCmdRx(void *argument) {//指令接收任务
    (void)argument;  /* osThreadNew 传进来的参数，用不到 */
    static int linklost = 0;
    for (;;) {
        if (!cmdHeartBeat(0)) {
            /*TODO:RESET*/
            //下面只做了简单的停车
            if (!linklost) {
                chassisSetVelocity(0,0,0);
                linklost = 1;
            }
            else {
                linklost = 0;
            }
        }
        int len = pacGet();
        while (!len) {
            osDelay(10);
            cmdHeartBeat(0);
            len = pacGet();
        }
        uint8_t pac[32] = {0};
        int num = pacDivide(pac,len);
        if (!cmdIsNew(num)) continue;
        cmdExecute(pac);
        cmdHeartBeat(1);
    }
}
/*指令帧构建思路
 * 1byte type(可能有用？)
 * + 1byte int vx (100 ~ -100)
 * + 1byte int vy (100 ~ -100)
 * + 1byte aux(0.5byte 机械臂
 * + 0.5byte 左右旋和额外功能)( 从低到高bit0:左旋，bit1:右旋 )
 */
