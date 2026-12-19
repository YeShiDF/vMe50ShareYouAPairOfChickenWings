#include "cmd.h"

#include <stdint.h>
#include <stdio.h>

#include "buffer.h"
#include "string.h"
#include "chassis.h"
#include "cmsis_os2.h"
#include "lora.h"        /* 接收看门狗：lora_local / lora_receive */

/*构建思路
 *拆分层：拆分序号和指令
 *控流层：对比序号，丢弃序列低的包
 *解析层：解析筛选过的包中指令和参数，将参数发给状态机或队列
 *保活层：每空闲200ms接收一次心跳，如果心跳超时太多说明丢了一帧，超时过久停车
 *
 *TODO：上电进入待机阶段，按下移动控制摇杆启动自动阶段（巡线+视觉+二段巡线+放机械臂）
 *思路：接收器按心跳启动但是不停车。接收到摇杆按下启动信号则切换巡线并正常运行，期间如果再次接收到摇杆信号（无论巡线是否结束）都切换遥控模式
 *note：摇杆按下需要很大力（大概100N），所以不用担心误触
 *指令执行器在待机阶段和自动阶段都不执行遥控代码，只忙等摇杆启动信号，第一次转自动，第二次转遥控
 */



static uint8_t readBuf[64] = {};

/* ---------------- 任务创建 ----------------
 * 放在这里的好处：换工程/重新生成代码时，不用在 CubeMX 里重新配任务，
 * 只要在 freertos.c 的 USER CODE BEGIN Init 里留一行 cmdInit() 即可。
 * stack_size 的单位是【字节】（CMSIS-RTOS2 约定，CubeMX 写成 128*4 也是字节）。 */
#define CMD_TASK_STACK_BYTES    (256*4u)

static osThreadId_t s_cmdRxTask = NULL;
static osThreadId_t s_cmdHeartBeatTask = NULL;


volatile Cmd_Heart_Beat_Stat_t g_cmdHeartBeatStat = Heart_Beat_Normal;

int cmdInit(void)
{

    if (s_cmdRxTask != NULL || s_cmdHeartBeatTask != NULL) {
        return 0;
    }

    static const osThreadAttr_t attr = {
        .name       = "cmdRx",
        .stack_size = CMD_TASK_STACK_BYTES,
        .priority   = (osPriority_t) osPriorityAboveNormal,
    };

    s_cmdRxTask = osThreadNew(StartTaskCmdRx, NULL, &attr);

    static const osThreadAttr_t attr_HeartBeat = {
        .name = "cmdHeartBeat",
        .stack_size = CMD_TASK_STACK_BYTES,
        .priority   = (osPriority_t) osPriorityHigh,
    };

    s_cmdHeartBeatTask = osThreadNew(StartTaskCmdHeartBeat, NULL, &attr_HeartBeat);

    if (s_cmdRxTask == NULL || s_cmdHeartBeatTask == NULL) {
        logError("Cmd:Failed to Create Task");
        return -1;
    }

    logInfo("Cmd:Tasks Created");
    return 0;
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
#define AUX_MODE_BIT 2

typedef enum {
    Standby_Mode,
    Line_Follow_Mode,
    Remote_Control_Mode,
}Car_Motion_Step_t;

static volatile Car_Motion_Step_t step = Standby_Mode;//循迹调试改成follow


static uint8_t s_aux_prev = 0;


static void cmdModeTick(uint8_t aux)
{
    if (aux && !s_aux_prev) {

        logInfo("Cmd:Get Mode Cmd");

        if (step == Standby_Mode) {

            step = Remote_Control_Mode;

            logInfo("Cmd: change mode from stby to remote control");

        } else if (step == Line_Follow_Mode) {

            step = Remote_Control_Mode;

            logInfo("Cmd: change mode from autofollow to remote");
        } else {

            step = Line_Follow_Mode;

            logInfo("Cmd: change mode from remote to autofollow");
        }
        chassisSetVelocity(0, 0, 0);

    }
    s_aux_prev = aux;
}

cmd_mode_t cmdGetMode(void)
{
    return (cmd_mode_t)step;
}

/* 遥控速度映射：
 *   MAX_SPEED_REMOTE_MODE 是横移/旋转轴摇杆满推时的底盘速度百分比；
 *   前后轴在此基础上单独乘 REMOTE_THROTTLE_GAIN_NUM / REMOTE_THROTTLE_GAIN_DEN
 *   （当前 1.5 倍，满推 10% → 15%），仅影响前进/后退，横移与旋转保持原速。
 * 不要直接改 MAX_SPEED_REMOTE_MODE，否则左右摇杆旋转也会一起变快。 */
#define MAX_SPEED_REMOTE_MODE 10
#define REMOTE_THROTTLE_GAIN_NUM 3
#define REMOTE_THROTTLE_GAIN_DEN 2
#define GET_REMOTE_MODE_SPEED(perc) ((int8_t)(perc) * MAX_SPEED_REMOTE_MODE / 100)
#define GET_REMOTE_MODE_THROTTLE(perc) \
    ((int)(int8_t)(perc) * MAX_SPEED_REMOTE_MODE * REMOTE_THROTTLE_GAIN_NUM / (100 * REMOTE_THROTTLE_GAIN_DEN))

/* 机械臂指令只在"变化的那一帧"下发：
 *   上升沿 0 -> X ：发 X，动作开始
 *   下降沿 X -> 0 ：发 prev（X），通知对方关闭这个动作
 *   直接切换 X -> Y：先发 X（下降沿），再发 Y（上升沿）
 * 按住期间同样的码不再重复发。 */
static uint8_t s_lastArmCmd = 0x00;

void armCmdConsole(uint8_t cmd)
{
    uint8_t prev = s_lastArmCmd;

    if (cmd == prev) return;   /* 没变化 -> 不是边沿，不发 */

    s_lastArmCmd = cmd;

    if (prev != 0x00) {
        Arm_Post(prev);        /* 下降沿：把上一条发出去（同一码再收到一次 = 停该关节） */
    }
    Arm_Post(cmd);             /* 新指令，0x00 也要发：arm.c 用 0x00 停底座 */
}

static void cmdExecute(uint8_t* data) {

    if (data[0] != CMD_TYPE_MOTION) return;


    cmdModeTick((data[3] & (1u << AUX_MODE_BIT)) ? 1u : 0u);


    if (step != Remote_Control_Mode) {
        return;
    };


    uint8_t c = data[3] & 0b00000011;
    c = c%3 ? c:0;
    int rotBtn = 90 * (c > 0 ? (c == 2 ? -1 : 1) : 0);   /* 按键：±90% 高速旋转 */

#if CMD_DRIVE_SCHEME == 0
    /* 旧：四向平移（左右摇杆 = 横移） */
    chassisSetVelocity(GET_REMOTE_MODE_THROTTLE(data[1]),
        GET_REMOTE_MODE_SPEED(data[2]),
        rotBtn);
#else
    /* 新：前后 + 摇杆左右 = 旋转（左推 = 左转/逆时针，正号）；有按键旋转时优先按键 */
    {
        int rot = (rotBtn != 0) ? rotBtn
                                : CMD_STICK_ROT_GAIN * GET_REMOTE_MODE_SPEED(data[2]);
        chassisSetVelocity(GET_REMOTE_MODE_THROTTLE(data[1]), 0, rot);
    }
#endif

    // uint8_t d[50] = {0};
    // sprintf(d,"Cmd:Chassis set F:%d L:%d",(int8_t)data[1],(int8_t)data[2]);
    // logInfo(d);
    //TODO：检查底盘

    //TODO:给机械臂传参
    armCmdConsole(data[3]>>4);

    // uint8_t d[50] = {0};
    // sprintf(d,"Cmd:ARM set %02x",data[3]>>4);
    // logInfo(d);
}
//0x00变成底座关了

//心跳任务，负责按心跳周期检查命令
//思路：
/*如果不在遥控模式，则持续等待，不触发失活报告
 *如果在遥控模式，每个周期忙等rx标志，等到重置，超时触发失活报告和停车
 */
/* 最后一次收到有效帧的时刻。
 * volatile 是必须的：Rx 任务写、心跳任务读。少了它，编译器可以证明这个 static
 * 变量的地址没有外泄，于是把值缓存在寄存器里跨过 osDelay()/HAL_GetTick() 调用，
 * 心跳任务就会一直读到旧值（要么永远不报失联，要么第一次就误报）。 */

static volatile uint32_t g_prev_rx_time = 0;

void cmd_Alive() {
    g_prev_rx_time = HAL_GetTick();
    if (g_cmdHeartBeatStat == Heart_Beat_Lost) g_cmdHeartBeatStat = Heart_Beat_Normal;
}



void StartTaskCmdHeartBeat(void *argument) {


    for (;;) {
        osDelay(20);

        if (step != Remote_Control_Mode) {
            g_cmdHeartBeatStat = Heart_Beat_Normal;
            continue;
        }

        if (HAL_GetTick() - g_prev_rx_time > CMD_TIMEOUT_MS && g_cmdHeartBeatStat == Heart_Beat_Normal) {
            g_cmdHeartBeatStat = Heart_Beat_Lost;

            logWarn("Cmd:Heart Beat Lost");

            chassisSetVelocity(0, 0, 0);
        }
    }
}

void StartTaskCmdRx(void *argument) {//指令接收任务
    (void)argument;  /* osThreadNew 传进来的参数，用不到 */

    logInfo("Cmd:Rx task started");

    for (;;) {


        int len = pacGet();
        while (len == 0) {
            /* 看门狗：接收链若被意外停掉（DMA 停、状态机卡在非 BUSY_RX），
             * 每约 500 ms 自己接回来一次，否则会永久收不到 */
            static int wd = 0;
            if (++wd >= 50) {
                wd = 0;
                if (lora_local.huart->RxState != HAL_UART_STATE_BUSY_RX) {
                    lora_state_t a =lora_receive();
                    if (a != normal) logError("Cmd:Lora receive error");
                }
            }
            osDelay(10);
            len = pacGet();
        }


        uint8_t pac[32] = {0};
        int num = pacDivide(pac,len);
        if (!cmdIsNew(num)) continue;


        logHex(pac,len);

        g_prev_rx_time = HAL_GetTick();

        if (g_cmdHeartBeatStat == Heart_Beat_Lost) {
            g_cmdHeartBeatStat = Heart_Beat_Normal;

            logInfo("Cmd:Heart Beat Reconnect");
        }


        cmdExecute(pac);


    }
}


/*指令帧构建思路
 * 1byte type 0x10(可能有用？)
 * + 1byte int vx (100 ~ -100)
 * + 1byte int vy (100 ~ -100)
 * + 1byte aux(0.5byte 机械臂
 * + 0.5byte 左右旋和额外功能)( 从低到高bit0:左旋，bit1:右旋 )
 */
