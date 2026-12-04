#include "cmd.h"

#include <stdint.h>
#include "buffer.h"
#include "string.h"
#include "chassis.h"

/*构建思路
 *拆分层：拆分序号和指令
 *控流层：对比序号，丢弃序列低的包
 *解析层：解析筛选过的包中指令和参数，将参数发给状态机或队列
 *保活层：每空闲200ms接收一次心跳，如果心跳超时太多说明丢了一帧，超时过久停车
 *
 */

static uint8_t readBuf[64] = {};
static int len = 0,datalen = 0;

void StartTaskCmdRx() {//指令接收任务

    for (;;) {

    }
}

static int pacGet() {//获取验证后的包，包括包头，帧长，校验位等
    memset(readBuf, 0, sizeof(readBuf));
    int a = cmdGet(readBuf);
    return a == 0? 0:a;
}

static int cmdIsNew(int num) {
    static uint16_t last_seq = 0;
    static int lost_cnt = 0;
    if (lost_cnt>4) {
        lost_cnt=0;
        return 1;
    }
    if (num - last_seq >=0) {
        last_seq = num;
        return 1;
    }
    lost_cnt++;
    return 0;
}

static int pacDevide(uint8_t* data) {//拆分层
    uint8_t pac[len] = {};
    memset(pac, 0, sizeof(pac));
    for (int i = 0; i < len-5; i++) {
        pac[i] = readBuf[i+4];
    }
    int num = (readBuf[2]<<8) + readBuf[3];
    memcpy(data,pac,sizeof(pac));
    return num;
}



static void cmdExecute(uint8_t* data) {
    if (data[0] == 0x10) {
        chassisSetVelocity(data[1],data[2],0);
        uint8_t c = data[3] & 0b00000011;
        c = c%3 ? c:0;
        chassisSetCircle(90*(c>0?(c == 2? -1:1):0));
        //TODO:给机械臂传参
    }
}

static void cmdHeartBeat() {

}
/*指令帧构建思路
 * 1byte type(可能有用？)
 * + 1byte int vx (100 ~ -100)
 * + 1byte int vy (100 ~ -100)
 * + 1byte aux(0.5byte 机械臂
 * + 0.5byte 左右旋和额外功能)( 从低到高bit0:左旋，bit1:右旋 )
 */
