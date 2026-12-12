#include "line.h"

#include "cmsis_os2.h"
#include "gpio.h"
#include "freertos_os2.h"
#include "cmd.h"        /* cmdGetMode()：判断当前是不是"自动"模式 */

/* 五路循迹传感器的引脚表。
 * 原来这里只有 extern、全工程没人定义，链接直接报
 *   undefined reference to `line'
 * 顺序必须和 line_num_t 一致：LL, LM, M, RM, RR。
 * stat 初值给 white（白底），lineInit() 里会再读一遍真实值。 */
line_t line[5] = {
    { white, LL, LINE_LL_PORT, LINE_LL_PIN },
    { white, LM, LINE_LM_PORT, LINE_LM_PIN },
    { white, M,  LINE_M_PORT,  LINE_M_PIN  },
    { white, RM, LINE_RM_PORT, LINE_RM_PIN },
    { white, RR, LINE_RR_PORT, LINE_RR_PIN },
};
int err = 0;

static int errGet();

static int readPin(line_num_t num) {
    return read(line[num].port, line[num].pin);
}

static int isBlack(line_num_t num) {
    return (readPin(num) == black);
}

static void lineClear() {
    err = 0;
    chassisSetVelocity(0, 0, 0);
}

static void lineUpdate() {
        chassisSetCircle(err * 10);
        chassisSetSpdFront((err == 0) ? 50 : 10);
}

void lineInit() {
    err = 0;
    for (int i = 0; i < 5; i++) errGet();
    lineClear();
}

static int readErr() {
    int error = 0;
    for (int i = 0; i < 5; i++) {
        line[i].stat = read(line[i].port, line[i].pin);
    }
    error = 3 * line[LL].stat + line[LM].stat - line[RM].stat - 3 * line[RR].stat;
    return error;
}

static int shift_right_discard_last(int *arr, size_t n, int fill) {
    if (arr == NULL || n == 0) return 0;

    const int dropped = arr[n - 1]; /* 先记下，下一步它就被覆盖 */

    /* 源 [0,n-2] 与目的 [1,n-1] 重叠且 dest > src，
       这种重叠只有 memmove 保证正确，memcpy 重叠属未定义行为 */
    memmove(arr + 1, arr, (n - 1) * sizeof *arr);

    arr[0] = fill;
    return dropped;
} //同上，移位数组
static int median5(const int *a) {
    int t[5];
    memcpy(t, a, sizeof t);

    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4 - i; j++)
            if (t[j] > t[j + 1]) {
                int tmp = t[j];
                t[j] = t[j + 1];
                t[j + 1] = tmp;
            }

    return t[2];
} //AI建议用中位数过滤噪声

static int errGet() {
    static int error[5] = {0};
    shift_right_discard_last(error, 5, readErr());
    err = median5(error);
    return err;
}

static void lineLost() {
    int blackCnt = isBlack(LL) + isBlack(LM) + isBlack(RM) + isBlack(RR);
    if (err == 0) {
        if (blackCnt == 0) {
            //真实丢线或虚线
            if (readPin(M) == black) return; //虚线
            int cnt = 0;
            while (1) {
                osDelay(10);
                if (++cnt > 10) break;
                if (readPin(M) == black) return;
            }
            //这里缺一些丢线后处理代码
        }
    }
}

void lineSimpleFollow() {
    osDelay(5);
    errGet(); //噪声处理，求误差众数
    if (err == 0) lineLost();
    lineUpdate();
}

//new code try

linetype_t lineTypeDetect() {
    //探测层
    int blackint = isBlack(LL) + isBlack(LM) + isBlack(RM) + isBlack(RR);
    if (blackint == 0) return noneLine; //完全丢线
    if (blackint == 4) return branchLine; //岔道
    if (blackint == 3) {
        if (isBlack(RR)) {
            return rightLine;
        }
        if (isBlack(LL)) {
            return leftLine;
        }
    }
    return normalLine;
}

action_t route[MAX_OPERATOR_SIZE] = {0};
int writeIndex = 0, readIndex = 0;

void lineAddOperator(action_t action) {
    if (writeIndex >= MAX_OPERATOR_SIZE-1) return;
    route[writeIndex] = action;
    writeIndex++;
}

int wakeFlag = 0;

void lineWake() {
    wakeFlag = 0;
}

static int op_ready(action_t operation) {//判断层
    switch (operation) {
        case none:
            return 0;
        case follow:
        case waituntil:
        case stopping:
            return 1;
        case shortfrwd:
            return lineTypeDetect() == branchLine;
        case turnright:
            return (lineTypeDetect() == rightLine || lineTypeDetect() == branchLine);
        case turnleft:
            return (lineTypeDetect() == leftLine || lineTypeDetect() == branchLine);
        case autoturn:
            return (lineTypeDetect() == rightLine || lineTypeDetect() == leftLine);
        case atbranchWaituntil:
            return (lineTypeDetect()==branchLine);
        default:
            return 1;
    }
}

static int op_done(action_t operation,action_t next) {
    switch (operation) {
        case none:
            return 1;//无结束标志
        case follow:
            return op_ready(next);
        case atbranchWaituntil:
            return !wakeFlag;
        case turnright:
        case turnleft:
        case autoturn:
        case shortfrwd:
            return 1;
        case waituntil:
            return !wakeFlag;
        case stopping:
            return 0;
        default:
            return 1;
    }
}

static int running = 0;
void lineOperate() {
    //执行层，负责接收判断层信号，执行当前运动元，
    //首个运动元不检测开始标志
    if (readIndex > MAX_OPERATOR_SIZE-1) {lineSimpleFollow();return;}

    if (!op_ready(route[readIndex])) {lineSimpleFollow();return;}//检测运动元开始标志

    action_t op = route[readIndex],next = none;
    if (readIndex < writeIndex) next = route[readIndex+1];
    if (!running) {//单次执行运动元
        switch (op) {
            case follow:
                break;
            case turnleft:
                lineClear();
                chassisTurn(90);
                break;
            case turnright:
                lineClear();
                chassisTurn(-90);
                break;
            case atbranchWaituntil:
            case waituntil:
                lineClear();
                wakeFlag = 1;
                break;
            case autoturn:
                chassisTurn(90*(lineTypeDetect() == leftLine?1:-1));
                break;
            case shortfrwd:
                chassisShortForward();
                break;
            case stopping:
                lineClear();
                osDelay(osWaitForever);
            default:
                return;
        }
        running = 1;
    }
    if (op == follow) lineSimpleFollow();

    if (!op_done(op,next)) {
        return;
    }

    running = 0;
    readIndex++;
    //当检测到结束标志，则列表滚动更新

}

//规划层，负责规划运动元顺序和组合，接收探测层信息

static void lineFirstSet() {
    lineAddOperator(follow);
    lineAddOperator(atbranchWaituntil);
}

static void lineLeftSet() {
    lineAddOperator(turnleft);
    lineAddOperator(follow);
    lineAddOperator(turnright);
    lineAddOperator(follow);
    lineAddOperator(turnright);
    lineAddOperator(follow);
    lineAddOperator(turnleft);
}

static void lineRightSet() {
    lineAddOperator(turnright);
    lineAddOperator(follow);
    lineAddOperator(turnleft);
    lineAddOperator(follow);
    lineAddOperator(turnleft);
    lineAddOperator(follow);
    lineAddOperator(turnright);
}

static void lineMidSet() {
    lineAddOperator(follow);
    for (int i = 0;i<8;i++) {//这里的重复次数需要实测
        lineAddOperator(autoturn);
        lineAddOperator(follow);
    }
    //此处可能需要补充一些处理
    lineAddOperator(shortfrwd);
}

static void lineCircleSet() {

}

void lineSchedule() {
    //初始化
    memset(route, 0, sizeof(route));
    writeIndex = 0;
    readIndex = 0;
    //加入刚开始时（第一岔道）运动元
    lineFirstSet();

    //接收视觉模块信息，更新岔道选择和运动元，唤醒底盘

    /*TODO 等待视觉信息*/
    lineMidSet();//调试选项，可更改

    //更新圆，隧道，建造区信息

    lineAddOperator(stopping);
}

void StartLineTask() {
    lineInit();
    lineClear();
    lineSchedule();

    /* 只有"自动"模式才允许循迹接管底盘。
     * 原来是无条件 lineOperate()，导致一上电循迹就开始自己跑，
     * 遥控（cmdRx）发什么都会被它盖掉 —— 车根本不听摇杆。
     * 离开自动模式的那一刻主动停一次车，别让上一次的速度留着。 */
    int was_auto = 0;

    for (;;) {
        if (cmdGetMode() == CMD_MODE_AUTO) {
            was_auto = 1;
            lineOperate();
            osDelay(10);
        } else {
            if (was_auto) {
                was_auto = 0;
                chassisSetVelocity(0, 0, 0);
            }
            osDelay(20);
        }
    }
}