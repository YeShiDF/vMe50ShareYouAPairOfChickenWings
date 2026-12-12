#include "chassis.h"

#include <stdlib.h>

#include "cmsis_os2.h"

int lx = 150;
int ly = 150;

static void chassisUpdate();
int antiClkwiseSpeed,frontSpeed,leftSpeed;
void chassisInit() {
    for (int i = 0; i < 4; i++) {
        Motor_SetRpm(i,0);
    }
    antiClkwiseSpeed = 0;
    frontSpeed = 0;
    leftSpeed = 0;
    chassisUpdate();
}

void chassisClear() {
    antiClkwiseSpeed = 0;
    frontSpeed = 0;
    leftSpeed = 0;
    chassisUpdate();
}

static int limitAbs(int n,int *target) {
    if (abs(*target) > n) {
        *target = (*target>0)?n:-n;
    }
    return *target;
}

/* ---------------------------------------------------------------------------
 * 每个轮子"往前推"对应的指令极性
 * ---------------------------------------------------------------------------
 * motor.c / encoder.c 是队友的代码，没有"每路取反"的开关，所以符号统一放这一层，
 * 让全车只有一条约定：  spd > 0  ==  这个轮子把车往前推
 *
 * 2026-12-07 实测（逐路 60% 占空比，看四个轮子各自往哪转）：
 *   索引 0 右前、1 右后：正占空比 → 轮子往后转   → 取 -1
 *   索引 2 左前、3 左后：正占空比 → 轮子往前转   → 取 +1
 *
 * 换电机、对调电机线、重接编码器之后要重新标定：四路给同一个正指令，
 * 看哪两个轮子是倒着转的，就把那两个索引的符号翻过来。
 * ------------------------------------------------------------------------ */
static inline int wheelDir(int i) {
    return (i == rightFront || i == rightBack) ? -1 : +1;
}

/* 对外公开版本：台架测试、里程计、标定程序要用同一套符号 */
int chassisWheelDir(int i) {
    return wheelDir(i);
}

static void chassisUpdate() {
    /* 每个轮子上一次下发的目标（rpm）。
     * 为什么要缓存：Motor_SetRpm() 内部会 PID_Reset()，如果每 10 ms 都重新下发
     * 同样的值，积分会被反复清空，速度环就只剩比例项、永远有静差。
     * 直线保持、定角转弯这类要连续刷新目标的算法，会因此彻底失效。 */
    static float s_last[4] = { 1e9f, 1e9f, 1e9f, 1e9f };

    for (int i = 0; i < 4; i++) {
        int spd = frontSpeed
        /* 旋转项：左侧往前、右侧往后（正数 = 顺时针）。
           以前写成 (i%2)，是按"0=左前、1=右前"的老假设排的；
           实际 0/1 是右侧、2/3 是左侧，必须按左右判断，不能按奇偶。 */
        + ((i==leftFront || i == leftBack) ? antiClkwiseSpeed : -antiClkwiseSpeed)
        /* 横移项：麦轮 X 型，右前和左后同向、左前和右后同向 */
        + ((i==rightFront || i == leftBack)?leftSpeed:-leftSpeed);
        limitAbs(100,&spd);

        float rpm = wheelDir(i) * spd * CHASSIS_MAX_RPM / 100.0f;
        if (rpm != s_last[i]) {           /* 目标真的变了才下发 */
            s_last[i] = rpm;
            Motor_SetRpm(i, rpm);
        }
    }
}

int chassisSetSpdFront(int perc) {
    limitAbs(100,&perc);
    frontSpeed = perc;
    chassisUpdate();
    return frontSpeed;
}

int chassisAddSpdFront(int perc) {
    limitAbs(100,&perc);
    frontSpeed += perc;
    limitAbs(100,&frontSpeed);
    chassisUpdate();
    return frontSpeed;
}

int chassisSetSpdLeft(int perc) {
    limitAbs(100,&perc);
    leftSpeed = perc;
    chassisUpdate();
    return leftSpeed;
}

int chassisAddSpdLeft(int perc) {
    limitAbs(100,&perc);
    leftSpeed += perc;
    limitAbs(100,&leftSpeed);
    chassisUpdate();
    return leftSpeed;
}

int chassisSetCircle(int perc) {
    limitAbs(100,&perc);
    antiClkwiseSpeed = perc;
    chassisUpdate();
    return antiClkwiseSpeed;
}

int chassisAddCircle(int perc) {
    limitAbs(100,&perc);
    antiClkwiseSpeed += perc;
    limitAbs(100,&antiClkwiseSpeed);
    chassisUpdate();
    return antiClkwiseSpeed;
}

void chassisSetVelocity(int front,int left,int antiClockwise) {
    frontSpeed = front;
    leftSpeed = left;
    antiClkwiseSpeed = antiClockwise;
    limitAbs(100,&frontSpeed);
    limitAbs(100,&leftSpeed);
    limitAbs(100,&antiClkwiseSpeed);
    chassisUpdate();
}

int angle90enc = 6200;

//直角转弯
void chassisTurn(int antiClkDegree) {//逆时针为正
    limitAbs(360,&antiClkDegree);
    int enc = antiClkDegree* angle90enc / 90;
    int cnt[4] = {0};
    for (int i = 0; i < 4; i++) {
        cnt[i] = Motor_GetCount(i);
    }

    chassisSetSpdFront(0);
    chassisSetCircle((antiClkDegree>0)?50:-50);
    while (1) {
        int sum= 0;
        for (int i = 0; i < 4; i++) {
            /* 用 wheelDir 而不是 (i%2)：旋转时左右两侧计数方向相反，
               乘上各自的方向符号后才能真正累加，否则会互相抵消、永远退不出去 */
            sum += wheelDir(i) * (Motor_GetCount(i) - cnt[i]);
        }
        sum = abs(sum) - abs(enc);
        if (sum > 0) break;
        osDelay(2);

    }
    chassisSetCircle(0);
}

int shortFrwdCnts = 8000;
void chassisShortForward() {
    chassisClear();
    chassisSetSpdFront(20);

    int enc[4] = {0};
    for (int i = 0; i < 4; i++) {
        enc[i] = Motor_GetCount(i);
    }
    while (1) {
        int sum = 0;
        for (int i = 0; i < 4; i++) {
            /* 右侧是负指令，计数也是负的，所以这里也要按 wheelDir 取号，
               否则四路相加会互相抵消，永远到不了 shortFrwdCnts */
            sum += wheelDir(i) * (Motor_GetCount(i) - enc[i]);
        }
        if (sum > shortFrwdCnts) break;
        osDelay(5);
    }
    chassisClear();
}