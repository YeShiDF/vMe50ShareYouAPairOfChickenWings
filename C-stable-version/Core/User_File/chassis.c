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
 * 左右轮的电气符号（每个轮子"往前推"对应的指令极性）
 * ---------------------------------------------------------------------------
 * motor.c / encoder.c 是队友的代码，里面没有"每路取反"的开关，也不想动它，
 * 所以统一在底盘这一层做符号归一，让全车只有一条约定：
 *
 *      spd > 0  ==  这个轮子把车往前推
 *
 * 实测得到的极性（2026-12-06，四路逐一核对）：
 *      i = leftFront(0)  左前  -> -1   （给正数反而往后转）
 *      i = rightFront(1) 右前  -> +1
 *      i = leftBack(2)   左后  -> -1
 *      i = rightBack(3)  右后  -> +1
 *
 * 也就是「偶数路取负、奇数路取正」，正好是 i % 2。
 * 注意这和"左侧/右侧"是同一件事：左边 {0,2} 需要负、右边 {1,3} 需要正，
 * 所以 chassisUpdate() 里 (i%2) 那一项算出来的旋转方向也是自洽的。
 *
 * 什么时候要改：换电机、对调电机线、或重接编码器 A/B 之后，
 * 手法是——四路给同一个正指令，看哪两路是倒着转的，就把那两路取反。
 * ------------------------------------------------------------------------ */
static inline int wheelDir(int i) {
    return (i % 2) ? +1 : -1;
}

static void chassisUpdate() {
    for (int i = 0; i < 4; i++) {
        int spd = frontSpeed + ((i%2)? -antiClkwiseSpeed : antiClkwiseSpeed)
        + ((i==rightFront || i == leftBack)?leftSpeed:-leftSpeed);
        limitAbs(100,&spd);
        Motor_SetRpm(i, wheelDir(i) * spd * CHASSIS_MAX_RPM / 100.0f);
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
            sum += ((i%2)?-1:1)*(Motor_GetCount(i) - cnt[i]);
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