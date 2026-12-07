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

static void chassisUpdate() {
    for (int i = 0; i < 4; i++) {
        int spd = frontSpeed + ((i%2)? -antiClkwiseSpeed : antiClkwiseSpeed)
        + ((i==rightFront || i == leftBack)?leftSpeed:-leftSpeed);
        limitAbs(100,&spd);
        Motor_SetRpm(i,spd*CHASSIS_MAX_RPM/100.0f);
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
            sum += Motor_GetCount(i) - enc[i];
        }
        if (sum > shortFrwdCnts) break;
        osDelay(5);
    }
    chassisClear();
}