
#ifndef F103C8TX_CHASSIS_H
#define F103C8TX_CHASSIS_H

#include "motor.h"

#define CHASSIS_MAX_RPM 600


/* 四轮编号 —— 必须和 motor.c / encoder.c 里的表顺序一致。
 *
 * 2026-12-07 实测（逐路给 60% 占空比、看哪个轮子转）+ 手转核对：
 *   索引 0 = 右前   索引 1 = 右后   索引 2 = 左前   索引 3 = 左后
 * 注意**不是**按"左边两个 + 右边两个"的顺序接的：硬件上 ch1/ch2 接的是右侧电机，
 * ch3/ch4 接的是左侧。所以这里不能想当然写成 leftFront 打头。
 * 名字只是给人看的，真正起作用的是"哪几个索引在同一侧"。 */
typedef enum {
    rightFront = 0,     /* ch1 / TIM1 */
    rightBack  = 1,     /* ch2 / TIM5 */
    leftFront  = 2,     /* ch3 / TIM3 */
    leftBack   = 3,     /* ch4 / TIM4 */
} motorLocation_t;

typedef enum {
    clockwise = 1,
    antiClockwise = -1,
} circleDirection_t;//顺时针为正转

void chassisInit();
void chassisClear();
int chassisSetSpdFront(int perc);
int chassisAddSpdFront(int perc);
int chassisSetCircle(int perc);
int chassisAddCircle(int perc);
void chassisSetVelocity(int front,int left,int antiClockWise);

/* 该路"车前进"对应的指令符号：右侧(0,1) = -1，左侧(2,3) = +1。
 * 里程/角度计算要用它把四路计数统一成"前进为正"，否则左右会互相抵消。
 * 测速、标定、里程计这类上层代码都该用这个，不要自己再写一套符号。 */
int chassisWheelDir(int i);

//DEBUG func
void chassisTurn(int antiClkDegree);
void chassisShortForward();

extern  int lx,ly;

#endif //F103C8TX_CHASSIS_H
