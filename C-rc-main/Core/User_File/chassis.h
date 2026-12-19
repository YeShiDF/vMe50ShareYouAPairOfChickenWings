
#ifndef F103C8TX_CHASSIS_H
#define F103C8TX_CHASSIS_H

#include <stdint.h>

#include "motor.h"

#define CHASSIS_MAX_RPM 600


/* 四轮编号 —— 必须和 motor.c / encoder.c 里的表顺序一致。
 *
 * 2026-12-07 实测（逐路给 60% 占空比、看哪个轮子转）+ 手转核对：
 *   索引 0 = 右前   索引 1 = 右后   索引 2 = 左前   索引 3 = 左后
 * 注意**不是**按"左边两个 + 右边两个"的顺序接的：硬件上 ch1/ch2 接的是右侧电机，
 * ch3/ch4 接的是左侧。所以不能想当然写成 leftFront 打头。
 * 真正起作用的是"哪几个索引在同一侧"，名字只是给人看的。 */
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

void chassisInit(void);
int chassisSetSpdFront(int perc);
int chassisAddSpdFront(int perc);
int chassisSetCircle(int perc);
int chassisAddCircle(int perc);
void chassisSetVelocity(int front,int left,int antiClockWise);

/* ---- 自动巡线专用接口 ----------------------------------------------------
 * chassisSetAutoVelocity：三轴一次原子提交，只在 cmdGetMode()==CMD_MODE_AUTO 时生效；
 *                         模式切走后迟到的巡线写入会被直接丢弃，不会覆盖遥控指令。
 * chassisGetTravelCounts：四轮里程按 wheelDir 统一符号后的带符号和，
 *                         line_motion / mission 只认这一个里程量，不复制方向表。
 * 旧的阻塞动作 chassisTurn()/chassisShortForward() 已删除，自动路径不再使用。
 * ------------------------------------------------------------------------ */
void chassisSetAutoVelocity(int front, int left, int antiClockWise);
int32_t chassisGetTravelCounts(void);
/* 差速转向累计计数：右轮和 - 左轮和（带 wheelDir 符号），+ 表示逆时针/左转。
 * 用于原地转定角/标定（正转时 right 前、left 后，因此相减为正）。 */
int32_t chassisGetTurnCounts(void);

//DEBUG func
extern  int lx,ly;

#endif //F103C8TX_CHASSIS_H
