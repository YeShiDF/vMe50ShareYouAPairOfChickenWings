#include "chassis.h"

#include <stdlib.h>
#include <math.h>

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#include "cmd.h"        /* cmdGetMode()：区分 AUTO 与手动控制权 */

int lx = 150;
int ly = 150;

static void chassisUpdate(void);
int antiClkwiseSpeed, frontSpeed, leftSpeed;

void chassisInit(void)
{
    for (int i = 0; i < 4; i++) {
        Motor_SetRpm(i, 0);
    }
    antiClkwiseSpeed = 0;
    frontSpeed = 0;
    leftSpeed = 0;
    chassisUpdate();
}

/* ---------------------------------------------------------------------------
 * 每个轮子"往前推"对应的指令极性
 * ---------------------------------------------------------------------------
 * motor.c / encoder.c 没有"每路取反"的开关，所以符号统一放在这一层，
 * 让全车只有一条约定：  spd > 0  ==  这个轮子把车往前推
 *
 * 2026-12-07 实测（逐路 60% 占空比，看四个轮子各自往哪转）：
 *   索引 0 右前、1 右后：正占空比 → 轮子往后转   → 取 -1
 *   索引 2 左前、3 左后：正占空比 → 轮子往前转   → 取 +1
 *
 * 换电机、对调电机线、重接编码器之后要重新标定：四路给同一个正指令，
 * 看哪两个轮子倒着转，就把那两个索引的符号翻过来。
 * ------------------------------------------------------------------------ */
static inline int wheelDir(int i) {
    return (i == rightFront || i == rightBack) ? -1 : +1;
}

static int limitAbs(int n,int *target) {
    if (abs(*target) > n) {
        *target = (*target>0)?n:-n;
    }
    return *target;
}

/* ---------------- 直行纠偏 ------------------------------------------------
 * 2026-12-16 实测：负载差跟着物理轮子走（换位后大的一侧换边），左右轮机械负载不同，
 * 纯直行时左右轮速差 10~20%，车往一侧偏。
 * 这里用左右两组的实际轮速差做慢积分，微调四轮转速目标：
 *   trim > 0（左快）：左轮目标 −trim，右轮目标 +trim
 *   （四轮都减 trim 即可：前进时右轮 rpm_target 本来是负的，减 trim 就是更快）
 * 只在遥控模式的纯直行（有前进、无旋转、无横移）时更新，其它情况迅速回零。 */
#define STRAIGHT_TRIM_MAX   40.0f   /* 最多修正 ±40 rpm（约满速的 13%） */
#define STRAIGHT_TRIM_KI    0.0f   /* 试验：暂时关纠偏，先确认电机本身对不对称 */
#define STRAIGHT_TRIM_KP    0.0f   /* 即时阻尼：转速差的 25% 立刻折成差速修正，
                                     * 不必等积分慢慢攒，压掉"先左转再右转"的摆动 */

static float s_straightTrim = 0.0f;   /* 积分项（消除稳态差） */
static float s_trimOut      = 0.0f;   /* 本次实际施加的纠偏量 = 积分 + 即时阻尼 */

static void straightTrimUpdate(void)
{
    /* 只在有一定前进速度（>20%）的纯直行里学习纠偏量；
     * 小摇杆量时不学（否则会把纠偏学歪，轻推时又去压小目标）。
     * front 符号已按车头方向翻转，正反向都可学（原先前向才能学）。 */
    if (cmdGetMode() == CMD_MODE_REMOTE && abs(frontSpeed) >= 3 &&
        leftSpeed == 0 && antiClkwiseSpeed == 0) {
        float l = (fabsf(g_motor[leftFront].rpm) + fabsf(g_motor[leftBack].rpm)) * 0.5f;
        float r = (fabsf(g_motor[rightFront].rpm) + fabsf(g_motor[rightBack].rpm)) * 0.5f;
        float d = l - r;

        s_straightTrim += STRAIGHT_TRIM_KI * d;
        if (s_straightTrim >  STRAIGHT_TRIM_MAX) s_straightTrim =  STRAIGHT_TRIM_MAX;
        if (s_straightTrim < -STRAIGHT_TRIM_MAX) s_straightTrim = -STRAIGHT_TRIM_MAX;
        s_trimOut = s_straightTrim + STRAIGHT_TRIM_KP * d;   /* 比例阻尼 + 积分 */
    } else {
        s_straightTrim *= 0.7f;            /* 非直行：快速回零 */
        if (fabsf(s_straightTrim) < 0.1f) s_straightTrim = 0.0f;
        s_trimOut = s_straightTrim;
    }
}

static void chassisUpdate(void) {
    /* 上一次给每个轮子下发的目标（rpm）。
     * 为什么缓存：Motor_SetRpm() 只在起步/停车时清积分；巡线和遥控都以
     * 10ms 级别下发同样的目标，如果每次都重新写目标没有必要。只在变化时下发。 */
    static float s_last[4] = { 1e9f, 1e9f, 1e9f, 1e9f };

    straightTrimUpdate();

    for (int i = 0; i < 4; i++) {
        int spd = frontSpeed
        /* 旋转项：逆时针(左转)=左侧轮后退、右侧轮前进。
         * 2026-12-19 实车 TURN(+1) 与遥控左旋均实测为右转，确认原符号反了；
         * 这里整体取反后 antiClkwiseSpeed>0 才真正是逆时针/左转。 */
        + ((i==leftFront || i == leftBack) ? -antiClkwiseSpeed : antiClkwiseSpeed)
        /* 横移项：麦轮 X 型，右前和左后同向、左前和右后同向 */
        + ((i==rightFront || i == leftBack)?leftSpeed:-leftSpeed);
        limitAbs(100,&spd);

        float rpm = wheelDir(i) * spd * CHASSIS_MAX_RPM / 100.0f;
        if (cmdGetMode() == CMD_MODE_REMOTE && frontSpeed != 0) {
            /* 直行纠偏：纠偏量最多占目标的 25%。
             * 方向跟着 frontSpeed 符号走（前进/后退都要纠，原来是写死前进）。 */
            float t   = s_trimOut;
            float lim = fabsf(rpm) * 0.25f;
            if (t >  lim) t =  lim;
            if (t < -lim) t = -lim;
            rpm -= (frontSpeed > 0) ? t : -t;
        }
        if (rpm != s_last[i]) {
            s_last[i] = rpm;
            Motor_SetRpm(i, rpm);
        }
    }
}

/* 调用者必须已经关中断/持锁，并且已完成模式检查 */
static void chassisApply(int front, int left, int antiClockwise)
{
    frontSpeed = front;
    leftSpeed = left;
    antiClkwiseSpeed = antiClockwise;
    limitAbs(100, &frontSpeed);
    limitAbs(100, &leftSpeed);
    limitAbs(100, &antiClkwiseSpeed);
    chassisUpdate();
}

/* ---------------- 手动/调试接口：AUTO 模式下拒绝非零写入 ---------------- */

int chassisSetSpdFront(int perc) {
    limitAbs(100,&perc);
    taskENTER_CRITICAL();
    if (cmdGetMode() != CMD_MODE_AUTO) {
        frontSpeed = perc;
        chassisUpdate();
    }
    int ret = frontSpeed;
    taskEXIT_CRITICAL();
    return ret;
}

int chassisAddSpdFront(int perc) {
    limitAbs(100,&perc);
    taskENTER_CRITICAL();
    if (cmdGetMode() != CMD_MODE_AUTO) {
        frontSpeed += perc;
        limitAbs(100,&frontSpeed);
        chassisUpdate();
    }
    int ret = frontSpeed;
    taskEXIT_CRITICAL();
    return ret;
}

int chassisSetSpdLeft(int perc) {
    limitAbs(100,&perc);
    taskENTER_CRITICAL();
    if (cmdGetMode() != CMD_MODE_AUTO) {
        leftSpeed = perc;
        chassisUpdate();
    }
    int ret = leftSpeed;
    taskEXIT_CRITICAL();
    return ret;
}

int chassisAddSpdLeft(int perc) {
    limitAbs(100,&perc);
    taskENTER_CRITICAL();
    if (cmdGetMode() != CMD_MODE_AUTO) {
        leftSpeed += perc;
        limitAbs(100,&leftSpeed);
        chassisUpdate();
    }
    int ret = leftSpeed;
    taskEXIT_CRITICAL();
    return ret;
}

int chassisSetCircle(int perc) {
    limitAbs(100,&perc);
    taskENTER_CRITICAL();
    if (cmdGetMode() != CMD_MODE_AUTO) {
        antiClkwiseSpeed = perc;
        chassisUpdate();
    }
    int ret = antiClkwiseSpeed;
    taskEXIT_CRITICAL();
    return ret;
}

int chassisAddCircle(int perc) {
    limitAbs(100,&perc);
    taskENTER_CRITICAL();
    if (cmdGetMode() != CMD_MODE_AUTO) {
        antiClkwiseSpeed += perc;
        limitAbs(100,&antiClkwiseSpeed);
        chassisUpdate();
    }
    int ret = antiClkwiseSpeed;
    taskEXIT_CRITICAL();
    return ret;
}

/* 遥控与模式切换用：AUTO 模式下只接受全零（cmdModeTick 切回 AUTO 时就是清零），
 * 非零指令一律忽略，避免手动任务覆盖巡线。 */
void chassisSetVelocity(int front,int left,int antiClockwise) {
    taskENTER_CRITICAL();
    if ((cmdGetMode() != CMD_MODE_AUTO) ||
        ((front == 0) && (left == 0) && (antiClockwise == 0))) {
        chassisApply(front, left, antiClockwise);
    }
    taskEXIT_CRITICAL();
}

/* 巡线任务唯一写入口：三轴一次提交，模式不是 AUTO 就丢弃这次写。 */
void chassisSetAutoVelocity(int front, int left, int antiClockwise) {
    taskENTER_CRITICAL();
    if (cmdGetMode() == CMD_MODE_AUTO) {
        chassisApply(front, left, antiClockwise);
    }
    taskEXIT_CRITICAL();
}

/* 编码器四轮带符号里程和：前进时一般递增；旋转/横移时两侧符号自然相加。
 * 具体正方向由 wheelDir 标定决定，调用方只比较相对起点 delta 的符号。 */
int32_t chassisGetTravelCounts(void) {
    int32_t sum = 0;
    taskENTER_CRITICAL();
    for (int i = 0; i < 4; i++) {
        sum += (int32_t)wheelDir(i) * Motor_GetCount((uint8_t)i);
    }
    taskEXIT_CRITICAL();
    return sum;
}

/* 原地转累计计数：右侧轮和 - 左侧轮和。
 * 左转（逆时针）时右侧向前、左侧向后，所以差值递增为正，可直接用于定角。 */
int32_t chassisGetTurnCounts(void) {
    int32_t right = 0;
    int32_t left = 0;
    taskENTER_CRITICAL();
    for (int i = 0; i < 4; i++) {
        int32_t c = (int32_t)wheelDir(i) * Motor_GetCount((uint8_t)i);
        if (i == rightFront || i == rightBack) {
            right += c;
        } else {
            left += c;
        }
    }
    taskEXIT_CRITICAL();
    return right - left;
}
