#include "line_control.h"

#include <stddef.h>

#include "line_config.h"

/* ============================================================================
 * 一、探测层：位图 -> 线型 / 连续误差
 * ========================================================================== */

/* 五路原始线型识别：bit0..4 = LL, LM, M, RM, RR，1 表示黑线（原逻辑保持不变） */
static line_routeType_t routeObserve5ch(uint8_t bits)
{
    bits &= 0x1Fu;
    if (bits == 0u) {
        return Lost;
    }

    uint8_t blackCount = 0;
    for (uint8_t i = 0; i < 5u; i++) {
        if ((bits & (uint8_t)(1u << i)) != 0u) {
            blackCount++;
        }
    }

    if (blackCount == 5u) {
        return Cross;
    }

    /* 四路黑但中间 M 是白：按宽横线/交叉处理，不能当岔路 */
    if ((blackCount >= 4u) && ((bits & LINE_BIT_M) == 0u)) {
        return Cross;
    }

    /* 左侧三路（或四路）黑、最右 RR 白：左岔路/左直角 */
    if (((bits & (LINE_BIT_LL | LINE_BIT_LM | LINE_BIT_M)) ==
         (LINE_BIT_LL | LINE_BIT_LM | LINE_BIT_M)) &&
        ((bits & LINE_BIT_RR) == 0u)) {
        return Branch_L;
    }

    /* 右侧三路（或四路）黑、最左 LL 白：右岔路/右直角 */
    if (((bits & (LINE_BIT_M | LINE_BIT_RM | LINE_BIT_RR)) ==
         (LINE_BIT_M | LINE_BIT_RM | LINE_BIT_RR)) &&
        ((bits & LINE_BIT_LL) == 0u)) {
        return Branch_R;
    }

    if (bits == LINE_BIT_M) {
        return Center;
    }

    return Guide;
}

/* 应急三路原始线型识别：只用 LM(bit1)、M(bit2)、RM(bit3)。
 * 8 种组合全部有确定含义：
 *   000 Lost | 100(LM) Branch_L | 010(M) Center | 110(LM+M) Guide(+1)
 *   001(RM) Branch_R | 101(LM+RM) Cross | 011(M+RM) Guide(-1) | 111 Cross
 * 注意：三路只有最外侧单侧压线才算 Branch（相当于五路的 3 路黑）；LM+M / M+RM 是普通偏差。 */
static line_routeType_t routeObserve3ch(uint8_t bits)
{
    bits &= (LINE_BIT_LM | LINE_BIT_M | LINE_BIT_RM);

    switch (bits) {
    case 0u:
        return Lost;
    case LINE_BIT_M:
        return Center;
    case LINE_BIT_LM:
        return Branch_L;
    case LINE_BIT_RM:
        return Branch_R;
    case (LINE_BIT_LM | LINE_BIT_M):
    case (LINE_BIT_M | LINE_BIT_RM):
        return Guide;
    case (LINE_BIT_LM | LINE_BIT_RM):
    case (LINE_BIT_LM | LINE_BIT_M | LINE_BIT_RM):
    default:
        return Cross;
    }
}

/** 原始线型识别：按 g_lineCfg.sensorMode 选择五路/三路分类器。 */
line_routeType_t routeObserve(const line_frame_t *frame)
{
    if (frame == NULL) {
        return Lost;
    }

    if (g_lineCfg.sensorMode == LINE_SENSOR_5CH) {
        return routeObserve5ch(frame->bits);
    }
    return routeObserve3ch(frame->bits);
}

/** 五路连续误差：LL/LM/RM/RR 权重 +3/+1/-1/-3，范围 -4..+4；正值=线偏左，应左转。 */
static int8_t routeError5ch(uint8_t bits)
{
    static const int8_t weight[5] = { 3, 1, 0, -1, -3 };
    int8_t error = 0;

    bits &= 0x1Fu;
    for (uint8_t i = 0; i < 5u; i++) {
        if ((bits & (uint8_t)(1u << i)) != 0u) {
            error = (int8_t)(error + weight[i]);
        }
    }
    return error;
}

/** 三路连续误差：LM+M=+1，LM only=+3，M=0，M+RM=-1，RM only=-3；
 * 全黑/外二黑/Lost/未接的 LL/RR 位均按 0 处理。误差尺度贴近五路的 ±3。 */
static int8_t routeError3ch(uint8_t bits)
{
    bits &= (LINE_BIT_LM | LINE_BIT_M | LINE_BIT_RM);

    switch (bits) {
    case (LINE_BIT_LM | LINE_BIT_M):
        return 1;
    case LINE_BIT_LM:
        return 3;
    case (LINE_BIT_M | LINE_BIT_RM):
        return -1;
    case LINE_BIT_RM:
        return -3;
    default:
        return 0;
    }
}

/** 连续误差：正值=线偏左，应左转；按当前传感器模式计算。 */
int8_t routeError(const line_frame_t *frame)
{
    if (frame == NULL) {
        return 0;
    }

    if (g_lineCfg.sensorMode == LINE_SENSOR_5CH) {
        return routeError5ch(frame->bits);
    }
    return routeError3ch(frame->bits);
}

/* 观测去抖状态 */
static uint8_t         s_obsInit;
static uint8_t         s_obsSame;
static line_routeType_t s_obsCandidate;
static line_routeType_t s_obsConfirmed;

void lineObserveReset(void)
{
    s_obsInit = 0u;
    s_obsSame = 0u;
    s_obsCandidate = Lost;
    s_obsConfirmed = Lost;
}

void lineObserve(const line_frame_t *frame, line_obs_t *obs)
{
    if ((frame == NULL) || (obs == NULL)) {
        return;
    }

    line_routeType_t rawKind = routeObserve(frame);
    line_routeType_t prevConfirmed = s_obsConfirmed;

    if (s_obsInit == 0u) {
        s_obsInit = 1u;
        s_obsCandidate = rawKind;
        s_obsSame = 1u;
        s_obsConfirmed = rawKind;
    } else if (rawKind == s_obsCandidate) {
        if (s_obsSame < 255u) {
            s_obsSame++;
        }
        uint8_t need = (g_lineCfg.confirmFrames == 0u) ? 1u : g_lineCfg.confirmFrames;
        if (s_obsSame >= need) {
            s_obsConfirmed = rawKind;
        }
    } else {
        s_obsCandidate = rawKind;
        s_obsSame = 1u;
        if (g_lineCfg.confirmFrames <= 1u) {
            s_obsConfirmed = rawKind;
        }
    }

    obs->rawKind = rawKind;
    obs->kind = s_obsConfirmed;
    obs->error = routeError(frame);
    obs->bits = frame->bits;
    obs->changed = (uint8_t)(s_obsConfirmed != prevConfirmed);
}

/* ============================================================================
 * 二、控制层：PD + 随误差降速 + 有界丢线找线
 * ========================================================================== */

void lineControlStop(line_ctrl_t *ctrl)
{
    if (ctrl == NULL) {
        return;
    }
    ctrl->state = LINE_CTRL_STOP;
}

void lineControlStart(line_ctrl_t *ctrl)
{
    if (ctrl == NULL) {
        return;
    }
    ctrl->state = LINE_CTRL_FOLLOW;
    ctrl->prevError = 0;
    ctrl->lastErrorDir = (g_lineCfg.searchDefaultDir >= 0) ? 1 : -1;
    ctrl->gapSinceMs = 0u;
    ctrl->searchSinceMs = 0u;
    ctrl->foundActive = 0u;
    ctrl->foundSinceMs = 0u;
    ctrl->lostEvents = 0u;
}

static int32_t clampI32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 找线时怎样算“真的摸到线”：
 *  - 去抖后的 Center（M 压线）一定算；
 *  - 其它图案必须当前中间 M 传感器压线（0x0C= M+RM / 0x0E=LM+M+RM / 0x1F 等）。
 * 只看到最外侧 RM/RR（如 0x08、0x18）不算：那是斜线/边缘一闪，立即退出找线会
 * 前进离开线，随后又丢线，形成“找线↔跟线”反复原地乱转（22:59 日志已复现）。
 * 测试里 obsOf(Center) 没填 bits，用 rawKind 兜底。 */
static uint8_t searchLineCentered(const line_obs_t *obs)
{
    if (obs->rawKind == Center) {
        return 1u;
    }
    if ((obs->bits & LINE_BIT_M) != 0u) {
        return 1u;
    }
    return 0u;
}

static void controlFollow(line_ctrl_t *ctrl, int8_t error, chassis_cmd_t *cmd)
{
    int32_t rot = (int32_t)g_lineCfg.kp * (int32_t)error +
                  (int32_t)g_lineCfg.kd * (int32_t)(error - ctrl->prevError);
    int32_t absErr = (error < 0) ? -(int32_t)error : (int32_t)error;
    int32_t speed = (int32_t)g_lineCfg.baseSpeed -
                    (int32_t)g_lineCfg.speedDropPerErr * absErr;
    int32_t rotMax = (g_lineCfg.rotateMax > 0) ? g_lineCfg.rotateMax : 0;
    int32_t spdMin = (g_lineCfg.minSpeed > 0) ? g_lineCfg.minSpeed : 0;
    int32_t spdMax = (g_lineCfg.maxSpeed >= g_lineCfg.minSpeed)
                         ? g_lineCfg.maxSpeed : g_lineCfg.minSpeed;

    speed = clampI32(speed, spdMin, spdMax);
    rot = clampI32(rot, -rotMax, rotMax);

    cmd->front = (int8_t)speed;
    cmd->lateral = 0;
    cmd->rotate = (int8_t)rot;
    ctrl->prevError = error;
}

line_ctrl_state_t lineControlStep(line_ctrl_t *ctrl, const line_obs_t *obs,
                                  uint8_t allowSearch, uint8_t allowGap,
                                  uint32_t nowMs, chassis_cmd_t *cmd)
{
    if ((ctrl == NULL) || (obs == NULL) || (cmd == NULL)) {
        return LINE_CTRL_FAULT;
    }

    cmd->front = 0;
    cmd->lateral = 0;
    cmd->rotate = 0;

    if ((ctrl->state == LINE_CTRL_STOP) || (ctrl->state == LINE_CTRL_FAULT)) {
        return ctrl->state;
    }

    /* ---- 虚线间隙：沿当前方向低速直行，看到线立刻恢复 PD，超时转找线/故障 ---- */
    if (ctrl->state == LINE_CTRL_GAP) {
        if (obs->kind != Lost) {
            ctrl->state = LINE_CTRL_FOLLOW;
            ctrl->prevError = obs->error;
            controlFollow(ctrl, obs->error, cmd);
            return ctrl->state;
        }

        if ((uint32_t)(nowMs - ctrl->gapSinceMs) >= g_lineCfg.gapTimeoutMs) {
            int8_t dir = (ctrl->lastErrorDir >= 0) ? 1 : -1;
            if (allowSearch == 0u) {
                ctrl->state = LINE_CTRL_FAULT;
                return ctrl->state;
            }
            ctrl->state = (dir > 0) ? LINE_CTRL_SEARCH_LEFT : LINE_CTRL_SEARCH_RIGHT;
            ctrl->searchSinceMs = nowMs;
            ctrl->foundActive = 0u;
            int8_t spd = (g_lineCfg.searchSpeed > 0) ? g_lineCfg.searchSpeed : 0;
            cmd->front = 0;
            cmd->rotate = (int8_t)(dir * spd);
            return ctrl->state;
        }

        int8_t spd = (g_lineCfg.baseSpeed > 0) ? g_lineCfg.baseSpeed : 0;
        cmd->front = spd;
        cmd->rotate = 0;
        return ctrl->state;
    }

    /* ---- 找线状态：原地低速转；只有真正看到中间压线并稳定确认后才回 FOLLOW，
     *      超时停车故障。确认期间先停住（防刚扫到线又前进离开）。 ---- */
    if ((ctrl->state == LINE_CTRL_SEARCH_LEFT) ||
        (ctrl->state == LINE_CTRL_SEARCH_RIGHT)) {
        if (searchLineCentered(obs) != 0u) {
            if (ctrl->foundActive == 0u) {
                ctrl->foundActive = 1u;
                ctrl->foundSinceMs = nowMs;
            }
            if ((g_lineCfg.searchConfirmMs == 0u) ||
                ((uint32_t)(nowMs - ctrl->foundSinceMs) >= g_lineCfg.searchConfirmMs)) {
                ctrl->state = LINE_CTRL_FOLLOW;
                ctrl->foundActive = 0u;
                ctrl->prevError = obs->error;   /* 找线回来不产生微分冲击 */
                controlFollow(ctrl, obs->error, cmd);
                return ctrl->state;
            }
            /* 确认期间停止，线才会留在探头上；别像旧逻辑那样摸一下就前进离开 */
            cmd->front = 0;
            cmd->rotate = 0;
            return ctrl->state;
        }
        ctrl->foundActive = 0u;

        if ((uint32_t)(nowMs - ctrl->searchSinceMs) >= g_lineCfg.searchTimeoutMs) {
            ctrl->state = LINE_CTRL_FAULT;
            return ctrl->state;
        }

        int8_t dir = (ctrl->state == LINE_CTRL_SEARCH_LEFT) ? 1 : -1;
        int8_t spd = (g_lineCfg.searchSpeed > 0) ? g_lineCfg.searchSpeed : 0;
        cmd->front = 0;
        cmd->rotate = (int8_t)(dir * spd);
        return ctrl->state;
    }

    /* ---- 正常循迹状态 ---- */
    if (obs->kind == Lost) {
        ctrl->lostEvents++;

        /* 第二段等允许跨虚线的路段：先直行一小段，不立刻原地转/报错 */
        if (allowGap != 0u) {
            ctrl->state = LINE_CTRL_GAP;
            ctrl->gapSinceMs = nowMs;
            int8_t spd = (g_lineCfg.baseSpeed > 0) ? g_lineCfg.baseSpeed : 0;
            cmd->front = spd;
            cmd->rotate = 0;
            return ctrl->state;
        }

        if (allowSearch == 0u) {
            ctrl->state = LINE_CTRL_FAULT;
            return ctrl->state;
        }

        int8_t dir = (ctrl->lastErrorDir >= 0) ? 1 : -1;
        ctrl->state = (dir > 0) ? LINE_CTRL_SEARCH_LEFT : LINE_CTRL_SEARCH_RIGHT;
        ctrl->searchSinceMs = nowMs;
        ctrl->foundActive = 0u;

        int8_t spd = (g_lineCfg.searchSpeed > 0) ? g_lineCfg.searchSpeed : 0;
        cmd->front = 0;
        cmd->rotate = (int8_t)(dir * spd);
        return ctrl->state;
    }

    if (obs->error != 0) {
        ctrl->lastErrorDir = (obs->error > 0) ? 1 : -1;
    }
    controlFollow(ctrl, obs->error, cmd);
    return ctrl->state;
}
