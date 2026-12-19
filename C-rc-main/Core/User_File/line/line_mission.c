#include "line_mission.h"

#include <stddef.h>

#include "line_config.h"
#include "vision.h"

/* ============================================================================
 * 任务状态机（纯逻辑）
 * ----------------------------------------------------------------------------
 * 设计约束：
 *  1. 不读 GPIO、不调用 chassis、不调用 osDelay；只吃 line_inputs_t 输出意图。
 *  2. 事件由 vision 模块锁存；本状态机进入 WAIT 时不重置事件，只读锁存值，
 *     所以"号码牌提前识别"不会丢。
 *  3. 每个等待都有 deadline；任何异常都去 LINE_STATE_FAULT（输出 0），
 *     不存在"条件不满足就继续巡线"的兜底分支。
 * ========================================================================== */

static void intentClear(line_intent_t *it)
{
    it->kind = LINE_INTENT_HOLD;
    it->dir = 0;
    it->pivotForward = 0;
    it->speed = 0;
    it->counts = 0;
    it->durationMs = 0;
    it->timeoutMs = 0;
    it->allowSearch = 0;
    it->allowGap = 0;
}

static void intentHold(line_intent_t *it)
{
    intentClear(it);
    it->kind = LINE_INTENT_HOLD;
}

static void intentFollowEx(line_intent_t *it, uint8_t allowSearch, uint8_t allowGap)
{
    intentClear(it);
    it->kind = LINE_INTENT_FOLLOW;
    it->allowSearch = allowSearch;
    it->allowGap = allowGap;
}

static void intentFollow(line_intent_t *it, uint8_t allowSearch)
{
    intentFollowEx(it, allowSearch, 0u);
}

/* 第二段：允许短时直行跨过虚线间隙，不把间隙误判成丢线 */
static void intentFollowSegment2(line_intent_t *it)
{
    intentFollowEx(it, 1u, 1u);
}

static void intentPivot(line_intent_t *it, int8_t dir)
{
    intentClear(it);
    it->kind = LINE_INTENT_PIVOT;
    it->dir = (dir >= 0) ? 1 : -1;
    it->pivotForward = (it->dir > 0) ? g_lineCfg.pivotForwardLeft : g_lineCfg.pivotForwardRight;
}

static void intentForward(line_intent_t *it, int8_t speed, int32_t counts,
                          uint16_t durationMs, uint16_t timeoutMs)
{
    intentClear(it);
    it->kind = LINE_INTENT_FORWARD;
    it->speed = speed;
    it->counts = counts;
    it->durationMs = durationMs;
    it->timeoutMs = timeoutMs;
}

/* 起始格离线：直线前进找线意图；找到线由调用方立刻切 FOLLOW。
 * 速度<=0 视为关闭；否则 counts>0 按里程，否则按 startAdvanceMs 计时。 */
static void intentStartAdvance(line_intent_t *it)
{
    int32_t counts = (g_lineCfg.startAdvanceCounts > 0) ? g_lineCfg.startAdvanceCounts : 0;
    uint16_t duration = (counts > 0) ? 0u : g_lineCfg.startAdvanceMs;
    intentForward(it, g_lineCfg.startAdvanceSpeed, counts, duration,
                  g_lineCfg.startAdvanceTimeoutMs);
}

static void enterState(line_mission_t *m, line_state_t next, const line_inputs_t *in)
{
    m->state = next;
    m->stateSinceMs = in->nowMs;
    m->stateTravel = in->travel;
}

/* 起始格环境有黑框/黑标记，横跨探头的宽图案（Cross/Branch_L/R）和 LL+LM(误差±4)
 * 不能当成巡线起点。只认真正的纵向中线刚进入探头时的图案：
 *   Center 或 Guide 且 |error|<=1（单/双内管压线，对应车头对线偏差约 27.5mm 内）。
 * 这样起始格黑框被碾压经过时不会被误判成已找到线。 */
static uint8_t startLineAcquired(const line_obs_t *obs)
{
    if (obs->kind == Center) {
        return 1u;
    }
    if ((obs->kind == Guide) && (obs->error >= -1) && (obs->error <= 1)) {
        return 1u;
    }
    return 0u;
}

/* 拿到路线后离开 WAIT_ROUTE：起始格若还没看到有效线先直行找线，否则直接巡线。
 * 不再用"非 Lost 就是线"，避免起始格黑框/图案被误当成线立刻进入 PD。 */
static void departForRoute(line_mission_t *m, const line_inputs_t *in, line_intent_t *intent)
{
    if ((g_lineCfg.startAdvanceSpeed > 0) && (!startLineAcquired(in->obs))) {
        enterState(m, LINE_STATE_START_ADVANCE, in);
        intentStartAdvance(intent);
        return;
    }
    enterState(m, LINE_STATE_TO_FORK, in);
    intentFollow(intent, 1u);
}

static uint32_t elapsedMs(const line_mission_t *m, const line_inputs_t *in)
{
    return (uint32_t)(in->nowMs - m->stateSinceMs);
}

static void missionFault(line_mission_t *m, line_fault_t code,
                         const line_inputs_t *in, line_intent_t *it)
{
    if (m->state != LINE_STATE_FAULT) {
        m->faultOrigin = m->state;
    }
    m->faultCode = (uint8_t)code;
    m->state = LINE_STATE_FAULT;
    if (in != NULL) {
        m->stateSinceMs = in->nowMs;
        m->stateTravel = in->travel;
    }
    intentHold(it);
}

void lineMissionInit(line_mission_t *m)
{
    if (m == NULL) {
        return;
    }

    m->state = LINE_STATE_WAIT_ROUTE;
    m->returnState = LINE_STATE_WAIT_ROUTE;
    m->faultOrigin = LINE_STATE_WAIT_ROUTE;
    m->faultCode = LINE_FAULT_NONE;
    m->route = 0;
    m->pivotDir = 0;
    m->pivotStartTurn = 0;
    m->started = 0;
    m->stateSinceMs = 0;
    m->stateTravel = 0;
    m->crossArmed = 0;
    m->crossSkipped = 0;
    m->cornerArmed = 0;
    m->cleanActive = 0;
    m->cleanSinceMs = 0;
    m->exitActive = 0;
    m->exitCount = 0;
    m->greenActive = 0;
    m->greenSinceMs = 0;
}

void lineMissionFault(line_mission_t *m, uint8_t faultCode)
{
    if ((m == NULL) || (m->state == LINE_STATE_FAULT)) {
        return;
    }
    m->faultOrigin = m->state;
    m->faultCode = faultCode;
    m->state = LINE_STATE_FAULT;
}

/* 等灯/过隧道判定：视觉在线 + 稳定绿灯 + 还在本轮绿灯的安全发车窗口内。
 * vision 层已经滤掉单帧误识别、号码牌占画面和掉线；这里再限制绿灯年龄，
 * 避免到达时绿灯已经持续很久（快变红）仍发车，导致未完全进入隧道就变红。
 * tunnelGreenMaxAgeMs=0 表示关闭年龄限制（不推荐）。 */
static uint8_t tunnelGreenUsable(const line_inputs_t *in)
{
    if ((in->visionOnline == 0u) || (in->light != VISION_LIGHT_GREEN)) {
        return 0u;
    }
    if ((g_lineCfg.tunnelGreenMaxAgeMs != 0u) &&
        (in->visionGreenAgeMs > (uint32_t)g_lineCfg.tunnelGreenMaxAgeMs)) {
        return 0u;
    }
    return 1u;
}

/* 原地转过程中“新线已到探头正中”：只认最窄的 Center（rawBits=0x04，只有 M 压线）。
 * 拐角处旧线/横臂会长时间呈现 Guide 0x0E(error=0)，那是假中心，不能作为线停条件。 */
static uint8_t pivotNewLineCentered(const line_obs_t *obs)
{
    return (obs->rawKind == Center) ? 1u : 0u;
}

/* 原地转判定（优先级）：
 *  1) pivotTurnCounts>0：编码器差速上限必停；超过 pivotMinCounts 后若探头看到新线
 *     正中(Center)，可提前结束（不同岔道/左右转角度的通用适配）；时间只做硬超时。
 *  2) pivotTurnMs>0：按时间定角（兼容旧行为；当前仅在 pivotTurnCounts=0 时兜底）。
 *  3) 否则旧图案判定：看到 Center 或 |error|<=1 的 Guide 才停（旋转中会提前误判，仅回退）。 */
static uint8_t pivotComplete(const line_mission_t *m, const line_inputs_t *in)
{
    if (g_lineCfg.pivotTurnCounts > 0) {
        int32_t delta = in->turnCounts - m->pivotStartTurn;
        if (delta < 0) {
            delta = -delta;
        }
        if (delta >= g_lineCfg.pivotTurnCounts) {
            return 1u;
        }
        if ((g_lineCfg.pivotMinCounts > 0) &&
            (delta >= g_lineCfg.pivotMinCounts) &&
            (pivotNewLineCentered(in->obs) != 0u)) {
            return 1u;
        }
        return 0u;
    }
    if (g_lineCfg.pivotTurnMs > 0u) {
        return (elapsedMs(m, in) >= (uint32_t)g_lineCfg.pivotTurnMs) ? 1u : 0u;
    }
    /* 旧图案判定：中线或轻微偏差的 Guide 被确认（不能停在 Cross/Branch 上） */
    if (in->obs->kind == Center) {
        return 1u;
    }
    if ((in->obs->kind == Guide) && (in->obs->error >= -1) && (in->obs->error <= 1)) {
        return 1u;
    }
    return 0u;
}

/* 安全的重新武装：只有严格正常中线（Center 或 |error|<=1 的 Guide）才允许下一次 Branch 触发。
 * 任意 Guide 都不能算：斜压线时 LL+LM / RM+RR 也是 Guide(±3/±4)，会被误当“已对线”，
 * 随后 Branch 再次触发，表现为岔道/直角一直原地转。 */
static uint8_t cleanLineObserved(const line_obs_t *obs)
{
    if (obs->rawKind == Center) {
        return 1u;
    }
    if ((obs->rawKind == Guide) && (obs->error >= -1) && (obs->error <= 1)) {
        return 1u;
    }
    return 0u;
}

/* 连续稳定看到严格中线 cornerRearmMs 后才重新武装，转后单帧扫过中线不算。 */
static void updateCornerArm(line_mission_t *m, const line_inputs_t *in)
{
    if (cleanLineObserved(in->obs) == 0u) {
        m->cleanActive = 0u;
        return;
    }
    if (m->cleanActive == 0u) {
        m->cleanActive = 1u;
        m->cleanSinceMs = in->nowMs;
    }
    if ((g_lineCfg.cornerRearmMs == 0u) ||
        ((uint32_t)(in->nowMs - m->cleanSinceMs) >= g_lineCfg.cornerRearmMs)) {
        m->cornerArmed = 1u;
    }
}

static void startPivot(line_mission_t *m, int8_t dir, line_state_t returnState,
                       const line_inputs_t *in, line_intent_t *it)
{
    m->pivotDir = (dir >= 0) ? 1 : -1;
    m->returnState = returnState;
    m->cornerArmed = 0u;          /* 转弯期间及结束后必须重新稳定看到中线才再武装 */
    m->cleanActive = 0u;
    m->pivotStartTurn = in->turnCounts;
    enterState(m, LINE_STATE_CORNER_PIVOT, in);
    intentPivot(it, m->pivotDir);
}

static int8_t routePivotDir(uint8_t route)
{
    int8_t side = (g_lineCfg.fieldSide >= 0) ? 1 : -1;
    if (route == 1u) {
        return (int8_t)(1 * side);    /* 1 靠建筑区：红方左，蓝方右 */
    }
    return (int8_t)(-1 * side);       /* 3 靠中轴线：红方右，蓝方左 */
}

static int8_t circleExitDir(void)
{
    if (g_lineCfg.circleExitDir > 0) {
        return 1;
    }
    if (g_lineCfg.circleExitDir < 0) {
        return -1;
    }
    /* 默认：红方（建筑区在左）绕圈出口在右；蓝方镜像在左 */
    return (g_lineCfg.fieldSide >= 0) ? -1 : 1;
}

void lineMissionStep(line_mission_t *m, const line_inputs_t *in, line_intent_t *intent)
{
    if ((m == NULL) || (in == NULL) || (in->obs == NULL) || (intent == NULL)) {
        if (intent != NULL) {
            intentClear(intent);
            intent->kind = LINE_INTENT_FAULT;
        }
        return;
    }

    if (m->started == 0u) {
        m->started = 1u;
        m->stateSinceMs = in->nowMs;
        m->stateTravel = in->travel;
    }

    const line_obs_t *obs = in->obs;

    /* 先给一个安全的默认输出，任何分支忘记覆盖也不会继续开 */
    intentHold(intent);

    switch (m->state) {
    case LINE_STATE_WAIT_ROUTE:
        if ((in->route >= 1u) && (in->route <= 3u)) {
            m->route = in->route;
            departForRoute(m, in, intent);
            return;
        }
        if (elapsedMs(m, in) >= g_lineCfg.routeWaitMs) {
            if ((g_lineCfg.routeFallback >= 1u) && (g_lineCfg.routeFallback <= 3u)) {
                m->route = g_lineCfg.routeFallback;
                departForRoute(m, in, intent);
            } else {
                missionFault(m, LINE_FAULT_WAIT_ROUTE, in, intent);
            }
        }
        return;

    case LINE_STATE_START_ADVANCE:
        /* 识别到真正的中线起点（Center / Guide |err|<=1）才交还巡线；
         * 起始格黑框、宽黑块、彩色识别成黑（Cross/Branch/err=±3±4）继续直行穿过。 */
        if (startLineAcquired(obs)) {
            enterState(m, LINE_STATE_TO_FORK, in);
            intentFollow(intent, 1u);
            return;
        }
        if (in->motion == LINE_MOTION_DONE) {
            /* 直行了 startAdvanceMs/Counts 仍全白：起步找线失败，停车不盲跑 */
            missionFault(m, LINE_FAULT_START_ADVANCE, in, intent);
            return;
        }
        intentStartAdvance(intent);
        return;

    case LINE_STATE_TO_FORK:
        intentFollow(intent, 1u);
        if (obs->kind == Cross) {
            enterState(m, LINE_STATE_FORK_CHOOSE, in);
            intentHold(intent);   /* 在岔道口先停一拍，再决定转/直行 */
            return;
        }
        if (elapsedMs(m, in) >= g_lineCfg.startTimeoutMs) {
            missionFault(m, LINE_FAULT_START_TIMEOUT, in, intent);
        }
        return;

    case LINE_STATE_FORK_CHOOSE:
        m->crossArmed = 0u;
        m->crossSkipped = 0u;
        if (m->route == 2u) {
            /* 中间路线：从岔道直接直行进入 */
            enterState(m, LINE_STATE_ROUTE_FOLLOW, in);
            intentFollow(intent, 1u);
            return;
        }
        /* 1/3 路线：向所选一侧原地转，直到中线重新捕获 */
        startPivot(m, routePivotDir(m->route), LINE_STATE_ROUTE_FOLLOW, in, intent);
        return;

    case LINE_STATE_ROUTE_FOLLOW:
        intentFollow(intent, 1u);

        if (obs->kind != Cross) {
            m->crossArmed = 1u;
        }
        updateCornerArm(m, in);
        /* 离开岔道后的下一次 Cross 默认算绕圈入口；如顶部汇合也会出现 Cross，
         * 用 routeIgnoreCrosses 先忽略前 N 次，避免提前进入绕圈状态。 */
        if ((obs->kind == Cross) && (m->crossArmed != 0u)) {
            if (m->crossSkipped < g_lineCfg.routeIgnoreCrosses) {
                m->crossSkipped++;
                m->crossArmed = 0u;   /* 等这次 Cross 离开后再重新武装 */
                return;
            }
            m->exitActive = 0u;
            m->exitCount = 0u;
            enterState(m, LINE_STATE_CIRCLE_FOLLOW, in);
            return;
        }
        /* 路线中的直角/折线拐角：按侧向图案原地转。
         * 必须已重新看到过正常中线（cornerArmed），避免转完后的残留 Branch 再次触发。 */
        if ((g_lineCfg.routeAutoCorner != 0u) && (m->cornerArmed != 0u) &&
            ((obs->kind == Branch_L) || (obs->kind == Branch_R))) {
            int8_t dir = (obs->kind == Branch_L) ? 1 : -1;
            startPivot(m, dir, LINE_STATE_ROUTE_FOLLOW, in, intent);
            return;
        }
        if (elapsedMs(m, in) >= g_lineCfg.routeTimeoutMs) {
            missionFault(m, LINE_FAULT_ROUTE_FOLLOW, in, intent);
        }
        return;

    case LINE_STATE_CORNER_PIVOT:
        if (pivotComplete(m, in) != 0u) {
            enterState(m, m->returnState, in);
            /* 默认必须重新连续稳定看到严格中线；cornerRearmMs=0 才退回单帧旧行为 */
            m->cornerArmed = (g_lineCfg.cornerRearmMs == 0u)
                                 ? cleanLineObserved(obs) : 0u;
            m->cleanActive = 0u;
            if (m->returnState == LINE_STATE_ROUTE_FOLLOW) {
                /* 转弯完成后继续保持"下一次 Cross 才算绕圈入口" */
                m->crossArmed = 0u;
            }
            if (m->returnState == LINE_STATE_SEGMENT2) {
                intentFollowSegment2(intent);   /* 本拍就交还巡线，不再多转 10ms */
            } else {
                intentFollow(intent, 1u);
            }
            return;
        }
        if (elapsedMs(m, in) >= g_lineCfg.pivotTimeoutMs) {
            missionFault(m, LINE_FAULT_PIVOT_TIMEOUT, in, intent);
            return;
        }
        intentPivot(intent, m->pivotDir);
        return;

    case LINE_STATE_CIRCLE_FOLLOW: {
        intentFollow(intent, 1u);
        int8_t dir = circleExitDir();
        line_routeType_t exitKind = (dir > 0) ? Branch_L : Branch_R;

        if (obs->kind == exitKind) {
            if (m->exitActive == 0u) {
                m->exitActive = 1u;
                if (m->exitCount < g_lineCfg.circleIgnoreExits) {
                    m->exitCount++;          /* 前 N 次出口分支不理会，继续绕圈 */
                } else {
                    startPivot(m, dir, LINE_STATE_TO_TUNNEL, in, intent);
                    return;
                }
            }
        } else {
            m->exitActive = 0u;
        }

        if (elapsedMs(m, in) >= g_lineCfg.circleTimeoutMs) {
            missionFault(m, LINE_FAULT_CIRCLE_TIMEOUT, in, intent);
        }
        return;
    }

    case LINE_STATE_TO_TUNNEL:
        intentFollow(intent, 1u);

        updateCornerArm(m, in);
        if ((g_lineCfg.routeAutoCorner != 0u) && (m->cornerArmed != 0u) &&
            ((obs->kind == Branch_L) || (obs->kind == Branch_R))) {
            int8_t dir = (obs->kind == Branch_L) ? 1 : -1;
            startPivot(m, dir, LINE_STATE_TO_TUNNEL, in, intent);
            return;
        }

        if (obs->kind == Cross) {
            m->greenActive = 0u;
            enterState(m, LINE_STATE_TUNNEL_WAIT, in);
            intentHold(intent);
            return;
        }
        if ((g_lineCfg.toTunnelCounts > 0) &&
            ((in->travel - m->stateTravel) >= g_lineCfg.toTunnelCounts)) {
            m->greenActive = 0u;
            enterState(m, LINE_STATE_TUNNEL_WAIT, in);
            intentHold(intent);
            return;
        }
        if (elapsedMs(m, in) >= g_lineCfg.toTunnelTimeoutMs) {
            missionFault(m, LINE_FAULT_TO_TUNNEL_TIMEOUT, in, intent);
        }
        return;

    case LINE_STATE_TUNNEL_WAIT: {
        /* 不满足（红灯/黄灯=0/未知/掉线/号码牌在画面/绿灯已太老）都清零重计，
         * 下一轮稳定绿灯从新起点重新确认 */
        uint8_t green = tunnelGreenUsable(in);
        if (green != 0u) {
            if (m->greenActive == 0u) {
                m->greenActive = 1u;
                m->greenSinceMs = in->nowMs;
            }
            uint8_t greenLong = ((uint32_t)(in->nowMs - m->greenSinceMs) >=
                                 g_lineCfg.greenConfirmMs) ? 1u : 0u;
            uint8_t heldLong = (elapsedMs(m, in) >= g_lineCfg.transferHoldMs) ? 1u : 0u;
            if ((greenLong != 0u) && (heldLong != 0u)) {
                int32_t counts = (g_lineCfg.tunnelCounts > 0) ? g_lineCfg.tunnelCounts : 0;
                uint16_t duration = (counts > 0) ? 0u : g_lineCfg.tunnelTimeMs;
                enterState(m, LINE_STATE_TUNNEL_CROSS, in);
                intentForward(intent, g_lineCfg.tunnelSpeed, counts, duration,
                              g_lineCfg.tunnelTimeoutMs);
                return;
            }
        } else {
            m->greenActive = 0u;   /* 红灯/黄灯/未知/视觉掉线：重新计时 */
        }

        if (elapsedMs(m, in) >= g_lineCfg.tunnelWaitTimeoutMs) {
            missionFault(m, LINE_FAULT_TUNNEL_WAIT_TIMEOUT, in, intent);
        }
        return;
    }

    case LINE_STATE_TUNNEL_CROSS: {
        if (in->motion == LINE_MOTION_DONE) {
            enterState(m, LINE_STATE_SEGMENT2, in);
            intentFollowSegment2(intent);
            return;
        }
        if (in->motion == LINE_MOTION_FAULT) {
            missionFault(m, LINE_FAULT_MOTION, in, intent);
            return;
        }

        int32_t counts = (g_lineCfg.tunnelCounts > 0) ? g_lineCfg.tunnelCounts : 0;
        uint16_t duration = (counts > 0) ? 0u : g_lineCfg.tunnelTimeMs;
        intentForward(intent, g_lineCfg.tunnelSpeed, counts, duration,
                      g_lineCfg.tunnelTimeoutMs);

        /* 运动层本应自己超时；这里多一层兜底，防任务层漏启动运动 */
        if (elapsedMs(m, in) > (uint32_t)(g_lineCfg.tunnelTimeoutMs + 200u)) {
            missionFault(m, LINE_FAULT_MOTION, in, intent);
        }
        return;
    }

    case LINE_STATE_SEGMENT2:
        intentFollowSegment2(intent);

        updateCornerArm(m, in);
        if ((g_lineCfg.routeAutoCorner != 0u) && (m->cornerArmed != 0u) &&
            ((obs->kind == Branch_L) || (obs->kind == Branch_R))) {
            int8_t dir = (obs->kind == Branch_L) ? 1 : -1;
            startPivot(m, dir, LINE_STATE_SEGMENT2, in, intent);
            return;
        }
        /* 到建筑台：只认停止标记 Cross 或配置的里程。
         * 虚线间隙由 control 的 GAP 状态直行跨过，不在这里当终点；
         * 真丢线会由 control 的找线超时转 FAULT_STOP，同样停车。 */
        if ((obs->kind == Cross) ||
            ((g_lineCfg.segment2Counts > 0) &&
             ((in->travel - m->stateTravel) >= g_lineCfg.segment2Counts))) {
            enterState(m, LINE_STATE_AT_BUILDING, in);
            intentHold(intent);
            return;
        }
        if (elapsedMs(m, in) >= g_lineCfg.segment2TimeoutMs) {
            missionFault(m, LINE_FAULT_SEGMENT2_TIMEOUT, in, intent);
        }
        return;

    case LINE_STATE_AT_BUILDING:
    case LINE_STATE_FAULT:
    default:
        intentHold(intent);
        return;
    }
}
