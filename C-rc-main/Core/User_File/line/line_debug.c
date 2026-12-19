#include "line_debug.h"

#include <stddef.h>

#include "vision.h"

/* ============================================================================
 * 单项调试模式（不需要完整任务/视觉也能测巡线）
 * ----------------------------------------------------------------------------
 * 模式由 g_lineCfg.debugMode 选择（见 line_config.h 的 line_debug_mode_t）：
 *   1 MONITOR  只看不动
 *   2 FOLLOW   简单巡线（纯 PD）
 *   3 CORNER   巡线 + Branch_L/Branch_R 自动原地转
 *   4 TURN     原地转 debugTurnMs 后停
 *   5 FORWARD  直行 debugForwardCounts/Ms 后停
 *   6 TUNNEL   稳定绿灯 -> 直行过隧道 -> 停
 * 每次模式变化/重新进入 AUTO 都会 reset，从该模式开头重新执行一次。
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
}

static void intentFollow(line_intent_t *it)
{
    intentClear(it);
    it->kind = LINE_INTENT_FOLLOW;
    it->allowSearch = 1u;
    it->allowGap = 0u;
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

/* 原地转旧判定（仅 pivotTurnCounts=0 且 pivotTurnMs=0 回退时用）：看到中线或轻微偏差 Guide 才停。
 * 注意：实车/仿真显示旋转中探头会提前扫到单侧图案，会只转 ~30° 就误判结束。 */
static uint8_t pivotDone(const line_obs_t *obs)
{
    if (obs->kind == Center) {
        return 1u;
    }
    if ((obs->kind == Guide) && (obs->error >= -1) && (obs->error <= 1)) {
        return 1u;
    }
    return 0u;
}

/* 严格正常中线：Center 或 |error|<=1 的 Guide。
 * 注意不能把任意 Guide 都当中线：斜着压线时 LL+LM / RM+RR 也是 Guide，误差 ±3/±4；
 * 之前用任意 Guide 重新武装，会“Guide±4 武装 -> Branch 触发 -> 又 Guide±4”反复原地转。 */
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

/* 原地转过程中“新线已到探头正中”：只认最窄的 Center（rawBits=0x04，只有 M 压线）。
 * 不能认 Guide/0x0E：拐角处旧线/横臂会长时间呈现 0x0E(error=0)，是假中心；
 * 23:41 日志中真实新线中心是 0x04，出现在左转 5412~7160 counts。 */
static uint8_t pivotNewLineCentered(const line_obs_t *obs)
{
    return (obs->rawKind == Center) ? 1u : 0u;
}

/* 连续看到严格中线 cornerRearmMs 后才重新允许 Branch 转弯。
 * 不用“单帧 Center/Guide”直接武装：转后可能只是瞬间扫过中线，随即又压到 Branch/斜线。 */
static void updateCornerArm(line_debug_t *d, const line_inputs_t *in)
{
    if (cleanLineObserved(in->obs) == 0u) {
        d->cleanActive = 0u;
        return;
    }
    if (d->cleanActive == 0u) {
        d->cleanActive = 1u;
        d->cleanSinceMs = in->nowMs;
    }
    if ((g_lineCfg.cornerRearmMs == 0u) ||
        ((uint32_t)(in->nowMs - d->cleanSinceMs) >= g_lineCfg.cornerRearmMs)) {
        d->cornerArmed = 1u;
    }
}

/* FOLLOW 的起始找线判据：只认 Center 或 Guide(|error|<=1)，
 * 过滤起始格黑框/黑块/彩色块（Cross、Branch、err=±3/±4 会继续直行）。
 * CORNER 调试允许任何非 Lost（方便把车直接摆到 Branch 图案上测直角）。 */
static uint8_t debugStartLineAcquired(const line_obs_t *obs, uint8_t strict)
{
    if (strict != 0u) {
        if (obs->kind == Center) {
            return 1u;
        }
        if ((obs->kind == Guide) && (obs->error >= -1) && (obs->error <= 1)) {
            return 1u;
        }
        return 0u;
    }
    return (obs->kind != Lost) ? 1u : 0u;
}

/* 起始格离线：FOLLOW/CORNER 第一次看到线之前先直线前进找线。
 * 返回 1 表示本拍仍处于“直行找线”（it 已填 FORWARD）；返回 0 表示可以按原模式继续。
 * 看到线会立即切回模式原有逻辑；直行到上界仍全白则 START_ADVANCE 故障停车。 */
static uint8_t debugAcquireLine(line_debug_t *d, const line_inputs_t *in, line_intent_t *it,
                                uint8_t strict)
{
    if (d->lineSeen != 0u) {
        return 0u;
    }
    if (g_lineCfg.startAdvanceSpeed <= 0) {
        d->lineSeen = 1u;            /* 关闭起步直行：保持旧行为 */
        return 0u;
    }
    if (debugStartLineAcquired(in->obs, strict) != 0u) {
        d->lineSeen = 1u;            /* 已经在线上：直接进入巡线/直角逻辑 */
        return 0u;
    }
    if (in->motion == LINE_MOTION_DONE) {
        d->stopped = 1u;
        d->faultCode = LINE_FAULT_START_ADVANCE;
        return 1u;
    }

    int32_t counts = (g_lineCfg.startAdvanceCounts > 0) ? g_lineCfg.startAdvanceCounts : 0;
    uint16_t duration = (counts > 0) ? 0u : g_lineCfg.startAdvanceMs;
    intentForward(it, g_lineCfg.startAdvanceSpeed, counts, duration,
                  g_lineCfg.startAdvanceTimeoutMs);
    return 1u;
}

line_debug_mode_t lineDebugCurrentMode(void)
{
    uint8_t m = (uint8_t)g_lineCfg.debugMode;
    if (m >= (uint8_t)LINE_DBG_COUNT) {
        return LINE_DBG_FULL;
    }
    return (line_debug_mode_t)m;
}

void lineDebugReset(line_debug_t *d)
{
    if (d == NULL) {
        return;
    }
    d->mode = lineDebugCurrentMode();
    d->faultCode = LINE_FAULT_NONE;
    d->stopped = 0u;
    d->started = 0u;
    d->lineSeen = 0u;
    d->cornerPivot = 0u;
    d->cornerArmed = 0u;          /* 必须连续稳定看到严格中线后才允许 Branch */
    d->cleanActive = 0u;
    d->cleanSinceMs = 0u;
    d->pivotDir = 0;
    d->pivotStartTurn = 0;
    d->pivotSinceMs = 0u;
    d->greenActive = 0u;
    d->greenSinceMs = 0u;
    d->tunnelPhase = 0u;
    d->stateSinceMs = 0u;
}

void lineDebugFault(line_debug_t *d, line_fault_t code)
{
    if ((d == NULL) || (d->stopped != 0u)) {
        return;
    }
    d->stopped = 1u;
    d->faultCode = code;
}

void lineDebugStep(line_debug_t *d, const line_inputs_t *in, line_intent_t *it)
{
    if ((d == NULL) || (in == NULL) || (in->obs == NULL) || (it == NULL)) {
        if (it != NULL) {
            intentClear(it);
            it->kind = LINE_INTENT_FAULT;
        }
        return;
    }

    line_debug_mode_t nowMode = lineDebugCurrentMode();
    if (nowMode != d->mode) {
        lineDebugReset(d);       /* 调试器运行中改 debugMode：从新模式开头重来 */
    }

    if (d->started == 0u) {
        d->started = 1u;
        d->stateSinceMs = in->nowMs;
    }

    const line_obs_t *obs = in->obs;
    const uint32_t elapsed = (uint32_t)(in->nowMs - d->stateSinceMs);

    intentHold(it);
    if (d->stopped != 0u) {
        return;
    }

    switch (d->mode) {
    case LINE_DBG_MONITOR:
        /* 只看不动：g_lineDbg 里 rawBits/kind/error/vision 照常刷新，输出保持 0 */
        return;

    case LINE_DBG_FOLLOW:
        /* 简单巡线：先在起始格直行找线（只认 Center/Guide±1，忽略起始格黑框），
         * 看到线后纯 PD，不管 Branch/Cross */
        if (debugAcquireLine(d, in, it, 1u) != 0u) {
            return;
        }
        intentFollow(it);
        return;

    case LINE_DBG_CORNER:
        if (d->cornerPivot != 0u) {
            uint32_t pElapsed = (uint32_t)(in->nowMs - d->pivotSinceMs);
            uint8_t done;
            if (g_lineCfg.pivotTurnCounts > 0) {
                int32_t delta = in->turnCounts - d->pivotStartTurn;
                if (delta < 0) {
                    delta = -delta;
                }
                /* 编码器上限必停；超过最小保护计数后，探头看到新线正中(Center)也可提前停。
                 * 这样不同岔道/左右转不必都走满同一个固定计数。 */
                done = (delta >= g_lineCfg.pivotTurnCounts) ? 1u : 0u;
                if ((done == 0u) && (g_lineCfg.pivotMinCounts > 0) &&
                    (delta >= g_lineCfg.pivotMinCounts) &&
                    (pivotNewLineCentered(obs) != 0u)) {
                    done = 1u;
                }
            } else if (g_lineCfg.pivotTurnMs > 0u) {
                done = (pElapsed >= (uint32_t)g_lineCfg.pivotTurnMs) ? 1u : 0u;
            } else {
                done = pivotDone(obs);
            }
            if (done != 0u) {
                d->cornerPivot = 0u;
                /* 默认必须重新连续稳定看到严格中线；cornerRearmMs=0 才退回单帧旧行为 */
                d->cornerArmed = (g_lineCfg.cornerRearmMs == 0u)
                                     ? cleanLineObserved(obs) : 0u;
                d->cleanActive = 0u;
                intentFollow(it);        /* 本拍就交还巡线 */
                return;
            }
            if (pElapsed >= g_lineCfg.pivotTimeoutMs) {
                d->stopped = 1u;
                d->faultCode = LINE_FAULT_PIVOT_TIMEOUT;
                return;
            }
            intentPivot(it, d->pivotDir);
            return;
        }

        if (debugAcquireLine(d, in, it, 1u) != 0u) {
            return;
        }

        updateCornerArm(d, in);
        if ((d->cornerArmed != 0u) &&
            ((obs->kind == Branch_L) || (obs->kind == Branch_R))) {
            d->cornerPivot = 1u;
            d->cornerArmed = 0u;
            d->cleanActive = 0u;
            d->pivotDir = (obs->kind == Branch_L) ? 1 : -1;
            d->pivotStartTurn = in->turnCounts;
            d->pivotSinceMs = in->nowMs;
            intentPivot(it, d->pivotDir);
            return;
        }
        intentFollow(it);
        return;

    case LINE_DBG_TURN:
        if (elapsed >= g_lineCfg.debugTurnMs) {
            d->stopped = 1u;             /* 正常完成：faultCode 仍为 NONE */
            return;
        }
        intentPivot(it, g_lineCfg.debugTurnDir);
        it->pivotForward = 0;          /* TURN 模式专门用于纯原地转角标定，不叠加前进弧 */
        return;

    case LINE_DBG_FORWARD: {
        if (in->motion == LINE_MOTION_DONE) {
            d->stopped = 1u;
            return;
        }
        int32_t counts = (g_lineCfg.debugForwardCounts > 0) ? g_lineCfg.debugForwardCounts : 0;
        uint16_t duration = (counts > 0) ? 0u : g_lineCfg.debugForwardMs;
        intentForward(it, g_lineCfg.debugForwardSpeed, counts, duration,
                      g_lineCfg.debugForwardTimeoutMs);
        return;
    }

    case LINE_DBG_TUNNEL: {
        int32_t counts = (g_lineCfg.tunnelCounts > 0) ? g_lineCfg.tunnelCounts : 0;
        uint16_t duration = (counts > 0) ? 0u : g_lineCfg.tunnelTimeMs;

        if (d->tunnelPhase != 0u) {
            if (in->motion == LINE_MOTION_DONE) {
                d->stopped = 1u;
                return;
            }
            intentForward(it, g_lineCfg.tunnelSpeed, counts, duration,
                          g_lineCfg.tunnelTimeoutMs);
            return;
        }

        /* 与完整流程共用同一判定：在线 + 稳定绿灯 + 绿灯年龄在安全窗口内 */
        uint8_t green = 0u;
        if ((in->visionOnline != 0u) && (in->light == VISION_LIGHT_GREEN) &&
            ((g_lineCfg.tunnelGreenMaxAgeMs == 0u) ||
             (in->visionGreenAgeMs <= (uint32_t)g_lineCfg.tunnelGreenMaxAgeMs))) {
            green = 1u;
        }
        if (green != 0u) {
            if (d->greenActive == 0u) {
                d->greenActive = 1u;
                d->greenSinceMs = in->nowMs;
            }
            if ((uint32_t)(in->nowMs - d->greenSinceMs) >= g_lineCfg.greenConfirmMs) {
                d->tunnelPhase = 1u;
                intentForward(it, g_lineCfg.tunnelSpeed, counts, duration,
                              g_lineCfg.tunnelTimeoutMs);
                return;
            }
        } else {
            d->greenActive = 0u;
        }

        if (elapsed >= g_lineCfg.tunnelWaitTimeoutMs) {
            d->stopped = 1u;
            d->faultCode = LINE_FAULT_TUNNEL_WAIT_TIMEOUT;
        }
        return;
    }

    case LINE_DBG_FULL:
    default:
        return;
    }
}
