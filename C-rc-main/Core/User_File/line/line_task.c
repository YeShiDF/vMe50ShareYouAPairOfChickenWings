#include "line_task.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "cmsis_os2.h"

#include "chassis.h"
#include "cmd.h"
#include "vision.h"
#include "line_debug.h"
#include "line_sensor.h"

/* ============================================================================
 * 巡线任务：整个工程里唯一允许写"自动模式底盘指令"的地方
 * ----------------------------------------------------------------------------
 * 每个 10ms 周期固定做六件事：
 *   1. vision_poll()            收视觉帧（路线/灯色由 vision 内部锁存）
 *   2. sensorSample()           一次读完五路，得到唯一一帧
 *   3. lineObserve()            去抖 + 连续误差（纯函数）
 *   4. 生成运动意图             FULL=完整任务状态机；其余=line_debug.c 的单项调试
 *   5. 执行意图                  FOLLOW=PD / PIVOT=原地转 / FORWARD=非阻塞直行
 *   6. chassisSetAutoVelocity() 一次提交三轴；内部校验 AUTO 模式，过期写直接丢弃
 *
 * 调试入口：g_lineCfg.debugMode（见 line_config.h），无需视觉即可单测巡线/直角/直行。
 * 本任务不做任何 while 等待、不调用 osDelay（除 osDelayUntil 节拍）、不打印日志。
 * ========================================================================== */

#define LINE_TASK_PERIOD_MS 10u

static line_ctrl_t    s_ctrl;
static line_mission_t s_mission;
static line_motion_t  s_motion;
static line_debug_t   s_debug;
static line_intent_kind_t s_prevIntent;
static line_debug_mode_t  s_activeMode;
static line_sensor_mode_t s_activeSensorMode;
static uint8_t        s_wasAuto;
static int32_t        s_pivotStartTurn;
static uint32_t       s_pivotStartMs;
/* 全局符号，调试器直接看 g_lineDbg 即可（不必调用 lineDbgGet） */
line_dbg_t g_lineDbg;

const line_dbg_t *lineDbgGet(void)
{
    return &g_lineDbg;
}

static void resyncIfLate(uint32_t *wake, uint32_t period)
{
    uint32_t now = osKernelGetTickCount();
    if ((int32_t)(now - *wake) >= (int32_t)period) {
        *wake = now;
        g_lineDbg.overrunCount++;
    }
}

/* 进入 AUTO / 切换 debugMode / 切换 sensorMode 时，把所有运行状态清到起点 */
static void resetRuntime(void)
{
    s_activeMode = lineDebugCurrentMode();
    s_activeSensorMode = lineSensorMode();
    motionInit(&s_motion);
    lineControlStop(&s_ctrl);
    lineObserveReset();
    lineDebugReset(&s_debug);
    lineMissionInit(&s_mission);
    s_prevIntent = LINE_INTENT_HOLD;
    s_pivotStartTurn = 0;
    s_pivotStartMs = 0u;
    g_lineDbg.lastPivotCounts = 0;
    g_lineDbg.lastPivotMs = 0u;
}

/* 把 vision 的过滤结果/调试信息抄进快照，AUTO 与待机两条路径共用 */
static void dbgFillVision(void)
{
    g_lineDbg.route = vision_route();
    g_lineDbg.light = vision_light();
    g_lineDbg.visionOnline = vision_online();
    g_lineDbg.visionRawId = vision_raw_id();
    g_lineDbg.visionRawLight = vision_raw_light();
    g_lineDbg.visionRouteCand = vision_route_cand();
    g_lineDbg.visionRouteCandFrames = vision_route_cand_frames();
    g_lineDbg.visionGreenAgeMs = vision_green_age_ms();
    g_lineDbg.visionFrames = vision_frames();
    g_lineDbg.visionBadFrames = vision_bad_frames();
}

static void dbgUpdate(uint32_t now, int32_t travel, const line_frame_t *f,
                      const line_obs_t *obs, const line_intent_t *it,
                      const chassis_cmd_t *cmd)
{
    g_lineDbg.seq++;
    g_lineDbg.tickMs = now;
    g_lineDbg.travel = travel;
    g_lineDbg.turnCounts = chassisGetTurnCounts();
    g_lineDbg.rawBits = f->bits;
    g_lineDbg.kind = obs->kind;
    g_lineDbg.error = obs->error;
    g_lineDbg.ctrlState = s_ctrl.state;
    g_lineDbg.missionState = s_mission.state;
    g_lineDbg.intentKind = it->kind;
    g_lineDbg.motionState = motionStatus(&s_motion);
    g_lineDbg.debugMode = s_activeMode;
    g_lineDbg.sensorMode = s_activeSensorMode;
    g_lineDbg.debugStopped = s_debug.stopped;
    dbgFillVision();
    g_lineDbg.faultCode = (s_activeMode == LINE_DBG_FULL)
                              ? (line_fault_t)s_mission.faultCode
                              : s_debug.faultCode;
    g_lineDbg.faultOrigin = s_mission.faultOrigin;
    g_lineDbg.cmdFront = cmd->front;
    g_lineDbg.cmdRotate = cmd->rotate;
}

/* 非 AUTO（待机/遥控）也刷新传感器与视觉快照，方便不启动电机时直接看 rawBits。
 * 这个分支只读 GPIO/视觉并写 g_lineDbg，不调用底盘写接口，不会让车动。 */
static void dbgUpdateIdle(uint32_t now, int32_t travel, const line_frame_t *f,
                          const line_obs_t *obs)
{
    line_debug_mode_t mode = lineDebugCurrentMode();

    g_lineDbg.seq++;
    g_lineDbg.tickMs = now;
    g_lineDbg.travel = travel;
    g_lineDbg.turnCounts = chassisGetTurnCounts();
    g_lineDbg.rawBits = f->bits;
    g_lineDbg.kind = obs->kind;
    g_lineDbg.error = obs->error;
    g_lineDbg.ctrlState = s_ctrl.state;
    g_lineDbg.missionState = LINE_STATE_WAIT_ROUTE;
    g_lineDbg.intentKind = LINE_INTENT_HOLD;
    g_lineDbg.motionState = motionStatus(&s_motion);
    g_lineDbg.debugMode = mode;
    g_lineDbg.sensorMode = lineSensorMode();
    g_lineDbg.debugStopped = s_debug.stopped;
    dbgFillVision();
    g_lineDbg.faultCode = (mode == LINE_DBG_FULL)
                              ? (line_fault_t)s_mission.faultCode
                              : s_debug.faultCode;
    g_lineDbg.faultOrigin = s_mission.faultOrigin;
    g_lineDbg.cmdFront = 0;
    g_lineDbg.cmdRotate = 0;
}

void StartLineTask(void)
{
    lineSensorInit();
    s_wasAuto = 0u;
    resetRuntime();

    /* 视觉：清空缓冲、打开 USART2 中断接收并挂第一字节；事件在 vision 内锁存 */
    vision_start();

    const uint32_t period = pdMS_TO_TICKS(LINE_TASK_PERIOD_MS);
    uint32_t wake = osKernelGetTickCount();

    for (;;) {
        wake += period;

        /* 无论什么模式都收视觉帧，保证切进 AUTO 时路线/灯色是最新的 */
        vision_poll();

        uint8_t autoMode = (cmdGetMode() == CMD_MODE_AUTO) ? 1u : 0u;

        if (autoMode == 0u) {
            if (s_wasAuto != 0u) {
                motionAbort(&s_motion);
                lineControlStop(&s_ctrl);
                s_prevIntent = LINE_INTENT_HOLD;
                s_wasAuto = 0u;
            }
        } else if (s_wasAuto == 0u) {
            /* 每次进入 AUTO 都从干净状态开始；cmd 任务切模式时已把底盘清零。
             * 视觉也按"新一局"清号码牌锁存与灯色滤波：上一局路线不会残留，
             * 下一次出 AUTO 前仍正常收帧，重新确认号码牌与绿灯。 */
            vision_new_round();
            s_wasAuto = 1u;
            resetRuntime();
        } else if ((lineDebugCurrentMode() != s_activeMode) ||
                   (lineSensorMode() != s_activeSensorMode)) {
            /* 运行中通过调试器改 g_lineCfg.debugMode / sensorMode：立刻从新配置重来 */
            resetRuntime();
        }

        uint32_t now = osKernelGetTickCount();

        line_frame_t frame;
        sensorSample(&frame);

        line_obs_t obs;
        lineObserve(&frame, &obs);

        int32_t travel = chassisGetTravelCounts();
        int32_t turnNow = chassisGetTurnCounts();

        if (autoMode == 0u) {
            dbgUpdateIdle(now, travel, &frame, &obs);
            resyncIfLate(&wake, period);
            osDelayUntil(wake);
            continue;
        }
        line_inputs_t in = {
            .nowMs = now,
            .obs = &obs,
            .travel = travel,
            .turnCounts = turnNow,
            .route = vision_route(),
            .light = vision_light(),
            .visionOnline = vision_online(),
            .visionGreenAgeMs = vision_green_age_ms(),
            .motion = motionStatus(&s_motion),
        };

        line_intent_t intent;
        if (s_activeMode == LINE_DBG_FULL) {
            lineMissionStep(&s_mission, &in, &intent);
        } else {
            lineDebugStep(&s_debug, &in, &intent);
        }

        chassis_cmd_t cmd = { 0, 0, 0 };
        line_fault_t faultCode = LINE_FAULT_NONE;

        switch (intent.kind) {
        case LINE_INTENT_FOLLOW: {
            if (s_prevIntent == LINE_INTENT_FORWARD) {
                motionAbort(&s_motion);
            }
            if (s_prevIntent != LINE_INTENT_FOLLOW) {
                lineControlStart(&s_ctrl);
            }
            line_ctrl_state_t cs = lineControlStep(&s_ctrl, &obs, intent.allowSearch,
                                                   intent.allowGap, now, &cmd);
            if (cs == LINE_CTRL_FAULT) {
                faultCode = LINE_FAULT_CONTROL_LOST;
            }
            break;
        }

        case LINE_INTENT_PIVOT:
            if (s_prevIntent == LINE_INTENT_FORWARD) {
                motionAbort(&s_motion);
            }
            lineControlStop(&s_ctrl);
            /* 转角不是纯原地转：右转按配置叠加少量前进弧，抵消车体反向回退和探头前置量。
             * 仍只改变前进/转向（lateral 保持0），不横移。TURN 调试模式的 pivotForward=0。 */
            cmd.front = intent.pivotForward;
            cmd.lateral = 0;
            cmd.rotate = (int8_t)(intent.dir * g_lineCfg.pivotSpeed);
            break;

        case LINE_INTENT_FORWARD: {
            lineControlStop(&s_ctrl);
            if (s_prevIntent != LINE_INTENT_FORWARD) {
                motionStartForward(&s_motion, travel, intent.speed, intent.counts,
                                   intent.durationMs, now, intent.timeoutMs);
            }
            line_motion_state_t ms = motionStep(&s_motion, travel, now, &cmd);
            if (ms == LINE_MOTION_FAULT) {
                faultCode = LINE_FAULT_MOTION;
            }
            break;
        }

        case LINE_INTENT_FAULT:
            motionAbort(&s_motion);
            lineControlStop(&s_ctrl);
            break;

        case LINE_INTENT_HOLD:
        default:
            if (s_prevIntent == LINE_INTENT_FORWARD) {
                motionAbort(&s_motion);
            }
            lineControlStop(&s_ctrl);
            break;
        }

        if (faultCode != LINE_FAULT_NONE) {
            if (s_activeMode == LINE_DBG_FULL) {
                lineMissionFault(&s_mission, (uint8_t)faultCode);
            } else {
                lineDebugFault(&s_debug, faultCode);
            }
            motionAbort(&s_motion);
            lineControlStop(&s_ctrl);
            cmd.front = 0;
            cmd.lateral = 0;
            cmd.rotate = 0;
            intent.kind = LINE_INTENT_HOLD;
        }

        /* 记录最近一次原地转的时长和左右差速计数（不参与控制，只供标定/诊断） */
        if ((intent.kind == LINE_INTENT_PIVOT) && (s_prevIntent != LINE_INTENT_PIVOT)) {
            s_pivotStartTurn = turnNow;
            s_pivotStartMs = now;
        } else if ((s_prevIntent == LINE_INTENT_PIVOT) && (intent.kind != LINE_INTENT_PIVOT)) {
            g_lineDbg.lastPivotCounts = turnNow - s_pivotStartTurn;
            g_lineDbg.lastPivotMs = now - s_pivotStartMs;
        }

        /* 唯一底盘写入口：一次提交三轴，内部检查 AUTO 模式，切模式后的过期写会被丢弃 */
        chassisSetAutoVelocity(cmd.front, cmd.lateral, cmd.rotate);

        s_prevIntent = intent.kind;
        dbgUpdate(now, travel, &frame, &obs, &intent, &cmd);

        resyncIfLate(&wake, period);
        osDelayUntil(wake);
    }
}
