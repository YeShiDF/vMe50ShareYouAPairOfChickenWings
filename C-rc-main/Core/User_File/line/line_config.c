#include "line_config.h"

/* ============================================================================
 * 调参总表（上电前重点看这里；g_lineCfg 在 RAM 中，调试器可在运行时直接改）
 * ----------------------------------------------------------------------------
 * 0. 调试单个功能：只改文件末尾的 .debugMode：
 *      0=LINE_DBG_FULL     完整流程（需视觉）
 *      1=LINE_DBG_MONITOR  车不动，只看 g_lineDbg 的 rawBits/kind/vision
 *      2=LINE_DBG_FOLLOW   简单巡线，不需要视觉/路线
 *      3=LINE_DBG_CORNER   巡线 + 直角/岔路自动原地转，不需要视觉
 *      4=LINE_DBG_TURN     原地转一次，测方向/速度
 *      5=LINE_DBG_FORWARD  直行一次，测编码器 travel
 *      6=LINE_DBG_TUNNEL   只测红绿灯等待 + 隧道直行
 *    每次进入 AUTO 或运行中改 debugMode 都会从该模式的起点重新开始。
 * 1. 速度/转向都是 -100..100 的百分比，由 chassis.c 统一合成四轮。
 * 2. 带 TUNE 的字段与场地/机械强相关，必须实车测量后再定稿：
 *      - fieldSide：红方（建筑区在左）填 +1，蓝方镜像填 -1
 *      - kp/kd/speedDropPerErr/baseSpeed：先低速跟稳直线和弯，再提速
 *      - pivotSpeed/pivotTimeoutMs：原地转时要能看到中线且不冲过头
 *      - circleIgnoreExits/circleExitDir：绕圈出口分支的实际传感器图案
 *      - toTunnelCounts/tunnelCounts/segment2Counts：用实测 g_lineDbg.travel 填
 * 3. 任何阶段超时都会进入 FAULT / debugStopped（输出 0），不会回退到"继续巡线"。
 * ========================================================================== */
line_cfg_t g_lineCfg = {
    /* ---------------- 传感器与观测 ---------------- */
    .sensorActiveLow   = 0,
    .confirmFrames     = 2,

    /* ---------------- 巡线控制 ---------------- */
    .baseSpeed         = 38,
    .minSpeed          = 22,
    .maxSpeed          = 50,
    .kp                = 7,
    .kd                = 2,
    .speedDropPerErr   = 3,
    .rotateMax         = 55,
    .searchSpeed       = 22,
    .searchDefaultDir  = 1,
    .gapTimeoutMs      = 220,    /* 第二段虚线间隙：最多直行 220ms 等下一段线 */
    .searchTimeoutMs   = 500,
    .pivotSpeed        = 26,
    .pivotTimeoutMs    = 700,

    /* ---------------- 场地与任务流程 ---------------- */
    .fieldSide         = 1,
    .routeFallback     = 0,
    .routeWaitMs       = 5000,
    .startTimeoutMs    = 5000,
    .routeTimeoutMs    = 12000,
    .routeAutoCorner   = 1,
    .routeIgnoreCrosses = 0,     /* TUNE：若顶部汇合处被识别成 Cross，改成 1 忽略它 */

    .circleTimeoutMs   = 8000,
    .circleExitDir     = 0,
    .circleIgnoreExits = 1,

    .toTunnelCounts    = 16000,  /* TUNE：估算≈0.62m 四轮里程和；有 Cross 停止标记时也会提前停 */
    .toTunnelTimeoutMs = 6000,

    .transferHoldMs    = 300,
    .greenConfirmMs    = 120,
    .tunnelWaitTimeoutMs = 15000,

    .tunnelSpeed       = 30,
    .tunnelCounts      = 7800,   /* TUNE：按 300mm 隧道 ≈ 26 counts/mm 估算，实测修正 */
    .tunnelTimeMs      = 1500,   /* tunnelCounts<=0 时的计时兜底 */
    .tunnelTimeoutMs   = 2500,

    .segment2Counts    = 0,      /* TUNE：0=认建筑台前的 Cross 停止标记；实测后可填里程 */
    .segment2TimeoutMs = 6000,

    /* ---------------- 调试模式 ---------------- */
    .debugMode          = LINE_DBG_FULL,  /* <-- 单测某功能时只改这一项 */
    .debugTurnDir       = 1,              /* +1 原地左转；-1 右转 */
    .debugTurnMs        = 800,            /* 原地转测试持续时间 */
    .debugForwardSpeed  = 30,             /* 直行测试速度 % */
    .debugForwardCounts = 0,              /* 0=按 debugForwardMs 计时；实测后可填目标里程 */
    .debugForwardMs     = 1500,
    .debugForwardTimeoutMs = 2500,
};
