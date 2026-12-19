#include "line_config.h"

/* ============================================================================
 * 调参总表（上电前重点看这里；g_lineCfg 在 RAM 中，调试器可在运行时直接改）
 * ----------------------------------------------------------------------------
 * 0. 五路/三路切换（新模块已换上，当前用五路）：
 *      当前 .sensorMode = LINE_SENSOR_5CH：五路全读。
 *      新模块引脚见 line_sensor.h：LL=PA15、LM=PA12、M=PA11、RM=PC0、RR=PB15。
 *      若某侧再次故障要应急，只把 .sensorMode 改 LINE_SENSOR_3CH（只读 LM、M、RM，
 *      LL/RR 不读）；其余控制/任务/调试代码不用动；模块恢复后改回 5CH 即可。
 *      三路应急时的线型见 line_control.c 的 routeObserve3ch/routeError3ch，默认不启用。
 * 1. 调试单个功能：只改文件末尾的 .debugMode：
 *      0=LINE_DBG_FULL     完整流程（需视觉）
 *      1=LINE_DBG_MONITOR  车不动，只看 g_lineDbg 的 rawBits/kind/vision
 *      2=LINE_DBG_FOLLOW   简单巡线，不需要视觉/路线
 *      3=LINE_DBG_CORNER   巡线 + 直角/岔路自动原地转，不需要视觉
 *      4=LINE_DBG_TURN     原地转一次，测方向/速度
 *      5=LINE_DBG_FORWARD  直行一次，测编码器 travel
 *      6=LINE_DBG_TUNNEL   只测红绿灯等待 + 隧道直行
 *    每次进入 AUTO 或运行中改 debugMode/sensorMode 都会从起点重新开始；
 *    每次从非 AUTO 进入 AUTO 还会调用 vision_new_round() 清空上一局的
 *    号码牌路线和灯色滤波，所以要等新一局号码牌重新确认（约 3 帧）。
 *    2~5 号调试模式完全不依赖视觉模块；6 号 TUNNEL 需要真实或模拟视觉。
 * 2. 视觉没接/最后测时：在调试器里改 vision.c 的 g_visionCfg（RAM 变量）：
 *      - 当前默认：simEnable=1（真实串口关闭）、simId=1（红方岔道左转）、
 *        simLight=2（恒绿）；模拟模式绿灯 age 恒 0，FULL 也能过隧道。
 *      - simEnable=1：忽略串口，每 10ms 用 simId/simLight 造一帧模拟数据；
 *        模拟的 simId/simLight 互相独立（真实帧 ID!=0 时灯色仍不可信）。
 *        改 simId=1/2/3 约 30ms 后 g_lineDbg.route 锁存（可测 FULL 岔道）；
 *        改 simLight=1/2/0/3 测红/绿/黄/未知灯（可测 TUNNEL 等灯）；
 *        simId=1 在 fieldSide=+1（红方）时走左边，simId=3 走右边。
 *      - simEnable=0：正常解析 USART2（PA2/PA3，115200）的 6 字节帧；
 *        最后测真实视觉模块时只改这一项。
 *      - 实测视觉先看 g_lineDbg：visionOnline/visionFrames（在涨）、
 *        visionBadFrames（不应大量涨）、visionRawId/visionRawLight（模块原值）、
 *        route/visionRouteCand/visionRouteCandFrames（确认过程）、
 *        light（过滤后的稳定灯）/visionGreenAgeMs（本轮绿灯年龄）。
 * 3. 速度/转向都是 -100..100 的百分比，由 chassis.c 统一合成四轮。
 * 3. 带 TUNE 的字段与场地/机械强相关，必须实车测量后再定稿：
 *      - fieldSide：红方（建筑区在左）填 +1，蓝方镜像填 -1
 *      - kp/kd/speedDropPerErr/baseSpeed：先低速跟稳直线和弯，再提速
 *      - pivotSpeed/pivotTimeoutMs：原地转时要能看到中线且不冲过头
 *      - circleIgnoreExits/circleExitDir：绕圈出口分支的实际传感器图案
 *      - toTunnelCounts/tunnelCounts/segment2Counts：用实测 g_lineDbg.travel 填
 * 4. 任何阶段超时都会进入 FAULT / debugStopped（输出 0），不会回退到"继续巡线"。
 * ========================================================================== */
line_cfg_t g_lineCfg = {
    /* ---------------- 传感器与观测 ---------------- */
    .sensorMode        = LINE_SENSOR_5CH, /* 新模块已换回五路；再次故障可改 LINE_SENSOR_3CH 应急 */
    .sensorActiveLow   = 0,
    .confirmFrames     = 2,

    /* ---------------- 巡线控制（2026-12-19 按 d=30/W=25 仿真重调，实车继续微调） ---------------- */
    .baseSpeed         = 10,     /* 2026-12-20 00:37 用户要求再降一点便于观察：12 -> 10（min 同步 8->7，max 暂保持） */
    .minSpeed          = 7,      /* 随 baseSpeed 下调，保证离中心时也留一点速度；必须 <= baseSpeed */
    .maxSpeed          = 16,
    .kp                = 6,      /* 2026-12-20 00:37 用户要求提高简单巡线旋转力度：4 -> 6（kd 暂不动） */
    .kd                = 24,     /* 误差档位很粗(0/±1/±3)，需要大 kd 补阻尼；实车抖再减 */
    .speedDropPerErr   = 3,
    .rotateMax         = 55,
    .searchSpeed       = 22,
    .searchDefaultDir  = 1,
    .gapTimeoutMs      = 220,    /* 第二段虚线间隙：最多直行 220ms 等下一段线（降速后需加大） */
    .searchTimeoutMs   = 500,
    .searchConfirmMs   = 80,     /* 找线看到 M 压线后先停住确认 80ms；防边缘一闪就退出找线导致反复乱转 */
    .pivotSpeed        = 26,
    .pivotForwardLeft  = 0,      /* 左转不加前进：23:41 日志左转自然前进 608~973 counts，用户反馈左转正常 */
    .pivotForwardRight = 3,      /* 右转加 3% 前进弧：23:41 日志右转里程和 -92~-111（反向回退），
                                  * 且探头在车中心前方，右转需要向前补回；先小值试，不行再调。 */
    .pivotTurnMs       = 730,    /* 定时兜底（pivotTurnCounts=0 才用）；730ms 左右转向计数严重不对称 */
    .pivotTurnCounts   = 6200,   /* 编码器定角上限：2026-12-19 23:41 日志，7550 counts 时第一左转已转过
                                  * 约105~130°；左转旋转中约 6200 counts 时探头第一次稳定扫到新线中心
                                  * (rawBits 0x04/0x0E error=0)，之后到 7550 变成 0x0C(error=-1)；
                                  * 回调 6200 作为上限（7550 过大，之前 690ms≈80° 的目测标定不可靠） */
    .pivotMinCounts    = 1500,   /* 最小保护计数；先转过至少1500 counts，再允许“扫到新线中心”提前停。
                                  * 23:41 日志里不同左转在 5412~7160 counts 扫到新线中心，固定6200会
                                  * 对部分拐角多转；加此通用线停后按实际线位置结束。 */
    /* 00:37 用户反馈：第二直角提前转弯；先降速+加强P，观察是否因第一转角后残余偏斜/修正不足导致。
     * 若仍提前转弯，下一步考虑“转后最小前进距离”或“必须 Center 才重新武装 Branch”。 */
    .pivotTimeoutMs    = 2000,   /* 硬超时，必须 > pivotTurnMs；编码器/图案模式都靠它兜底 */
    .cornerRearmMs     = 120,    /* 转后/触发前必须连续稳定看到严格中线 120ms；防斜压线/残留 Branch 反复原地转 */

    /* ---------------- 场地与任务流程 ---------------- */
    .fieldSide         = 1,
    .routeFallback     = 0,
    .routeWaitMs       = 5000,

    /* 起始格离线：先低速直行找线，探头确认看到线后立刻交给 PD。
     * 用户目测探头到线起点约 300mm；28% 时 1500ms 上限足够，看到线会提前切巡线。
     * 如果实测距离更短/更长，只改 startAdvanceMs（或 startAdvanceSpeed）。 */
    .startAdvanceSpeed  = 28,
    .startAdvanceCounts = 0,      /* 0=按 startAdvanceMs 计时；也可填实测里程 */
    .startAdvanceMs     = 1500,
    .startAdvanceTimeoutMs = 1800,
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
    /* 规则：绿灯阶段 3~5s，之后黄灯缓冲 2s 才变红。只在绿灯刚亮不久发车：
     * 默认 1200ms 的最坏情况仍有 (3000-1200)+2000 = 3.8s 才变红，足够进隧道；
     * 到达时已绿太久不会硬冲，等红->下一轮绿。调大更容易走但变红余量变小。 */
    .tunnelGreenMaxAgeMs = 1200,
    .tunnelWaitTimeoutMs = 15000,

    .tunnelSpeed       = 30,
    .tunnelCounts      = 7800,   /* TUNE：按 300mm 隧道 ≈ 26 counts/mm 估算，实测修正 */
    .tunnelTimeMs      = 1500,   /* tunnelCounts<=0 时的计时兜底 */
    .tunnelTimeoutMs   = 2500,

    .segment2Counts    = 0,      /* TUNE：0=认建筑台前的 Cross 停止标记；实测后可填里程 */
    .segment2TimeoutMs = 6000,

    /* ---------------- 调试模式 ---------------- */
    .debugMode          = LINE_DBG_CORNER, /* 当前测试：起始格直行找线 -> 简单巡线 -> Branch 自动原地转90° -> 继续巡线 */
    .debugTurnDir       = 1,               /* +1=左转；符号已修正，实车已确认左旋 */
    .debugTurnMs        = 700,             /* 实测 1400ms≈180°，90°≈700ms（备用标定） */
    .debugForwardSpeed  = 30,             /* 直行测试速度 % */
    .debugForwardCounts = 0,              /* 0=按 debugForwardMs 计时；实测后可填目标里程 */
    .debugForwardMs     = 1500,
    .debugForwardTimeoutMs = 2500,
};
