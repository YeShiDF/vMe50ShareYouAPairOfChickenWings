#ifndef C_RC_MAIN_LINE_CONFIG_H
#define C_RC_MAIN_LINE_CONFIG_H

#include <stdint.h>

/* 传感器路数模式：
 *   LINE_SENSOR_5CH：五路 LL,LM,M,RM,RR 全读（新模块到货后用这个，原逻辑未改）
 *   LINE_SENSOR_3CH：应急三路，只读 LM,M,RM；LL/RR 完全不读
 * 只改 g_lineCfg.sensorMode 即可切换，控制/任务/调试模式共用，无需改其他代码。 */
typedef enum {
    LINE_SENSOR_5CH = 0,
    LINE_SENSOR_3CH = 1,
} line_sensor_mode_t;

/* 巡线调试模式：只改 g_lineCfg.debugMode 一项，就能绕开视觉/任务状态机单测某一项。
 * 所有模式都只在遥控切到 AUTO 时运行；切走/离开 AUTO 立刻停止。 */
typedef enum {
    LINE_DBG_FULL = 0,     /* 0 完整流程：选路、循迹、绕圈、等灯、隧道、第二段 */
    LINE_DBG_MONITOR,      /* 1 只看不动：传感器+视觉快照，电机输出恒 0 */
    LINE_DBG_FOLLOW,       /* 2 简单巡线：只用 PD 跟线，不认路口/绕圈/视觉 */
    LINE_DBG_CORNER,       /* 3 巡线+直角：Branch_L/Branch_R 自动原地转，看到中线继续巡线 */
    LINE_DBG_TURN,         /* 4 原地转：按 debugTurnDir 转 debugTurnMs 后停 */
    LINE_DBG_FORWARD,      /* 5 直行：按 debugForwardSpeed 走 debugForwardCounts/Ms 后停 */
    LINE_DBG_TUNNEL,       /* 6 隧道逻辑：只看视觉灯，稳定绿灯后直行 tunnelCounts/Ms 后停 */
    LINE_DBG_COUNT,
} line_debug_mode_t;

/* 所有可调参数集中在这里；g_lineCfg 放在 RAM（不是 const），调试器可直接改。 */
typedef struct {
    /* ---------------- 传感器与观测 ---------------- */
    line_sensor_mode_t sensorMode;  /* 当前硬件：5CH=新模块五路正常；故障应急改 3CH（只读LM/M/RM） */
    uint8_t  sensorActiveLow;       /* 0：读到高电平=黑线；1：低电平=黑线 */
    uint8_t  confirmFrames;         /* 线型连续确认帧数；1=不去抖 */

    /* ---------------- 巡线控制（整数百分比，不用浮点） ---------------- */
    int8_t   baseSpeed;             /* 居中时的基础前进速度 % */
    int8_t   minSpeed;              /* 大偏差时的最低前进速度 % */
    int8_t   maxSpeed;              /* 前进速度上限 % */
    int8_t   kp;                    /* 转向比例：% / 每格误差 */
    int8_t   kd;                    /* 转向微分：% / 每格误差变化 */
    int8_t   speedDropPerErr;       /* 每格误差降速 % */
    int8_t   rotateMax;             /* 转向输出限幅 % */
    int8_t   searchSpeed;           /* 丢线原地找线速度 % */
    int8_t   searchDefaultDir;      /* 从未见过偏差就丢线时的找线方向：+1 左，-1 右 */
    uint16_t gapTimeoutMs;          /* 允许跨虚线时，最多直行多久等下一段线出现 */
    uint16_t searchTimeoutMs;       /* 找线超时 -> 停车故障 */
    uint16_t searchConfirmMs;       /* 找线时看到“中间 M 压线”后，静止确认多久才回 FOLLOW；
                                     * 防边缘闪一下（如仅 RM 黑/Guide-1）就退出找线、随即又丢线反复乱转；
                                     * 0=看到即退出（旧行为，不推荐） */
    int8_t   pivotSpeed;            /* 路口/拐角原地转向速度 % */
    int8_t   pivotForwardLeft;      /* 左转时同时叠加的前进速度 %（0=纯原地转）；
                                     * 传感器在车中心前方，转弯时整车应略微向前画弧，补偿转角后的
                                     * 纵向/横向偏差。右转有机械回退，见下项。 */
    int8_t   pivotForwardRight;     /* 右转时同时叠加的前进速度 %；当前实测右转会反向回退
                                     * （23:41 日志右转四轮里程和 -92~-111，左转 +608~+973），
                                     * 用小前进弧抵消回退并补上探头前置量。0=纯原地转。 */
    uint16_t pivotTurnMs;           /* 原地转 90° 的实测时间 ms（620ms≈75°、690ms 仍偏小、750ms≈100~120° -> 730ms）；
                                     * 仅在 pivotTurnCounts=0 时作为定角方式；
                                     * 0=退回旧的“探头看到中线就停”行为（不推荐） */
    int32_t  pivotTurnCounts;       /* 原地转 90° 的最终编码器差速上限（|右轮和-左轮和|）；
                                     * >0 时计数到上限必停，时间只做 {pivotTimeoutMs 硬超时}；
                                     * 0=退回 pivotTurnMs 定时（兼容旧行为）。当前上限 6200
                                     * （23:41 日志：7550 过头到105~130°，约6200 时扫到新线中心）。 */
    int32_t  pivotMinCounts;        /* 编码器转角的“最小保护计数”：达到后若探头扫到新线中心
                                     * （rawBits=0x04/Center），可提前结束，不要求走满 pivotTurnCounts；
                                     * 用于处理不同岔道/左右转角度差异。0=禁用提前线停。
                                     * 23:41 日志中 7550/6200 固定目标会让部分左转多走~1000 counts。 */
    uint16_t pivotTimeoutMs;        /* 原地转向的硬超时（必须大于 pivotTurnMs，否则会先超时停车） */
    uint16_t cornerRearmMs;         /* 直角重新武装的稳定保持时间 ms：必须连续看到严格正常中线
                                     * （Center 或 Guide|err|<=1）这么久，才允许下一次 Branch 转弯；
                                     * 0=退回旧行为（单帧 Center/Guide 即武装，容易连续原地转） */

    /* ---------------- 场地与任务流程 ---------------- */
    int8_t   fieldSide;             /* +1：红方/建筑区在左；-1：蓝方/建筑区在右（镜像） */
    uint8_t  routeFallback;         /* 视觉一直不给路线时兜底：0=停车，1/2/3=指定路线 */
    uint16_t routeWaitMs;           /* 起步等待号码牌识别的最长时间 */

    /* 起始格离巡线起点有距离时：看到线之前先直线前进一段找线。
     * FULL 在 WAIT_ROUTE 拿到路线后生效；FOLLOW/CORNER 模式首次启动也生效。
     * 一旦探头看到线（去抖后非 Lost）立即交还巡线，不会走满全程。 */
    int8_t   startAdvanceSpeed;     /* 起步直行速度 %；<=0=关闭，直接按原逻辑巡线 */
    int32_t  startAdvanceCounts;    /* 直行最大里程（四轮里程和）；<=0 改用 startAdvanceMs */
    uint16_t startAdvanceMs;        /* 直行最长时间（counts<=0 时用；找到线会提前结束） */
    uint16_t startAdvanceTimeoutMs; /* 直行硬超时，应大于 startAdvanceMs/预计耗时 */
    uint16_t startTimeoutMs;        /* 起步到第一个岔道的最长时间 */
    uint16_t routeTimeoutMs;        /* 选中路线后到绕圈入口的最长时间 */
    uint8_t  routeAutoCorner;       /* 1=路线中检测到 Branch_L/R 自动原地转；0=只靠 PD */
    uint8_t  routeIgnoreCrosses;    /* 路线中忽略前 N 次 Cross（例如顶部汇合线也像十字时填 1） */
    uint16_t circleTimeoutMs;       /* 绕圈阶段超时 */
    int8_t   circleExitDir;         /* 绕圈出口方向：0=按 fieldSide 自动；+1 左；-1 右 */
    uint8_t  circleIgnoreExits;     /* 忽略前 N 次出口分支（1 表示绕一圈后第二次再出） */
    int32_t  toTunnelCounts;        /* 绕圈出口到隧道等待点的四轮里程和；0=只认 Cross 标记 */
    uint16_t toTunnelTimeoutMs;     /* 到隧道等待点超时 */
    uint16_t transferHoldMs;        /* 停稳/等待机械臂的最短保持时间 */
    uint16_t greenConfirmMs;        /* 稳定绿灯需连续保持的时间（与 vision 绿帧确认叠加，偏保守） */
    uint16_t tunnelGreenMaxAgeMs;   /* 绿灯从首次确认帧起的最大年龄；超过则不发车、等下一轮红->绿。
                                     * 0=不限制（不推荐：可能绿灯快结束时才发车，进隧道前就变红） */
    uint16_t tunnelWaitTimeoutMs;   /* 等灯超时 -> 停车故障 */
    int8_t   tunnelSpeed;           /* 过隧道直行速度 % */
    int32_t  tunnelCounts;          /* 过隧道四轮里程和；<=0 改用 tunnelTimeMs */
    uint16_t tunnelTimeMs;          /* tunnelCounts<=0 时的过隧道时间 */
    uint16_t tunnelTimeoutMs;       /* 过隧道硬超时 */
    int32_t  segment2Counts;        /* 隧道后到建筑台四轮里程和；0=只认 Cross 停止标记 */
    uint16_t segment2TimeoutMs;     /* 第二段循迹超时 */

    /* ---------------- 调试模式参数（debugMode=1..6 时使用） ---------------- */
    line_debug_mode_t debugMode;    /* 用哪一项调试，见文件顶部枚举 */
    int8_t   debugTurnDir;          /* LINE_DBG_TURN：+1 左转，-1 右转 */
    uint16_t debugTurnMs;           /* LINE_DBG_TURN：原地转持续时间 */
    int8_t   debugForwardSpeed;     /* LINE_DBG_FORWARD：前进速度 % */
    int32_t  debugForwardCounts;    /* LINE_DBG_FORWARD：目标四轮里程和；0=按 Ms */
    uint16_t debugForwardMs;        /* debugForwardCounts=0 时的持续时间 */
    uint16_t debugForwardTimeoutMs; /* LINE_DBG_FORWARD：硬超时 */
} line_cfg_t;

/* 非 const：放在 RAM 里，调试器运行时可直接改变量调参（一次改一项） */
extern line_cfg_t g_lineCfg;

#endif // C_RC_MAIN_LINE_CONFIG_H
