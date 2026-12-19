/* 主机侧测试：只编译纯逻辑模块，不需要 STM32/HAL。
 * 构建运行：
 *   gcc -std=c11 -Wall -Wextra -I Core/User_File/line -I Core/User_File \
 *       tests/line_host_test.c Core/User_File/line/line_config.c \
 *       Core/User_File/line/line_control.c Core/User_File/line/line_mission.c \
 *       Core/User_File/line/line_motion.c -o tests/line_host_test
 *   ./tests/line_host_test
 */
#include <stdio.h>
#include <string.h>

#include "line_config.h"
#include "line_control.h"
#include "line_debug.h"
#include "line_mission.h"
#include "line_motion.h"
#include "vision.h"

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond) do { \
    g_checks++; \
    if (!(cond)) { \
        g_fail++; \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

#define CHECK_EQ(a, b) do { \
    long _a = (long)(a), _b = (long)(b); \
    g_checks++; \
    if (_a != _b) { \
        g_fail++; \
        printf("FAIL %s:%d: %s=%ld, expected %s=%ld\n", \
               __FILE__, __LINE__, #a, _a, #b, _b); \
    } \
} while (0)

static line_frame_t frameOf(uint8_t bits)
{
    line_frame_t f = { 0, bits };
    return f;
}

static line_obs_t obsOf(line_routeType_t kind, int8_t error)
{
    line_obs_t o;
    memset(&o, 0, sizeof(o));
    o.kind = kind;
    o.rawKind = kind;
    o.error = error;
    return o;
}

/* ========================================================================== */
static void test_classify_and_error(void)
{
    line_frame_t f;

    g_lineCfg.sensorMode = LINE_SENSOR_5CH;   /* 本组用例验证原五路逻辑 */

    f = frameOf(0);
    CHECK_EQ(routeObserve(&f), Lost);
    CHECK_EQ(routeError(&f), 0);

    f = frameOf(LINE_BIT_M);
    CHECK_EQ(routeObserve(&f), Center);
    CHECK_EQ(routeError(&f), 0);

    f = frameOf(LINE_BIT_LL | LINE_BIT_LM | LINE_BIT_M);
    CHECK_EQ(routeObserve(&f), Branch_L);
    CHECK_EQ(routeError(&f), 4);

    f = frameOf(LINE_BIT_M | LINE_BIT_RM | LINE_BIT_RR);
    CHECK_EQ(routeObserve(&f), Branch_R);
    CHECK_EQ(routeError(&f), -4);

    f = frameOf(0x1Fu);
    CHECK_EQ(routeObserve(&f), Cross);

    /* 四路外侧黑、中间白：宽横线/交叉，不是岔路 */
    f = frameOf(LINE_BIT_LL | LINE_BIT_LM | LINE_BIT_RM | LINE_BIT_RR);
    CHECK_EQ(routeObserve(&f), Cross);

    /* 四路黑且 RR 白：左岔；四路黑且 LL 白：右岔 */
    f = frameOf(LINE_BIT_LL | LINE_BIT_LM | LINE_BIT_M | LINE_BIT_RM);
    CHECK_EQ(routeObserve(&f), Branch_L);
    f = frameOf(LINE_BIT_LM | LINE_BIT_M | LINE_BIT_RM | LINE_BIT_RR);
    CHECK_EQ(routeObserve(&f), Branch_R);

    f = frameOf(LINE_BIT_LM);
    CHECK_EQ(routeObserve(&f), Guide);
    CHECK_EQ(routeError(&f), 1);

    f = frameOf(LINE_BIT_RM);
    CHECK_EQ(routeObserve(&f), Guide);
    CHECK_EQ(routeError(&f), -1);

    f = frameOf(LINE_BIT_LL | LINE_BIT_LM);
    CHECK_EQ(routeObserve(&f), Guide);
    CHECK_EQ(routeError(&f), 4);

    f = frameOf(LINE_BIT_RR);
    CHECK_EQ(routeObserve(&f), Guide);
    CHECK_EQ(routeError(&f), -3);
}

static void test_observe_debounce(void)
{
    line_obs_t o;
    line_frame_t f;

    lineObserveReset();
    f = frameOf(LINE_BIT_M);
    lineObserve(&f, &o);
    CHECK_EQ(o.kind, Center);         /* 第一帧立即生效 */
    CHECK_EQ(o.changed, 1);

    /* 单帧毛刺：不改变已确认线型 */
    f = frameOf(LINE_BIT_LM | LINE_BIT_M);
    lineObserve(&f, &o);
    CHECK_EQ(o.kind, Center);
    CHECK_EQ(o.rawKind, Guide);
    CHECK_EQ(o.error, 1);

    /* 连续第二帧才确认 Guide */
    lineObserve(&f, &o);
    CHECK_EQ(o.kind, Guide);
    CHECK_EQ(o.changed, 1);
}

static void test_control_follow_and_lost(void)
{
    line_ctrl_t c;
    chassis_cmd_t cmd;
    line_obs_t o;

    lineControlStart(&c);
    o = obsOf(Center, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 0, &cmd), LINE_CTRL_FOLLOW);
    CHECK_EQ(cmd.front, g_lineCfg.baseSpeed);
    CHECK_EQ(cmd.rotate, 0);
    CHECK_EQ(cmd.lateral, 0);

    /* LM 黑：error=+1。第一拍含微分项 Kd*(1-0)，第二拍同误差只剩比例项 Kp */
    o = obsOf(Guide, 1);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 10, &cmd), LINE_CTRL_FOLLOW);
    CHECK_EQ(cmd.rotate, g_lineCfg.kp + g_lineCfg.kd);
    CHECK_EQ(cmd.front, g_lineCfg.baseSpeed - g_lineCfg.speedDropPerErr);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 15, &cmd), LINE_CTRL_FOLLOW);
    CHECK_EQ(cmd.rotate, g_lineCfg.kp);

    /* 转大弯 error=+4 时转向被限幅、速度不低于下限 */
    o = obsOf(Guide, 4);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 20, &cmd), LINE_CTRL_FOLLOW);
    CHECK(cmd.rotate <= g_lineCfg.rotateMax);
    CHECK(cmd.front >= g_lineCfg.minSpeed);

    /* 丢线：沿最后一次偏差方向找线（左），不是直行 */
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 30, &cmd), LINE_CTRL_SEARCH_LEFT);
    CHECK_EQ(cmd.front, 0);
    CHECK_EQ(cmd.rotate, g_lineCfg.searchSpeed);
    CHECK_EQ(c.lostEvents, 1u);

    /* 找线超时 -> FAULT，指令归零 */
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 30u + g_lineCfg.searchTimeoutMs, &cmd),
             LINE_CTRL_FAULT);
    CHECK_EQ(cmd.front, 0);
    CHECK_EQ(cmd.rotate, 0);

    /* 不允许找线时，丢线立即故障 */
    lineControlStart(&c);
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 0u, 0u, 100, &cmd), LINE_CTRL_FAULT);

    /* 允许跨虚线（第二段）：短时直行保持，线重现立刻恢复，超时转找线 */
    lineControlStart(&c);
    o = obsOf(Center, 0);
    (void)lineControlStep(&c, &o, 1u, 0u, 150, &cmd);
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 1u, 160, &cmd), LINE_CTRL_GAP);
    CHECK_EQ(cmd.front, g_lineCfg.baseSpeed);
    CHECK_EQ(cmd.rotate, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 1u, 160u + g_lineCfg.gapTimeoutMs - 1u, &cmd),
             LINE_CTRL_GAP);
    o = obsOf(Guide, -1);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 1u, 160u + g_lineCfg.gapTimeoutMs, &cmd),
             LINE_CTRL_FOLLOW);
    CHECK_EQ(cmd.rotate, -g_lineCfg.kp);   /* 重新捕获线不产生微分冲击 */

    lineControlStart(&c);
    o = obsOf(Center, 0);
    (void)lineControlStep(&c, &o, 1u, 0u, 300, &cmd);
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 1u, 310, &cmd), LINE_CTRL_GAP);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 1u, 310u + g_lineCfg.gapTimeoutMs, &cmd),
             LINE_CTRL_SEARCH_LEFT);

    /* 找线过程中看到线，回到 FOLLOW */
    lineControlStart(&c);
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 200, &cmd), LINE_CTRL_SEARCH_LEFT);
    o = obsOf(Center, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 210, &cmd), LINE_CTRL_FOLLOW);
    CHECK_EQ(cmd.front, g_lineCfg.baseSpeed);

    /* STOP 状态恒为零 */
    lineControlStop(&c);
    o = obsOf(Center, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 220, &cmd), LINE_CTRL_STOP);
    CHECK_EQ(cmd.front, 0);
    CHECK_EQ(cmd.rotate, 0);
}

static void test_motion(void)
{
    line_motion_t m;
    chassis_cmd_t cmd;

    motionInit(&m);
    CHECK_EQ(motionStep(&m, 0, 0, &cmd), LINE_MOTION_IDLE);
    CHECK_EQ(cmd.front, 0);

    /* 计数模式：delta >= counts 才算完成 */
    motionStartForward(&m, 1000, 30, 500, 0, 0, 1000);
    CHECK_EQ(motionStep(&m, 1200, 10, &cmd), LINE_MOTION_RUNNING);
    CHECK_EQ(cmd.front, 30);
    CHECK_EQ(motionStep(&m, 1499, 20, &cmd), LINE_MOTION_RUNNING);
    CHECK_EQ(motionStep(&m, 1500, 30, &cmd), LINE_MOTION_DONE);
    CHECK_EQ(cmd.front, 0);

    /* 倒退不当作进展，最终由超时停车 */
    motionStartForward(&m, 1000, 30, 500, 0, 0, 100);
    CHECK_EQ(motionStep(&m, 900, 50, &cmd), LINE_MOTION_RUNNING);
    CHECK_EQ(motionStep(&m, 1000, 100, &cmd), LINE_MOTION_FAULT);
    CHECK_EQ(cmd.front, 0);

    /* 计时模式：counts=0 时按 durationMs 完成 */
    motionStartForward(&m, 0, 25, 0, 1500, 0, 2500);
    CHECK_EQ(motionStep(&m, 0, 1490, &cmd), LINE_MOTION_RUNNING);
    CHECK_EQ(motionStep(&m, 0, 1500, &cmd), LINE_MOTION_DONE);

    motionAbort(&m);
    CHECK_EQ(motionStatus(&m), LINE_MOTION_IDLE);
}

/* ========================================================================== */
typedef struct {
    line_mission_t m;
    line_obs_t obs;
    int32_t travel;
    int32_t turnCounts;
    uint8_t route;
    uint8_t light;
    uint8_t online;
    uint32_t greenAgeMs;          /* 传给 mission 的 visionGreenAgeMs */
    line_motion_state_t motion;
    uint32_t now;
} sim_t;

static void simInit(sim_t *s)
{
    memset(s, 0, sizeof(*s));
    lineMissionInit(&s->m);
    s->obs = obsOf(Center, 0);
    s->light = VISION_LIGHT_NONE;
}

static line_intent_t simTick(sim_t *s)
{
    s->now += 10u;
    line_inputs_t in;
    in.nowMs = s->now;
    in.obs = &s->obs;
    in.travel = s->travel;
    in.turnCounts = s->turnCounts;
    in.route = s->route;
    in.light = s->light;
    in.visionOnline = s->online;
    in.visionGreenAgeMs = s->greenAgeMs;
    in.motion = s->motion;

    line_intent_t it;
    lineMissionStep(&s->m, &in, &it);
    return it;
}

/* 原地转按 pivotTurnMs 定时完成：保持给定观测一直 tick，直到离开 CORNER_PIVOT。
 * 退出时刻不得早于 pivotTurnMs（防止探头图案提前判停的回归）。 */
static line_intent_t simRunPivot(sim_t *s, line_routeType_t kind, int8_t err)
{
    line_intent_t it;
    uint32_t start = s->now;
    s->obs = obsOf(kind, err);
    for (int i = 0; i < 1000; i++) {
        it = simTick(s);
        if (s->m.state != LINE_STATE_CORNER_PIVOT) {
            CHECK((uint32_t)(s->now - start) >= g_lineCfg.pivotTurnMs);
            return it;
        }
        CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    }
    CHECK(0);
    return it;
}

static void test_mission_happy_path_route1(void)
{
    sim_t s;
    line_intent_t it;
    simInit(&s);

    /* 无路线时 WAIT_ROUTE 原地等待，不自己开 */
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_WAIT_ROUTE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    CHECK_EQ(it.speed, 0);

    /* 路线锁存为 1（红方左侧） */
    s.route = 1;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_FORK);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(s.m.route, 1);

    /* 到第一个岔道 Cross：停一拍，再向左原地转 */
    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_FORK_CHOOSE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);

    /* 按实测时间转满 pivotTurnMs；期间即使探头提前看到 Center 也不能提前退出 */
    it = simRunPivot(&s, Center, 0);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 离开岔道后，下一次 Cross 才是绕圈入口 */
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CIRCLE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 绕圈：第一次出口分支（红方右侧 Branch_R）忽略，第二次才出去 */
    s.obs = obsOf(Guide, -1);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CIRCLE_FOLLOW);

    s.obs = obsOf(Branch_R, -4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CIRCLE_FOLLOW);   /* 第一次忽略 */
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(s.m.exitCount, 1u);

    s.obs = obsOf(Guide, -1);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CIRCLE_FOLLOW);

    s.obs = obsOf(Branch_R, -4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, -1);

    it = simRunPivot(&s, Guide, -1);
    CHECK_EQ(s.m.state, LINE_STATE_TO_TUNNEL);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 到隧道等待点（Cross 停止标记） */
    s.travel = 1234;
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_TUNNEL);

    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

    /* 红灯/黄灯/离线：无论多久都保持零输出，不进入隧道 */
    s.light = VISION_LIGHT_RED;
    s.online = 1;
    for (int i = 0; i < 50; i++) {
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    s.light = VISION_LIGHT_YELLOW;
    for (int i = 0; i < 30; i++) {
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }

    /* 绿灯必须连续保持 greenConfirmMs 才放行 */
    s.light = VISION_LIGHT_GREEN;
    s.online = 1;
    int sawForward = 0;
    for (int i = 0; i < 40; i++) {
        it = simTick(&s);
        if (it.kind == LINE_INTENT_FORWARD) {
            sawForward = 1;
            break;
        }
        CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    CHECK_EQ(sawForward, 1);
    CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_CROSS);
    CHECK_EQ(it.speed, g_lineCfg.tunnelSpeed);
    CHECK_EQ(it.counts, (g_lineCfg.tunnelCounts > 0) ? g_lineCfg.tunnelCounts : 0);
    CHECK_EQ(it.durationMs, (g_lineCfg.tunnelCounts > 0) ? 0 : g_lineCfg.tunnelTimeMs);
    CHECK_EQ(it.timeoutMs, g_lineCfg.tunnelTimeoutMs);

    /* 绿灯闪烁：连续绿不足 greenConfirmMs 不放行；变红会清零计时 */
    sim_t s2;
    simInit(&s2);
    s2.route = 2;
    (void)simTick(&s2);                     /* TO_FORK */
    s2.obs = obsOf(Cross, 0);
    (void)simTick(&s2);                     /* FORK_CHOOSE */
    (void)simTick(&s2);                     /* ROUTE_FOLLOW */
    s2.obs = obsOf(Center, 0);
    (void)simTick(&s2);                     /* leave/arm cross */
    s2.obs = obsOf(Cross, 0);
    (void)simTick(&s2);                     /* CIRCLE_FOLLOW */
    s2.obs = obsOf(Guide, -1);
    (void)simTick(&s2);
    s2.obs = obsOf(Branch_R, -4);
    (void)simTick(&s2);                     /* exit #1 ignored */
    s2.obs = obsOf(Guide, -1);
    (void)simTick(&s2);
    s2.obs = obsOf(Branch_R, -4);
    (void)simTick(&s2);                     /* exit #2 -> pivot */
    (void)simRunPivot(&s2, Center, 0);      /* 转满 -> TO_TUNNEL */
    s2.obs = obsOf(Cross, 0);
    it = simTick(&s2);                      /* TUNNEL_WAIT */
    CHECK_EQ(s2.m.state, LINE_STATE_TUNNEL_WAIT);

    for (int i = 0; i < 40; i++) {          /* 先满足 transferHoldMs */
        (void)simTick(&s2);
    }
    s2.online = 1;
    s2.light = VISION_LIGHT_GREEN;
    for (int i = 0; i < 12; i++) {          /* 第 12 拍末只过了 110ms，仍不足 120ms */
        it = simTick(&s2);
        CHECK_EQ(s2.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    it = simTick(&s2);                      /* 第 13 拍达到 120ms 才放行 */
    CHECK_EQ(s2.m.state, LINE_STATE_TUNNEL_CROSS);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);

    /* 再来一次：中途闪红必须把绿灯计时清零重来 */
    simInit(&s2);
    s2.route = 2;
    (void)simTick(&s2);
    s2.obs = obsOf(Cross, 0);
    (void)simTick(&s2);
    (void)simTick(&s2);
    s2.obs = obsOf(Center, 0);
    (void)simTick(&s2);
    s2.obs = obsOf(Cross, 0);
    (void)simTick(&s2);
    s2.obs = obsOf(Guide, -1);
    (void)simTick(&s2);
    s2.obs = obsOf(Branch_R, -4);
    (void)simTick(&s2);
    s2.obs = obsOf(Guide, -1);
    (void)simTick(&s2);
    s2.obs = obsOf(Branch_R, -4);
    (void)simTick(&s2);
    (void)simRunPivot(&s2, Center, 0);
    s2.obs = obsOf(Cross, 0);
    (void)simTick(&s2);
    CHECK_EQ(s2.m.state, LINE_STATE_TUNNEL_WAIT);
    for (int i = 0; i < 40; i++) {
        (void)simTick(&s2);
    }
    s2.online = 1;
    s2.light = VISION_LIGHT_GREEN;
    for (int i = 0; i < 12; i++) {
        it = simTick(&s2);
        CHECK_EQ(s2.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    s2.light = VISION_LIGHT_RED;
    it = simTick(&s2);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    s2.light = VISION_LIGHT_GREEN;
    for (int i = 0; i < 12; i++) {          /* 重新计时，再连续 12 拍仍不足 120ms */
        it = simTick(&s2);
        CHECK_EQ(s2.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    it = simTick(&s2);                      /* 第 13 拍达到 120ms 才放行 */
    CHECK_EQ(s2.m.state, LINE_STATE_TUNNEL_CROSS);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);

    /* 过隧道：运动 RUNNING 时保持 FORWARD，DONE 后进入第二段 */
    s.motion = LINE_MOTION_RUNNING;
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_CROSS);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);

    s.motion = LINE_MOTION_DONE;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_SEGMENT2);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(it.allowGap, 1u);

    /* 第二段是虚线：短时全白不能当终点，保持 FOLLOW + allowGap，由 control 直行跨隙 */
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_SEGMENT2);
    s.obs = obsOf(Lost, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_SEGMENT2);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(it.allowGap, 1u);

    /* 到建筑台前看到 Cross 停止标记才停车并保持 */
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_SEGMENT2);
    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_AT_BUILDING);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    for (int i = 0; i < 10; i++) {
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_AT_BUILDING);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    CHECK_EQ(s.m.faultCode, LINE_FAULT_NONE);
}

static void test_mission_route2_straight_and_faults(void)
{
    sim_t s;
    line_intent_t it;
    simInit(&s);

    /* 路线 2：岔道口不原地转，直接直行 */
    s.route = 2;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_FORK);
    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_FORK_CHOOSE);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* WAIT_ROUTE 超时且无兜底 -> FAULT，之后永远零输出 */
    simInit(&s);
    for (int i = 0; i < 510; i++) {
        it = simTick(&s);
    }
    CHECK_EQ(s.m.state, LINE_STATE_FAULT);
    CHECK_EQ(s.m.faultCode, LINE_FAULT_WAIT_ROUTE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    for (int i = 0; i < 20; i++) {
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_FAULT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
        CHECK_EQ(it.speed, 0);
    }

    /* 回退模式（pivotTurnMs=0）：图案始终看不到中线 -> PIVOT_TIMEOUT 停车 */
    {
        uint16_t savedTurnMs = g_lineCfg.pivotTurnMs;
        g_lineCfg.pivotTurnMs = 0u;
        simInit(&s);
        s.route = 1;
        (void)simTick(&s);
        s.obs = obsOf(Cross, 0);
        (void)simTick(&s);
        (void)simTick(&s);          /* CORNER_PIVOT, dir=+1 */
        s.obs = obsOf(Branch_L, 4);
        for (int i = 0; i < 250; i++) {
            it = simTick(&s);
            if (s.m.state == LINE_STATE_FAULT) break;
        }
        CHECK_EQ(s.m.state, LINE_STATE_FAULT);
        CHECK_EQ(s.m.faultCode, LINE_FAULT_PIVOT_TIMEOUT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
        g_lineCfg.pivotTurnMs = savedTurnMs;
    }

    /* 外部控制故障注入：进入 FAULT 并保留来源状态 */
    simInit(&s);
    s.route = 3;
    (void)simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_FORK);
    lineMissionFault(&s.m, LINE_FAULT_CONTROL_LOST);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_FAULT);
    CHECK_EQ(s.m.faultCode, LINE_FAULT_CONTROL_LOST);
    CHECK_EQ(s.m.faultOrigin, LINE_STATE_TO_FORK);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
}

static void test_mission_tunnel_wait_timeout(void)
{
    sim_t s;
    line_intent_t it;

    /* 通过 route=2 的 Straight 路径走到隧道等待点，再验证等灯超时 */
    simInit(&s);
    s.route = 2;
    (void)simTick(&s);                     /* TO_FORK */
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);                     /* FORK_CHOOSE */
    (void)simTick(&s);                     /* ROUTE_FOLLOW */
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);                     /* leave fork, arm next Cross */
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);                     /* CIRCLE_FOLLOW */
    s.obs = obsOf(Guide, -1);
    (void)simTick(&s);
    s.obs = obsOf(Branch_R, -4);
    (void)simTick(&s);                     /* 第一次出口忽略 */
    s.obs = obsOf(Guide, -1);
    (void)simTick(&s);
    s.obs = obsOf(Branch_R, -4);
    (void)simTick(&s);                     /* 第二次出口 -> CORNER_PIVOT */
    it = simRunPivot(&s, Center, 0);
    CHECK_EQ(s.m.state, LINE_STATE_TO_TUNNEL);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);

    /* 视觉在线但一直是红灯，超过 tunnelWaitTimeoutMs 必须故障停车 */
    s.online = 1;
    s.light = VISION_LIGHT_RED;
    for (int i = 0; i < 1600; i++) {
        it = simTick(&s);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
        if (s.m.state == LINE_STATE_FAULT) break;
    }
    CHECK_EQ(s.m.state, LINE_STATE_FAULT);
    CHECK_EQ(s.m.faultCode, LINE_FAULT_TUNNEL_WAIT_TIMEOUT);
}

static void test_3ch_classify_and_error(void)
{
    line_sensor_mode_t savedMode = g_lineCfg.sensorMode;
    line_frame_t f;
    line_obs_t o;

    g_lineCfg.sensorMode = LINE_SENSOR_3CH;

    /* 8 种三路组合（rawBits 只用 bit1/2/3 = LM/M/RM） */
    f = frameOf(0x00);
    CHECK_EQ(routeObserve(&f), Lost);
    CHECK_EQ(routeError(&f), 0);

    f = frameOf(0x02);                 /* LM only */
    CHECK_EQ(routeObserve(&f), Branch_L);
    CHECK_EQ(routeError(&f), 3);

    f = frameOf(0x04);                 /* M only */
    CHECK_EQ(routeObserve(&f), Center);
    CHECK_EQ(routeError(&f), 0);

    f = frameOf(0x06);                 /* LM+M */
    CHECK_EQ(routeObserve(&f), Guide);
    CHECK_EQ(routeError(&f), 1);

    f = frameOf(0x08);                 /* RM only */
    CHECK_EQ(routeObserve(&f), Branch_R);
    CHECK_EQ(routeError(&f), -3);

    f = frameOf(0x0C);                 /* M+RM */
    CHECK_EQ(routeObserve(&f), Guide);
    CHECK_EQ(routeError(&f), -1);

    f = frameOf(0x0A);                 /* LM+RM，M 白 */
    CHECK_EQ(routeObserve(&f), Cross);
    CHECK_EQ(routeError(&f), 0);

    f = frameOf(0x0E);                 /* 全三路黑 */
    CHECK_EQ(routeObserve(&f), Cross);
    CHECK_EQ(routeError(&f), 0);

    /* 坏掉的 LL/RR 位即使残留为 1 也必须被忽略 */
    f = frameOf(0x03);                 /* LL|LM，只看 LM */
    CHECK_EQ(routeObserve(&f), Branch_L);
    CHECK_EQ(routeError(&f), 3);
    f = frameOf(0x1C);                 /* RR|RM|M，只看 RM+M */
    CHECK_EQ(routeObserve(&f), Guide);
    CHECK_EQ(routeError(&f), -1);

    /* 观测去抖照常工作：三路时 Branch_R 对应 RM only */
    lineObserveReset();
    f = frameOf(0x04);
    lineObserve(&f, &o);
    CHECK_EQ(o.kind, Center);
    f = frameOf(0x08);
    lineObserve(&f, &o);
    CHECK_EQ(o.kind, Center);          /* 单帧毛刺不改确认值 */
    CHECK_EQ(o.rawKind, Branch_R);
    CHECK_EQ(o.error, -3);
    lineObserve(&f, &o);
    CHECK_EQ(o.kind, Branch_R);

    g_lineCfg.sensorMode = savedMode;
}

static int32_t s_debugTurnCounts;

static line_intent_t debugTick(line_debug_t *d, line_obs_t *obs, uint32_t *now,
                               uint8_t route, uint8_t light, uint8_t online,
                               line_motion_state_t motion)
{
    *now += 10u;
    line_inputs_t in;
    in.nowMs = *now;
    in.obs = obs;
    in.travel = 0;
    in.turnCounts = s_debugTurnCounts;
    in.route = route;
    in.light = light;
    in.visionOnline = online;
    in.visionGreenAgeMs = 0u;
    in.motion = motion;
    line_intent_t it;
    lineDebugStep(d, &in, &it);
    return it;
}

static void test_debug_modes(void)
{
    line_cfg_t saved = g_lineCfg;
    line_debug_t d;
    line_intent_t it;
    line_obs_t obs;
    uint32_t now;

    /* 这一组用例沿用旧的“单帧正常中线即武装”行为；稳定保持由 test_corner_rearm_stability 覆盖。 */
    g_lineCfg.cornerRearmMs = 0u;

    /* MONITOR：不管视觉给什么、传感器是什么，车都不动 */
    g_lineCfg.debugMode = LINE_DBG_MONITOR;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 1, VISION_LIGHT_GREEN, 1, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    CHECK_EQ(d.stopped, 0u);

    /* FOLLOW：没有视觉（route=0/offline）也直接开始简单巡线 */
    g_lineCfg.debugMode = LINE_DBG_FOLLOW;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(it.allowSearch, 1u);
    CHECK_EQ(it.allowGap, 0u);
    obs = obsOf(Guide, 1);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* CORNER：起步先严格找线（Branch/黑框不算）-> 巡线 -> Branch 原地转满 pivotTurnMs；
     * 转完若仍压在 Branch 上不会立刻二次触发，看到正常中线后才重新武装 */
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Branch_L, 4);          /* 起始格黑块不算找到线：仍直行进找线 */
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    CHECK_EQ(d.lineSeen, 0u);
    obs = obsOf(Center, 0);            /* 真正中线进入巡线 */
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(d.lineSeen, 1u);
    obs = obsOf(Branch_L, 4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);
    CHECK_EQ(d.cornerPivot, 1u);
    uint32_t pivotStart = now;
    obs = obsOf(Center, 0);            /* 旋转中即使看到 Center 也不能提前退出 */
    for (int i = 0; i < 100; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        if (d.cornerPivot == 0u) break;
        CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    }
    CHECK_EQ(d.cornerPivot, 0u);
    CHECK((now - pivotStart) >= (uint32_t)g_lineCfg.pivotTurnMs);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(d.cornerArmed, 1u);       /* 结束时是正常中线：已重新武装 */
    obs = obsOf(Branch_R, -4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, -1);
    /* 这次转完仍压在 Branch_R 上：不重新武装，残留 Branch 不立刻再次触发 */
    pivotStart = now;
    for (int i = 0; i < 100; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        if (d.cornerPivot == 0u) break;
        CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    }
    CHECK_EQ(d.cornerPivot, 0u);
    CHECK((now - pivotStart) >= (uint32_t)g_lineCfg.pivotTurnMs);
    CHECK_EQ(d.cornerArmed, 0u);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(d.cornerArmed, 1u);
    obs = obsOf(Branch_L, 4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);

    /* 运行中改 debugMode 不需要重进 AUTO；下一步从新模式重来 */
    g_lineCfg.debugMode = LINE_DBG_FOLLOW;
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    obs = obsOf(Center, 0);            /* 新模式重新找线，先确认真正中线 */
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    obs = obsOf(Branch_L, 4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);

    /* 回退模式 pivotTurnMs=0：图案一直看不到中线 -> debugStopped + PIVOT_TIMEOUT */
    {
        uint16_t savedTurnMs = g_lineCfg.pivotTurnMs;
        g_lineCfg.pivotTurnMs = 0u;
        g_lineCfg.debugMode = LINE_DBG_CORNER;
        lineDebugReset(&d);
        now = 0;
        obs = obsOf(Center, 0);
        (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        obs = obsOf(Branch_L, 4);
        (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        for (int i = 0; i < 250; i++) {
            it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
            if (d.stopped != 0u) break;
        }
        CHECK_EQ(d.stopped, 1u);
        CHECK_EQ(d.faultCode, LINE_FAULT_PIVOT_TIMEOUT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
        g_lineCfg.pivotTurnMs = savedTurnMs;
    }

    /* TURN：按 debugTurnDir/debugTurnMs 只转一次后停 */
    g_lineCfg.debugMode = LINE_DBG_TURN;
    g_lineCfg.debugTurnDir = -1;
    g_lineCfg.debugTurnMs = 100;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, -1);
    CHECK_EQ(d.stopped, 0u);
    for (int i = 0; i < 20; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        if (d.stopped != 0u) break;
    }
    CHECK_EQ(d.stopped, 1u);
    CHECK_EQ(d.faultCode, LINE_FAULT_NONE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

    /* FORWARD：按 counts 前进一次，motion DONE 后停 */
    g_lineCfg.debugMode = LINE_DBG_FORWARD;
    g_lineCfg.debugForwardSpeed = 30;
    g_lineCfg.debugForwardCounts = 500;
    g_lineCfg.debugForwardTimeoutMs = 1000;
    lineDebugReset(&d);
    now = 0;
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    CHECK_EQ(it.speed, 30);
    CHECK_EQ(it.counts, 500);
    CHECK_EQ(it.durationMs, 0);
    CHECK_EQ(it.timeoutMs, 1000);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_DONE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    CHECK_EQ(d.stopped, 1u);
    CHECK_EQ(d.faultCode, LINE_FAULT_NONE);

    /* TUNNEL：红灯一直停；稳定绿灯才直行；运动完成后停 */
    g_lineCfg.debugMode = LINE_DBG_TUNNEL;
    lineDebugReset(&d);
    now = 0;
    for (int i = 0; i < 20; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_RED, 1, LINE_MOTION_IDLE);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
        CHECK_EQ(d.stopped, 0u);
    }
    int sawForward = 0;
    for (int i = 0; i < 30; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_GREEN, 1, LINE_MOTION_IDLE);
        if (it.kind == LINE_INTENT_FORWARD) {
            sawForward = 1;
            break;
        }
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    CHECK_EQ(sawForward, 1);
    CHECK_EQ(d.tunnelPhase, 1u);
    CHECK_EQ(it.speed, g_lineCfg.tunnelSpeed);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_GREEN, 1, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_GREEN, 1, LINE_MOTION_DONE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    CHECK_EQ(d.stopped, 1u);
    CHECK_EQ(d.faultCode, LINE_FAULT_NONE);

    /* TUNNEL 视觉掉线（即使灯色字段残留绿色）也不能走，超时故障 */
    g_lineCfg.debugMode = LINE_DBG_TUNNEL;
    g_lineCfg.tunnelWaitTimeoutMs = 100;
    lineDebugReset(&d);
    now = 0;
    for (int i = 0; i < 30; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_GREEN, 0, LINE_MOTION_IDLE);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
        if (d.stopped != 0u) break;
    }
    CHECK_EQ(d.stopped, 1u);
    CHECK_EQ(d.faultCode, LINE_FAULT_TUNNEL_WAIT_TIMEOUT);

    g_lineCfg = saved;
}

/* 完整流程里的绿灯安全窗口：绿灯已持续超过 tunnelGreenMaxAgeMs 不发车；
 * 等下一轮绿灯从新起点确认（而不是沿用旧绿灯的确认计时）。 */
static void test_mission_green_age_window(void)
{
    sim_t s;
    line_intent_t it;
    simInit(&s);
    s.route = 2;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    s.obs = obsOf(Guide, -1);
    (void)simTick(&s);
    s.obs = obsOf(Branch_R, -4);
    (void)simTick(&s);
    s.obs = obsOf(Guide, -1);
    (void)simTick(&s);
    s.obs = obsOf(Branch_R, -4);
    (void)simTick(&s);
    (void)simRunPivot(&s, Center, 0);
    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

    for (int i = 0; i < 40; i++) {
        (void)simTick(&s);                  /* 满足 transferHoldMs */
    }

    s.online = 1;
    s.light = VISION_LIGHT_GREEN;
    s.greenAgeMs = (uint32_t)g_lineCfg.tunnelGreenMaxAgeMs + 1u;

    /* 绿灯已老：即使连续 30 拍绿灯也不发车（等下一轮红->绿） */
    for (int i = 0; i < 30; i++) {
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }

    /* 新绿灯（年龄从首帧重新计）：仍要 greenConfirmMs 连续确认，12 拍不够 */
    s.greenAgeMs = 100u;
    for (int i = 0; i < 12; i++) {
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
        CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    }
    it = simTick(&s);                       /* 第 13 拍满 120ms 且 age 才 220ms */
    CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_CROSS);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    CHECK_EQ(it.speed, g_lineCfg.tunnelSpeed);

    /* 关闭年龄限制（0）：只要稳定绿灯+确认时间够就放行，不再卡 age */
    simInit(&s);
    s.route = 2;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    s.obs = obsOf(Guide, -1);
    (void)simTick(&s);
    s.obs = obsOf(Branch_R, -4);
    (void)simTick(&s);
    s.obs = obsOf(Guide, -1);
    (void)simTick(&s);
    s.obs = obsOf(Branch_R, -4);
    (void)simTick(&s);
    (void)simRunPivot(&s, Center, 0);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);

    {
        uint16_t savedAge = g_lineCfg.tunnelGreenMaxAgeMs;
        g_lineCfg.tunnelGreenMaxAgeMs = 0u;
        for (int i = 0; i < 40; i++) {
            (void)simTick(&s);
        }
        s.online = 1;
        s.light = VISION_LIGHT_GREEN;
        s.greenAgeMs = 5000u;
        for (int i = 0; i < 12; i++) {
            it = simTick(&s);
            CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_WAIT);
            CHECK_EQ(it.kind, LINE_INTENT_HOLD);
        }
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_TUNNEL_CROSS);
        CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
        g_lineCfg.tunnelGreenMaxAgeMs = savedAge;
    }
}

/* 起始格离线：WAIT_ROUTE 拿到路线后先直行找线，看到线转 TO_FORK/FOLLOW；
 * 直行到上界仍全白 -> FAULT(START_ADVANCE)；已在线或关闭时保持原路径。 */
static void test_mission_start_advance(void)
{
    line_cfg_t saved = g_lineCfg;
    sim_t s;
    line_intent_t it;

    simInit(&s);
    s.obs = obsOf(Lost, 0);
    s.route = 0;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_WAIT_ROUTE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

    s.route = 1;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_START_ADVANCE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    CHECK_EQ(it.speed, g_lineCfg.startAdvanceSpeed);
    CHECK_EQ(it.counts, (g_lineCfg.startAdvanceCounts > 0) ? g_lineCfg.startAdvanceCounts : 0);
    CHECK_EQ(it.durationMs, (g_lineCfg.startAdvanceCounts > 0) ? 0 : g_lineCfg.startAdvanceMs);
    CHECK_EQ(it.timeoutMs, g_lineCfg.startAdvanceTimeoutMs);

    s.motion = LINE_MOTION_RUNNING;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_START_ADVANCE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);

    /* 探头看到线：立刻转 TO_FORK + FOLLOW，不等 Cross */
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_FORK);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(it.allowSearch, 1u);

    /* 起始格黑框/宽黑块/彩色块：Guide(err=±4)、Cross、Branch 都不能算找到线 */
    simInit(&s);
    s.obs = obsOf(Guide, 4);
    s.route = 1;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_START_ADVANCE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    s.obs = obsOf(Cross, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_START_ADVANCE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_START_ADVANCE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    /* 真正的纵向中线进入内管：Guide ±1 才交还 FOLLOW */
    s.obs = obsOf(Guide, 1);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_FORK);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 已经在线上起步：不经过 START_ADVANCE */
    simInit(&s);
    s.obs = obsOf(Center, 0);
    s.route = 1;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_FORK);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 直行到上界仍全白：FAULT(START_ADVANCE) */
    simInit(&s);
    s.obs = obsOf(Lost, 0);
    s.route = 1;
    (void)simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_START_ADVANCE);
    s.motion = LINE_MOTION_DONE;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_FAULT);
    CHECK_EQ(s.m.faultCode, LINE_FAULT_START_ADVANCE);
    CHECK_EQ(s.m.faultOrigin, LINE_STATE_START_ADVANCE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

    /* 关闭起步直行（speed<=0）：保持旧的直接巡线行为 */
    g_lineCfg.startAdvanceSpeed = 0;
    simInit(&s);
    s.obs = obsOf(Lost, 0);
    s.route = 1;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_TO_FORK);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    g_lineCfg = saved;
}

/* 调试模式 FOLLOW 同样支持起始格直行找线；找到线后恢复原来的 PD/SEARCH 行为 */
static void test_debug_start_advance(void)
{
    line_cfg_t saved = g_lineCfg;
    line_debug_t d;
    line_intent_t it;
    line_obs_t obs;
    uint32_t now;

    g_lineCfg.debugMode = LINE_DBG_FOLLOW;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Lost, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    CHECK_EQ(it.speed, g_lineCfg.startAdvanceSpeed);
    CHECK_EQ(it.durationMs, (g_lineCfg.startAdvanceCounts > 0) ? 0 : g_lineCfg.startAdvanceMs);
    CHECK_EQ(it.timeoutMs, g_lineCfg.startAdvanceTimeoutMs);
    CHECK_EQ(d.stopped, 0u);
    CHECK_EQ(d.lineSeen, 0u);

    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    CHECK_EQ(d.lineSeen, 0u);

    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(d.lineSeen, 1u);

    /* 起始格黑框图案（Guide err+4 / Cross / Branch）不算找到线，继续直行 */
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Guide, 4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    CHECK_EQ(d.lineSeen, 0u);
    obs = obsOf(Cross, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    obs = obsOf(Branch_R, -4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FORWARD);
    obs = obsOf(Guide, -1);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_RUNNING);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(d.lineSeen, 1u);

    /* 找到线后再次丢线走正常 SEARCH（intent 仍是 FOLLOW），不再直行找线 */
    obs = obsOf(Lost, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 起始格一直看不到线：motion DONE -> START_ADVANCE 故障停车 */
    g_lineCfg.debugMode = LINE_DBG_FOLLOW;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Lost, 0);
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_DONE);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);
    CHECK_EQ(d.stopped, 1u);
    CHECK_EQ(d.faultCode, LINE_FAULT_START_ADVANCE);

    g_lineCfg = saved;
}

/* 完整流程的直角：必须先看到正常中线才允许 Branch 触发；转满 pivotTurnMs 才结束；
 * 转完若仍在 Branch 上不立刻二次触发，需看到 Center/Guide 再武装。 */
static void test_mission_corner_pivot_timing_and_guard(void)
{
    sim_t s;
    line_intent_t it;
    uint16_t savedRearm = g_lineCfg.cornerRearmMs;

    g_lineCfg.cornerRearmMs = 0u;      /* 本用例测定时 pivot/防残留连转；稳定武装另测 */
    simInit(&s);
    s.route = 2;                       /* 路线2：岔道直行，不经过路口转弯 */
    (void)simTick(&s);                 /* TO_FORK */
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);                 /* FORK_CHOOSE */
    (void)simTick(&s);                 /* ROUTE_FOLLOW */
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);

    /* 刚离开岔道还没看到正常中线：Branch 不能触发 */
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(s.m.cornerArmed, 0u);

    /* 看到 Center 后武装；Branch_L 触发左转 */
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
    CHECK_EQ(s.m.cornerArmed, 1u);
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);

    /* 旋转中即使探头提前看到 Center，也必须转满 pivotTurnMs 才退出 */
    it = simRunPivot(&s, Center, 0);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(s.m.cornerArmed, 1u);

    /* 第二次拐角：转完仍压 Branch_L -> 不重新武装，残留图案不会立刻再转 */
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    it = simRunPivot(&s, Branch_L, 4);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(s.m.cornerArmed, 0u);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
    CHECK_EQ(s.m.cornerArmed, 1u);

    g_lineCfg.cornerRearmMs = savedRearm;
}

/* 重新武装的稳定性：
 *  - 只有连续 cornerRearmMs 的严格中线（Center / Guide|err|<=1）才武装；
 *  - Guide±3/±4 斜压线不算中线；
 *  - 转后单帧扫到 Center 不会立刻武装，必须连续稳定后才允许下一次 Branch；
 *  - 以上规则同时覆盖 mission 和 LINE_DBG_CORNER。 */
static void test_corner_rearm_stability(void)
{
    line_cfg_t saved = g_lineCfg;
    sim_t s;
    line_intent_t it;
    line_debug_t d;
    line_obs_t obs;
    uint32_t now;
    uint32_t pivotStart;

    g_lineCfg.cornerRearmMs = 120u;

    /* ---------------- mission：路线2直行进入 ROUTE_FOLLOW ---------------- */
    simInit(&s);
    s.route = 2u;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(s.m.cornerArmed, 0u);

    /* 连续 120ms 之前不武装；第 13 个 10ms tick 才够 120ms */
    s.obs = obsOf(Center, 0);
    for (int i = 0; i < 12; i++) {
        it = simTick(&s);
        CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
        CHECK_EQ(s.m.cornerArmed, 0u);
    }
    (void)simTick(&s);
    CHECK_EQ(s.m.cornerArmed, 1u);

    /* 武装后才允许 Branch 触发 */
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);

    /* 转完即使探头是 Center 也不能单帧武装 */
    it = simRunPivot(&s, Center, 0);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(s.m.cornerArmed, 0u);
    CHECK_EQ(s.m.cleanActive, 0u);

    /* Guide±4（斜压线/外侧单边）连续 200ms 不算中线，Branch 不应触发 */
    s.obs = obsOf(Guide, 4);
    for (int i = 0; i < 20; i++) {
        it = simTick(&s);
        CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
        CHECK_EQ(s.m.cornerArmed, 0u);
    }
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 单帧 Center 后立刻 Branch：未到 120ms，仍不转 */
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
    CHECK_EQ(s.m.cornerArmed, 0u);
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 连续稳定后才能再次触发 */
    s.obs = obsOf(Center, 0);
    for (int i = 0; i < 13; i++) {
        (void)simTick(&s);
    }
    CHECK_EQ(s.m.cornerArmed, 1u);
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);

    /* ---------------- LINE_DBG_CORNER：同样规则 ---------------- */
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Center, 0);
    for (int i = 0; i < 12; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
        CHECK_EQ(d.cornerArmed, 0u);
    }
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerArmed, 1u);

    obs = obsOf(Branch_R, -4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, -1);
    CHECK_EQ(d.cornerPivot, 1u);

    pivotStart = now;
    obs = obsOf(Center, 0);
    for (int i = 0; i < 1000; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        if (d.cornerPivot == 0u) break;
        CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    }
    CHECK_EQ(d.cornerPivot, 0u);
    CHECK((now - pivotStart) >= (uint32_t)g_lineCfg.pivotTurnMs);
    CHECK_EQ(d.cornerArmed, 0u);
    CHECK_EQ(d.cleanActive, 0u);

    /* 斜压线 Guide±4 不武装 */
    obs = obsOf(Guide, -4);
    for (int i = 0; i < 20; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
        CHECK_EQ(d.cornerArmed, 0u);
    }
    /* 稳定 Center 后才重新允许 Branch */
    obs = obsOf(Center, 0);
    for (int i = 0; i < 12; i++) {
        (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        CHECK_EQ(d.cornerArmed, 0u);
    }
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerArmed, 1u);
    obs = obsOf(Branch_L, 4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);

    g_lineCfg = saved;
}

/* 找线重新捕获：
 *  - 只看 RM（0x08）等边缘一闪不能退出 SEARCH；
 *  - 看到 M 压线后先停住确认 searchConfirmMs，确认期间前进/转向都为 0；
 *  - 确认超时后回 FOLLOW；找线总超时不因中途闪到线而重置。 */
static void test_search_reacquire_stability(void)
{
    line_cfg_t saved = g_lineCfg;
    line_ctrl_t c;
    chassis_cmd_t cmd;
    line_obs_t o;

    g_lineCfg.searchConfirmMs = 80u;
    g_lineCfg.searchTimeoutMs = 500u;

    lineControlStart(&c);
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 100, &cmd), LINE_CTRL_SEARCH_LEFT);
    CHECK_EQ(cmd.rotate, g_lineCfg.searchSpeed);

    /* 仅 RM 黑（0x08，Guide err=-1）：旧逻辑会立刻回 FOLLOW；新逻辑必须继续找线 */
    o = obsOf(Guide, -1);
    o.bits = 0x08;
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 110, &cmd), LINE_CTRL_SEARCH_LEFT);
    CHECK_EQ(cmd.front, 0);
    CHECK_EQ(cmd.rotate, g_lineCfg.searchSpeed);

    /* M+RM（0x0C）中间 M 压线：进入静止确认，不能立刻前进 */
    o = obsOf(Guide, -1);
    o.bits = 0x0C;
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 120, &cmd), LINE_CTRL_SEARCH_LEFT);
    CHECK_EQ(cmd.front, 0);
    CHECK_EQ(cmd.rotate, 0);

    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 190, &cmd), LINE_CTRL_SEARCH_LEFT);
    CHECK_EQ(cmd.front, 0);
    CHECK_EQ(cmd.rotate, 0);

    /* 连续 80ms 确认完成 -> FOLLOW（本拍不再有微分冲击） */
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 200, &cmd), LINE_CTRL_FOLLOW);
    CHECK_EQ(cmd.front, g_lineCfg.baseSpeed - g_lineCfg.speedDropPerErr);
    CHECK_EQ(cmd.rotate, -g_lineCfg.kp);

    /* 中途闪一下线再丢失：找线总超时仍从进入 SEARCH 时算，不重置 */
    lineControlStart(&c);
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 300, &cmd), LINE_CTRL_SEARCH_LEFT);
    o = obsOf(Guide, -1);
    o.bits = 0x0C;
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 310, &cmd), LINE_CTRL_SEARCH_LEFT);
    o = obsOf(Lost, 0);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 320, &cmd), LINE_CTRL_SEARCH_LEFT);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 799, &cmd), LINE_CTRL_SEARCH_LEFT);
    CHECK_EQ(lineControlStep(&c, &o, 1u, 0u, 800, &cmd), LINE_CTRL_FAULT);
    CHECK_EQ(cmd.front, 0);
    CHECK_EQ(cmd.rotate, 0);

    g_lineCfg = saved;
}

/* 编码器定角：pivotTurnCounts > 0 时按 |turnCounts 增量| 结束，pivotTurnMs 不再决定结束。
 * 同时覆盖 mission 和 LINE_DBG_CORNER。 */
static void test_encoder_pivot_target(void)
{
    line_cfg_t saved = g_lineCfg;
    sim_t s;
    line_intent_t it;
    line_debug_t d;
    line_obs_t obs;
    uint32_t now;
    uint32_t startNow;

    g_lineCfg.pivotTurnCounts = 100;
    g_lineCfg.pivotTurnMs = 10;       /* 故意设小：不应按时间提前退出 */
    g_lineCfg.pivotTimeoutMs = 2000;
    g_lineCfg.cornerRearmMs = 0u;

    /* ---------------- mission ---------------- */
    simInit(&s);
    s.route = 2u;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);                /* cornerRearmMs=0：单帧即武装 */
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);

    /* 时间已超过 pivotTurnMs，但计数不足 -> 继续转 */
    s.obs = obsOf(Center, 0);
    startNow = s.now;
    for (int i = 0; i < 3; i++) {
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
        CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    }
    CHECK((s.now - startNow) >= (uint32_t)g_lineCfg.pivotTurnMs);

    /* 9 个 10ms tick 各 +10 counts = 90 <100；第 10 次到 100 才结束 */
    for (int i = 0; i < 9; i++) {
        s.turnCounts += 10;
        it = simTick(&s);
        CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
        CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    }
    s.turnCounts = 100;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* ---------------- LINE_DBG_CORNER ---------------- */
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    lineDebugReset(&d);
    now = 0;
    s_debugTurnCounts = 0;
    obs = obsOf(Center, 0);
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerArmed, 1u);
    obs = obsOf(Branch_R, -4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(d.cornerPivot, 1u);

    s_debugTurnCounts = 90;
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerPivot, 1u);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    s_debugTurnCounts = 100;
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerPivot, 0u);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    s_debugTurnCounts = 0;

    g_lineCfg = saved;
}

/* 通用线停：编码器计数超过 pivotMinCounts 后，若探头 rawBits 出现最窄 Center(0x04)
 * 可提前结束；Guide/0x0E(error=0) 不算（拐角横臂假中心），没到最小计数也不能停；
 * mission 和 LINE_DBG_CORNER 都要走到该逻辑。 */
static void test_pivot_line_center_stop(void)
{
    line_cfg_t saved = g_lineCfg;
    sim_t s;
    line_intent_t it;
    line_debug_t d;
    line_obs_t obs;
    uint32_t now;

    g_lineCfg.pivotTurnCounts = 100;
    g_lineCfg.pivotMinCounts = 40;
    g_lineCfg.pivotTurnMs = 10;      /* 不应按时间结束 */
    g_lineCfg.pivotTimeoutMs = 2000;
    g_lineCfg.cornerRearmMs = 0u;

    /* ---------------- mission ---------------- */
    simInit(&s);
    s.route = 2u;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);                /* arm */
    s.obs = obsOf(Branch_L, 4);
    (void)simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);

    /* 少于最小计数：即使 Center 也不能停 */
    s.obs = obsOf(Center, 0);
    s.turnCounts = 30;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);

    /* 达到最小计数且新线正中最窄 Center：提前停（<目标100） */
    s.turnCounts = 40;
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* 第二次：Guide 0x0E(error=0) 不算；Center 才算 */
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);                /* cornerRearmMs=0：重新武装 */
    s.obs = obsOf(Branch_R, -4);
    (void)simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    s.turnCounts = 80;                /* 相对本次起转 +40 */
    s.obs = obsOf(Guide, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    s.turnCounts = 90;                /* +50 */
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_ROUTE_FOLLOW);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    /* ---------------- LINE_DBG_CORNER ---------------- */
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    lineDebugReset(&d);
    now = 0;
    s_debugTurnCounts = 0;
    obs = obsOf(Center, 0);
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    obs = obsOf(Branch_L, 4);
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerPivot, 1u);
    obs = obsOf(Center, 0);
    s_debugTurnCounts = 30;
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerPivot, 1u);
    s_debugTurnCounts = 40;
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(d.cornerPivot, 0u);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);

    g_lineCfg = saved;
}

/* 转角前进弧：右转补一点前进速度（抵消实测反向回退/探头前置量），左转可独立配置；
 * 调试 TURN 模式保持纯原地转，不能叠加前进。 */
static void test_pivot_forward_bias(void)
{
    line_cfg_t saved = g_lineCfg;
    sim_t s;
    line_intent_t it;
    line_debug_t d;
    line_obs_t obs;
    uint32_t now;

    g_lineCfg.pivotForwardLeft = 1;
    g_lineCfg.pivotForwardRight = 3;
    g_lineCfg.pivotTurnCounts = 100;
    g_lineCfg.pivotMinCounts = 0;
    g_lineCfg.pivotTurnMs = 10;
    g_lineCfg.pivotTimeoutMs = 2000;
    g_lineCfg.cornerRearmMs = 0u;

    /* mission：右转 Branch_R -> pivotForwardRight */
    simInit(&s);
    s.route = 2u;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
    s.obs = obsOf(Branch_R, -4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, -1);
    CHECK_EQ(it.pivotForward, 3);

    /* mission：左转 Branch_L -> pivotForwardLeft */
    simInit(&s);
    s.route = 2u;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);
    CHECK_EQ(it.pivotForward, 1);

    /* debug CORNER：同样带前进弧 */
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    lineDebugReset(&d);
    now = 0;
    s_debugTurnCounts = 0;
    obs = obsOf(Center, 0);
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    obs = obsOf(Branch_R, -4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, -1);
    CHECK_EQ(it.pivotForward, 3);

    /* debug TURN：纯原地转角标定，pivotForward 必须为 0 */
    g_lineCfg.debugMode = LINE_DBG_TURN;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.pivotForward, 0);

    g_lineCfg = saved;
}

int main(void)
{
    /* 旧用例保持定时 pivot / 立即找线退出的回归口径；新机制由下面两个专项用例覆盖。 */
    g_lineCfg.pivotTurnCounts = 0;
    g_lineCfg.searchConfirmMs = 0u;
    g_lineCfg.pivotForwardLeft = 0;
    g_lineCfg.pivotForwardRight = 0;

    test_classify_and_error();
    test_observe_debounce();
    test_control_follow_and_lost();
    test_motion();
    test_mission_happy_path_route1();
    test_mission_route2_straight_and_faults();
    test_mission_tunnel_wait_timeout();
    test_mission_green_age_window();
    test_mission_corner_pivot_timing_and_guard();
    test_corner_rearm_stability();
    test_mission_start_advance();
    test_3ch_classify_and_error();
    test_debug_modes();
    test_debug_start_advance();
    test_search_reacquire_stability();
    test_encoder_pivot_target();
    test_pivot_line_center_stop();
    test_pivot_forward_bias();

    printf("%s: %d checks, %d failed\n", g_fail ? "FAILED" : "PASS", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
