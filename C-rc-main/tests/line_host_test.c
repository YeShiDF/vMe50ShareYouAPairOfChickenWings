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
    in.route = s->route;
    in.light = s->light;
    in.visionOnline = s->online;
    in.visionGreenAgeMs = s->greenAgeMs;
    in.motion = s->motion;

    line_intent_t it;
    lineMissionStep(&s->m, &in, &it);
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

    /* 还在 Cross/Branch 时继续转，看到中线才交还巡线 */
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    s.obs = obsOf(Branch_L, 4);
    it = simTick(&s);
    CHECK_EQ(s.m.state, LINE_STATE_CORNER_PIVOT);
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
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

    s.obs = obsOf(Guide, -1);
    it = simTick(&s);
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
    s2.obs = obsOf(Center, 0);
    (void)simTick(&s2);                     /* TO_TUNNEL */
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
    s2.obs = obsOf(Center, 0);
    (void)simTick(&s2);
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

    /* 路线中原地转找不到中线 -> FAULT，不会继续巡线 */
    simInit(&s);
    s.route = 1;
    (void)simTick(&s);
    s.obs = obsOf(Cross, 0);
    (void)simTick(&s);
    (void)simTick(&s);              /* CORNER_PIVOT, dir=+1 */
    s.obs = obsOf(Branch_L, 4);
    for (int i = 0; i < 250; i++) {
        it = simTick(&s);
        if (s.m.state == LINE_STATE_FAULT) break;
    }
    CHECK_EQ(s.m.state, LINE_STATE_FAULT);
    CHECK_EQ(s.m.faultCode, LINE_FAULT_PIVOT_TIMEOUT);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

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
    s.obs = obsOf(Center, 0);
    it = simTick(&s);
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

static line_intent_t debugTick(line_debug_t *d, line_obs_t *obs, uint32_t *now,
                               uint8_t route, uint8_t light, uint8_t online,
                               line_motion_state_t motion)
{
    *now += 10u;
    line_inputs_t in;
    in.nowMs = *now;
    in.obs = obs;
    in.travel = 0;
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

    /* CORNER：Branch_L -> 原地左转，看到中线交还巡线；Branch_R 对称 */
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Branch_L, 4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);
    CHECK_EQ(d.cornerPivot, 1u);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    CHECK_EQ(d.cornerPivot, 0u);
    obs = obsOf(Branch_R, -4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, -1);

    /* 运行中改 debugMode 不需要重进 AUTO；下一步从新模式重来 */
    g_lineCfg.debugMode = LINE_DBG_FOLLOW;
    obs = obsOf(Center, 0);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_FOLLOW);
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    obs = obsOf(Branch_L, 4);
    it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    CHECK_EQ(it.kind, LINE_INTENT_PIVOT);
    CHECK_EQ(it.dir, 1);

    /* CORNER 转弯超时 -> debugStopped + PIVOT_TIMEOUT */
    g_lineCfg.debugMode = LINE_DBG_CORNER;
    lineDebugReset(&d);
    now = 0;
    obs = obsOf(Branch_L, 4);
    (void)debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
    for (int i = 0; i < 250; i++) {
        it = debugTick(&d, &obs, &now, 0, VISION_LIGHT_NONE, 0, LINE_MOTION_IDLE);
        if (d.stopped != 0u) break;
    }
    CHECK_EQ(d.stopped, 1u);
    CHECK_EQ(d.faultCode, LINE_FAULT_PIVOT_TIMEOUT);
    CHECK_EQ(it.kind, LINE_INTENT_HOLD);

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
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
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
    s.obs = obsOf(Center, 0);
    (void)simTick(&s);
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

int main(void)
{
    test_classify_and_error();
    test_observe_debounce();
    test_control_follow_and_lost();
    test_motion();
    test_mission_happy_path_route1();
    test_mission_route2_straight_and_faults();
    test_mission_tunnel_wait_timeout();
    test_mission_green_age_window();
    test_mission_start_advance();
    test_3ch_classify_and_error();
    test_debug_modes();
    test_debug_start_advance();

    printf("%s: %d checks, %d failed\n", g_fail ? "FAILED" : "PASS", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
