/* ============================================================================
 * vision_host_test.c —— 主机侧验证 vision.c 的号码牌/红绿灯规则逻辑
 * 编译（在 C-rc-main 目录）：
 *   gcc -std=c11 -Wall -Wextra -Werror -I tests/stubs -I Core/User_File \
 *       tests/vision_host_test.c Core/User_File/vision.c -o tests/vision_host_test.exe
 * 不依赖 HAL / 串口硬件：HAL_GetTick 等由本文件桩实现。
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>

#include "vision.h"
#include "stm32f1xx_hal.h"

static int g_checks = 0;
static int g_fail = 0;

#define CHECK_EQ(a, b) do {                                                    \
        long _va = (long)(a);                                                  \
        long _vb = (long)(b);                                                  \
        g_checks++;                                                            \
        if (_va != _vb) {                                                      \
            g_fail++;                                                          \
            printf("FAIL %s:%d: %s = %ld, expected %ld\n",                     \
                   __FILE__, __LINE__, #a, _va, _vb);                          \
        }                                                                      \
    } while (0)

/* ---------------- HAL / USART 桩 ---------------- */
static uint32_t g_now = 1000u;
UART_HandleTypeDef huart2;

uint32_t HAL_GetTick(void) { return g_now; }
void HAL_NVIC_SetPriority(int irqn, uint32_t priority, uint32_t subpriority)
{
    (void)irqn; (void)priority; (void)subpriority;
}
void HAL_NVIC_EnableIRQ(int irqn) { (void)irqn; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t size)
{
    (void)huart; (void)pData; (void)size;
    return 0;
}

/* ---------------- 测试辅助 ---------------- */
static uint8_t crc8(const uint8_t *d, uint8_t n)
{
    uint8_t c = 0u;
    for (uint8_t i = 0u; i < n; i++) {
        c ^= d[i];
        for (uint8_t j = 0u; j < 8u; j++) {
            if ((c & 0x80u) != 0u) {
                c = (uint8_t)((c << 1) ^ 0x07u);
            } else {
                c = (uint8_t)(c << 1);
            }
        }
    }
    return c;
}

static void reset_all(void)
{
    g_visionCfg.simEnable = 0u;
    g_visionCfg.simId = 0u;
    g_visionCfg.simLight = 0u;
    g_visionCfg.routeConfirmFrames = 3u;
    g_visionCfg.routeMissFrames = 1u;
    g_visionCfg.routeSettleMs = 500u;
    g_visionCfg.greenOnFrames = 3u;
    g_visionCfg.greenOffFrames = 2u;
    g_visionCfg.frameTimeoutMs = 200u;
    g_now = 1000u;
    vision_init();
}

/* 把一帧合法的 6 字节协议帧放进接收缓冲，但先不解析（模拟中断已经收完、主循环还没 poll） */
static void queue_frame(uint8_t id, uint8_t light)
{
    uint8_t payload[3] = { 0x02u, id, light };
    uint8_t crc = crc8(payload, 3u);

    vision_push_byte(0xAAu);
    vision_push_byte(0x55u);
    vision_push_byte(0x02u);
    vision_push_byte(id);
    vision_push_byte(light);
    vision_push_byte(crc);
}

/* 送一帧合法的 6 字节协议帧；时间按 10ms 帧周期推进 */
static void send_frame(uint8_t id, uint8_t light)
{
    queue_frame(id, light);
    vision_poll();
    g_now += 10u;
}

static void test_frame_parse_and_offline(void)
{
    reset_all();
    CHECK_EQ(vision_online(), 0u);
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_light(), 0u);
    CHECK_EQ(vision_frames(), 0u);
    CHECK_EQ(vision_bad_frames(), 0u);

    /* 坏 CRC：不计有效帧、不置在线、不锁路线/灯色 */
    vision_push_byte(0xAAu);
    vision_push_byte(0x55u);
    vision_push_byte(0x02u);
    vision_push_byte(0x01u);
    vision_push_byte(0x01u);
    vision_push_byte(0x00u);
    vision_poll();
    g_now += 10u;
    CHECK_EQ(vision_online(), 0u);
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_light(), 0u);
    CHECK_EQ(vision_frames(), 0u);
    CHECK_EQ(vision_bad_frames(), 1u);

    /* 有效帧：红灯立即反映 */
    send_frame(0u, VISION_LIGHT_RED);
    CHECK_EQ(vision_online(), 1u);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    CHECK_EQ(vision_frames(), 1u);
    CHECK_EQ(vision_raw_id(), 0u);
    CHECK_EQ(vision_raw_light(), VISION_LIGHT_RED);

    /* 超时无帧：立即不可通行（灯色变未知），在线=0；最后原始帧保留供排查 */
    g_now += (uint32_t)g_visionCfg.frameTimeoutMs + 1u;
    vision_poll();
    CHECK_EQ(vision_online(), 0u);
    CHECK_EQ(vision_light(), VISION_LIGHT_NONE);
    CHECK_EQ(vision_green_age_ms(), 0u);
    CHECK_EQ(vision_raw_light(), VISION_LIGHT_RED);

    /* 恢复后重新在线 */
    send_frame(0u, VISION_LIGHT_RED);
    CHECK_EQ(vision_online(), 1u);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
}

static void test_route_confirm_and_refresh(void)
{
    reset_all();
    g_visionCfg.routeSettleMs = 0u;   /* 本组只测帧数确认/漏帧/换数字；稳定窗口另测 */

    /* 连续 2 帧不足确认（默认 3 帧） */
    send_frame(1u, 0u);
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand(), 1u);
    CHECK_EQ(vision_route_cand_frames(), 1u);

    send_frame(1u, 0u);
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand_frames(), 2u);

    /* 确认中允许漏 1 帧 id=0（routeMissFrames=1），不重置 */
    send_frame(0u, 0u);
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand(), 1u);
    CHECK_EQ(vision_route_cand_frames(), 2u);

    /* 第 3 个 id=1 帧 -> 确认路线 1 */
    send_frame(1u, 0u);
    CHECK_EQ(vision_route(), 1u);
    CHECK_EQ(vision_route_cand(), 0u);
    CHECK_EQ(vision_route_cand_frames(), 0u);
    CHECK_EQ(vision_raw_id(), 1u);

    /* 路线不是永久锁死：画面变成 2 后重新确认，确认完成才更新，期间仍保持 1 */
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 1u);
    CHECK_EQ(vision_route_cand(), 2u);
    CHECK_EQ(vision_route_cand_frames(), 1u);
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 1u);
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 2u);
    CHECK_EQ(vision_route_cand(), 0u);

    /* 当前路线数字回来时，未完成的“改路线”候选作废 */
    send_frame(3u, 0u);
    CHECK_EQ(vision_route_cand(), 3u);
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 2u);
    CHECK_EQ(vision_route_cand(), 0u);

    /* 新一局：清空路线与在线，等新号码牌重新确认 */
    vision_new_round();
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_online(), 0u);
    CHECK_EQ(vision_light(), 0u);

    /* 连续 2 帧 id=0 会让确认中的候选作废，必须重新数 3 帧 */
    send_frame(2u, 0u);
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand_frames(), 2u);

    send_frame(0u, 0u);            /* miss = 1，仍保留 */
    send_frame(0u, 0u);            /* miss = 2 > 允许值 -> 清候选 */
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand(), 0u);
    CHECK_EQ(vision_route_cand_frames(), 0u);

    send_frame(2u, 0u);
    CHECK_EQ(vision_route_cand_frames(), 1u);
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 0u);
    send_frame(3u, 0u);            /* 中途换了数字：从 3 重新计 */
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand(), 3u);
    CHECK_EQ(vision_route_cand_frames(), 1u);
    send_frame(3u, 0u);
    send_frame(3u, 0u);
    CHECK_EQ(vision_route(), 3u);
}

/* 比赛开始的场景：进入 AUTO 后先看到上一局的数字 1，随后号码牌切成新数字 2。
 * routeSettleMs 未到前不能把 1 报告出去；2 稳定够久后路线必须是 2。 */
static void test_route_settle_hides_stale_number(void)
{
    reset_all();
    CHECK_EQ(g_visionCfg.routeSettleMs, 500u);

    vision_new_round();

    /* 旧数字 1 持续 200ms（20 帧），不到 500ms 稳定窗口 */
    for (int i = 0; i < 20; i++) {
        send_frame(1u, 0u);
        CHECK_EQ(vision_route(), 0u);
    }

    /* 新数字 2 刚出现 3 帧，还不能报告 */
    send_frame(2u, 0u);
    send_frame(2u, 0u);
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand(), 2u);

    /* 继续稳定 2，够 500ms 后路线更新为 2（旧数字 1 从未被报告） */
    for (int i = 0; i < 60; i++) {
        send_frame(2u, 0u);
        if (vision_route() != 0u) {
            break;
        }
    }
    CHECK_EQ(vision_route(), 2u);

    /* 运行中号码牌再变化：也要经过确认+稳定窗口，不能一帧就翻转 */
    send_frame(3u, 0u);
    CHECK_EQ(vision_route(), 2u);
    for (int i = 0; i < 60; i++) {
        send_frame(3u, 0u);
        if (vision_route() == 3u) {
            break;
        }
    }
    CHECK_EQ(vision_route(), 3u);
}

/* 新一局必须丢掉旧串口缓冲和半帧；否则旧号码牌会在切 AUTO 后被旧字节重新确认。 */
static void test_new_round_discards_stale_frames(void)
{
    reset_all();
    g_visionCfg.routeSettleMs = 0u;

    for (int i = 0; i < 3; i++) {
        send_frame(1u, 0u);
    }
    CHECK_EQ(vision_route(), 1u);

    /* 模拟中断已经收下 3 帧旧号码牌 + 1 个半帧，但主循环还没 poll */
    queue_frame(1u, 0u);
    queue_frame(1u, 0u);
    queue_frame(1u, 0u);
    vision_push_byte(0xAAu);
    vision_push_byte(0x55u);
    vision_push_byte(0x02u);
    vision_push_byte(1u);

    uint32_t frames_before = vision_frames();
    vision_new_round();
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_online(), 0u);
    CHECK_EQ(vision_light(), 0u);
    CHECK_EQ(vision_route_cand(), 0u);

    vision_poll();                  /* 缓冲/半帧应被丢弃，不应解析出旧帧 */
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_route_cand(), 0u);
    CHECK_EQ(vision_frames(), frames_before);

    /* 本局新数字 2 正常确认，且没有旧数字 1 的痕迹 */
    send_frame(2u, 0u);
    send_frame(2u, 0u);
    send_frame(2u, 0u);
    CHECK_EQ(vision_route(), 2u);
    CHECK_EQ(vision_raw_id(), 2u);
}

static void test_light_filter_and_green_age(void)
{
    reset_all();

    /* 红灯立即生效，绿灯必须连续 3 个有效帧确认 */
    send_frame(0u, VISION_LIGHT_RED);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);

    send_frame(0u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    send_frame(0u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    send_frame(0u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);

    /* 首帧 GREEN 在 g_now=1010 处理；三次 send 后 g_now=1040 */
    CHECK_EQ(vision_green_age_ms(), 30u);
    g_now += 70u;
    CHECK_EQ(vision_green_age_ms(), 100u);

    /* 稳定绿灯时单帧非绿（毛刺/丢识别）不撤绿 */
    send_frame(0u, VISION_LIGHT_NONE);       /* 在 g_now=1110 处理，之后 g_now=1120 */
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);
    CHECK_EQ(vision_green_age_ms(), 110u);   /* 1120 - 首帧 GREEN(1010) */

    /* 再来一帧 GREEN 清零非绿计数，仍保持同一轮绿灯起点 */
    send_frame(0u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);

    /* 连续 2 帧非绿才撤销绿灯，并清零 age（黄灯期/红灯都算非绿） */
    send_frame(0u, VISION_LIGHT_NONE);
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);
    send_frame(0u, VISION_LIGHT_NONE);
    CHECK_EQ(vision_light(), VISION_LIGHT_NONE);
    CHECK_EQ(vision_green_age_ms(), 0u);

    /* 非绿状态下，单帧 GREEN 不会变成稳定绿灯；中途 RED 立即覆盖 */
    send_frame(0u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_NONE);
    send_frame(0u, VISION_LIGHT_RED);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    send_frame(0u, VISION_LIGHT_GREEN);
    send_frame(0u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    send_frame(0u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);
}

static void test_id_blocks_light_and_resets_stable_green(void)
{
    reset_all();
    g_visionCfg.routeSettleMs = 0u;   /* 本组只测号码牌遮挡灯色；稳定窗口另测 */

    /* 先拿到稳定绿灯 */
    for (int i = 0; i < 3; i++) {
        send_frame(0u, VISION_LIGHT_GREEN);
    }
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);

    /* 号码牌进入画面（ID!=0）：灯色不可信，按协议视为未知；
     * 连续 greenOffFrames(2) 帧后撤掉稳定绿灯；单帧不撤。 */
    send_frame(1u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);   /* 第 1 帧：防毛刺 */
    CHECK_EQ(vision_raw_light(), VISION_LIGHT_NONE);/* 已按不可信记录 */
    send_frame(1u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_light(), VISION_LIGHT_NONE);
    CHECK_EQ(vision_green_age_ms(), 0u);
    CHECK_EQ(vision_route(), 0u);                    /* 才 2 帧，路线未锁 */

    send_frame(1u, VISION_LIGHT_GREEN);
    CHECK_EQ(vision_route(), 1u);                    /* 第 3 帧锁路线 */
    CHECK_EQ(vision_light(), VISION_LIGHT_NONE);     /* 号码牌还在，灯不可信 */

    /* 掉线也会清掉稳定绿灯和未确认候选 */
    reset_all();
    for (int i = 0; i < 3; i++) {
        send_frame(0u, VISION_LIGHT_GREEN);
    }
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);
    g_now += (uint32_t)g_visionCfg.frameTimeoutMs + 1u;
    vision_poll();
    CHECK_EQ(vision_online(), 0u);
    CHECK_EQ(vision_light(), VISION_LIGHT_NONE);
}

static void test_invalid_value_and_sim_mode(void)
{
    reset_all();
    g_visionCfg.routeSettleMs = 0u;   /* 本组只测值域/模拟开关；稳定窗口另测 */

    /* 值域非法帧（light=4）丢弃并计坏帧，不刷新在线 */
    send_frame(0u, VISION_LIGHT_RED);
    uint32_t frames_before = vision_frames();
    uint32_t bad_before = vision_bad_frames();
    send_frame(0u, 4u);
    CHECK_EQ(vision_frames(), frames_before);
    CHECK_EQ(vision_bad_frames(), bad_before + 1u);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);

    /* 模拟调试开关：不用串口，每个 poll 生成一帧 */
    reset_all();
    g_visionCfg.routeSettleMs = 0u;
    g_visionCfg.simEnable = 1u;
    g_visionCfg.simId = 0u;
    g_visionCfg.simLight = VISION_LIGHT_RED;
    for (int i = 0; i < 3; i++) {
        vision_poll();
        g_now += 10u;
    }
    CHECK_EQ(vision_online(), 1u);
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    CHECK_EQ(vision_frames(), 3u);

    g_visionCfg.simLight = VISION_LIGHT_GREEN;
    vision_poll(); g_now += 10u;
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    vision_poll(); g_now += 10u;
    CHECK_EQ(vision_light(), VISION_LIGHT_RED);
    vision_poll(); g_now += 10u;
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);
    /* 模拟恒绿没有红/黄循环：green age 固定按 0（刚变绿）处理，
     * 否则 FULL 流程会被 tunnelGreenMaxAgeMs 卡住永远不发车 */
    CHECK_EQ(vision_green_age_ms(), 0u);

    /* 模拟号码牌与模拟灯色互相独立：simId 变化不会撤掉 simLight 的绿灯 */
    g_visionCfg.simId = 1u;
    g_visionCfg.simLight = VISION_LIGHT_GREEN;
    vision_poll(); g_now += 10u;
    vision_poll(); g_now += 10u;
    CHECK_EQ(vision_route(), 0u);
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);
    vision_poll(); g_now += 10u;
    CHECK_EQ(vision_route(), 1u);
    CHECK_EQ(vision_light(), VISION_LIGHT_GREEN);

    /* 关闭模拟后不再生成帧；超过超时即掉线 */
    g_visionCfg.simEnable = 0u;
    g_now += (uint32_t)g_visionCfg.frameTimeoutMs + 1u;
    vision_poll();
    CHECK_EQ(vision_online(), 0u);
    CHECK_EQ(vision_route(), 1u);                    /* 已确认路线是历史信息，保留 */
}

int main(void)
{
    test_frame_parse_and_offline();
    test_route_confirm_and_refresh();
    test_route_settle_hides_stale_number();
    test_new_round_discards_stale_frames();
    test_light_filter_and_green_age();
    test_id_blocks_light_and_resets_stable_green();
    test_invalid_value_and_sim_mode();

    printf("%s: %d checks, %d failed\n", g_fail ? "FAILED" : "PASS", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
