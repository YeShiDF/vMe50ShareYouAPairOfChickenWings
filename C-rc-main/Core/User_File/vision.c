/* ============================================================
 * vision.c —— 视觉串口接收、协议解析与规则滤波
 *
 * 数据流：
 *   USART2 中断 → vision_uart_rx_cplt() → vision_push_byte()
 *                                              ↓ 环形缓冲
 *   line 任务每 10ms → vision_poll() → 取字节 → 状态机解帧 → CRC 校验
 *                                        → 号码牌确认/更新
 *                                        → 灯色去抖/绿灯起始记录
 *                                        → 掉线判定
 *
 * 规则依据（萝卜杯规则手册 v1.0）：
 *   选路：号码牌随机显示 1~3；1=靠近建筑区，2=中间，3=靠近中轴线。
 *         比赛开始后号码牌才会切到本局数字，所以不能把上电后第一个数字永久锁死。
 *         这里连续 routeConfirmFrames 个有效帧都是同一个数字、并持续稳定
 *         routeSettleMs 后才报告；之后数字变化会重新确认并更新路线。
 *         新一局由 vision_new_round() 清空并丢弃旧缓冲，避免上一局号码复活。
 *   红绿灯：红→绿→黄循环，绿灯/红灯各 3~5s，绿灯后黄灯 2s（视觉端黄灯期发 0）。
 *         只有稳定 GREEN 才返回 GREEN；其他灯色/掉线/号码牌在画面(灯色不可信)
 *         立即视为不可通行；绿灯 age 由 mission 再按安全窗口判断能否发车。
 *
 * 全模块外部只通过 vision.h 的接口访问；调试直接看 g_visionCfg 和
 * g_lineDbg（line 任务把本模块 getter 的结果抄进去）。
 * ============================================================ */

#include "vision.h"
#include "stm32f1xx_hal.h"
#include "usart.h"

/* ------------------------ 常量 ------------------------ */
#define RX_RING_SIZE        128u    /* 环形缓冲大小（实际可用 127） */
#define FRAME_LEN           6u      /* 整帧字节数 */
#define FRAME_HEAD0         0xAAu   /* 帧头第 1 字节 */
#define FRAME_HEAD1         0x55u   /* 帧头第 2 字节 */
#define FRAME_LEN_FIELD     0x02u   /* LEN 字段固定值 */

/* ------------------------ 运行时可调配置 ------------------------ */
/* 当前调试配置：
 *   simEnable=1：真实视觉串口关闭（收到的字节一律丢弃），只用模拟帧；
 *   simId=1    ：模拟号码牌 1（fieldSide=+1 红方时岔道左转：1=靠近建筑区）；
 *   simLight=2 ：恒为绿灯（模拟模式下路线与灯色互相独立，不受"号码牌在画面
 *                时灯色不可信"限制，方便同时模拟选路+恒绿过隧道）。
 * 切回真实视觉时只改 simEnable=0（其余 simId/simLight 不再生效）。 */
vision_cfg_t g_visionCfg = {
    .simEnable          = 1u,   /* 1=模拟调试（忽略串口）；接真实视觉时改 0 */
    .simId              = 1u,   /* 模拟号码牌 1：红方 fieldSide=+1 时岔道走左边 */
    .simLight           = VISION_LIGHT_GREEN, /* 模拟灯色恒为绿灯 */

    .routeConfirmFrames = 3u,   /* 连续 3 个有效帧同号码牌才确认 */
    .routeMissFrames    = 1u,   /* 确认中允许漏 1 帧；连续 2 帧未识别则重新确认 */
    .routeSettleMs      = 500u, /* 确认后再稳定 500ms 才报告；给比赛开始的号码切换留窗口 */
    .greenOnFrames      = 3u,   /* 连续 3 个有效帧 GREEN 才确认绿灯 */
    .greenOffFrames     = 2u,   /* 稳定绿时连续 2 帧非绿才撤销，防单帧毛刺 */
    .frameTimeoutMs     = 200u, /* 200ms 没有效帧 = 掉线，高优先级停 */
};

/* ------------------------ 环形缓冲 ------------------------ */
static uint8_t           s_ring[RX_RING_SIZE];
static volatile uint16_t s_head;    /* 写指针：只有中断会改 */
static volatile uint16_t s_tail;    /* 读指针：只有主循环会改 */
static uint8_t           s_rx_byte; /* USART2 单字节中断接收落点 */

/* ------------------------ 解析状态 ------------------------ */
typedef enum
{
    ST_WAIT_AA = 0,     /* 等帧头第 1 字节 */
    ST_WAIT_55,         /* 等帧头第 2 字节 */
    ST_WAIT_LEN,        /* 等长度字节 */
    ST_DATA             /* 收 ID / LIGHT / CRC */
} vision_state_t;

static vision_state_t s_state;              /* 当前状态 */
static uint8_t        s_frame[FRAME_LEN];   /* 拼装中的帧 */
static uint8_t        s_idx;                /* 下一个字节写到 s_frame 的位置 */

/* ------------------------ 运行状态 ------------------------ */
/* 号码牌 / 路线 */
static uint8_t  s_route;            /* 当前确认路线 0/1/2/3（可随新号码更新） */
static uint8_t  s_route_cand;       /* 确认中的候选号码牌 */
static uint8_t  s_route_cand_frames;/* 候选已连续出现帧数 */
static uint8_t  s_route_miss;       /* 候选确认中连续缺帧数 */
static uint32_t s_route_cand_since_ms; /* 当前候选首帧时刻，算稳定时间用 */

/* 灯色滤波 */
static uint8_t  s_light;            /* 对外稳定灯色 */
static uint8_t  s_light_cand;       /* 非绿状态下累计中的候选灯色 */
static uint8_t  s_light_cand_frames;
static uint8_t  s_light_off_frames; /* 稳定 GREEN 时连续非绿帧数 */
static uint32_t s_green_start_ms;   /* 本轮绿灯首帧时刻（稳定 GREEN 时有效） */
static uint32_t s_light_cand_ms;    /* 首个候选 GREEN 帧的时刻 */

/* 最近有效帧与统计 */
static uint8_t  s_raw_id;
static uint8_t  s_raw_light;
static uint8_t  s_online;
static uint32_t s_last_ms;
static uint32_t s_frame_count;
static uint32_t s_bad_count;

/* ============================================================
 * 内部函数
 * ============================================================ */

static uint8_t at_least_one(uint8_t n)
{
    return (n == 0u) ? 1u : n;
}

/* 入队：中断里调用，满了就丢弃，绝不等待 */
static void ring_push(uint8_t b)
{
    uint16_t next = (uint16_t)((s_head + 1u) % RX_RING_SIZE);

    if (next == s_tail)         /* 缓冲满 */
    {
        return;                 /* 丢弃这个字节 */
    }

    s_ring[s_head] = b;         /* 写到写指针位置 */
    s_head = next;              /* 写指针前移 */
}

/* 出队：主循环里调用，成功取到返回 1 */
static int ring_pop(uint8_t *b)
{
    if (s_tail == s_head)       /* 空 */
    {
        return 0;
    }

    *b = s_ring[s_tail];        /* 读读指针位置 */
    s_tail = (uint16_t)((s_tail + 1u) % RX_RING_SIZE);
    return 1;
}

/* CRC8：poly 0x07 / init 0x00 / 不反射 / xorout 0 */
static uint8_t crc8(const uint8_t *d, uint8_t n)
{
    uint8_t c = 0u;
    uint8_t i;
    uint8_t j;

    for (i = 0u; i < n; i++)
    {
        c ^= d[i];                      /* 先异或进当前字节 */
        for (j = 0u; j < 8u; j++)
        {
            if ((c & 0x80u) != 0u)      /* 最高位是 1 */
            {
                c = (uint8_t)((c << 1) ^ 0x07u);
            }
            else
            {
                c = (uint8_t)(c << 1);
            }
        }
    }
    return c;
}

/* 清空号码牌候选（不动当前路线） */
static void route_candidate_clear(void)
{
    s_route_cand          = VISION_ID_NONE;
    s_route_cand_frames   = 0u;
    s_route_miss          = 0u;
    s_route_cand_since_ms = 0u;
}

/* 清空灯色滤波（不动当前路线与最后原始帧，供掉线时使用） */
static void light_filter_clear(void)
{
    s_light             = VISION_LIGHT_NONE;
    s_light_cand        = VISION_LIGHT_NONE;
    s_light_cand_frames = 0u;
    s_light_off_frames  = 0u;
    s_green_start_ms    = 0u;
    s_light_cand_ms     = 0u;
}

/* 号码牌逻辑：
 *  - 当前路线是“最近一次确认的数字”，不是上电后第一个数字的永久锁存；
 *    数字变化时重新按 routeConfirmFrames + routeSettleMs 确认后更新。
 *  - id=0 不清当前路线（号码牌暂时离开画面不应把路线抹掉）；
 *    但确认候选期间连续漏识别超过 routeMissFrames 会清候选。
 *  - 和当前路线相同的数字不参与“变更候选”，并把之前积累的其它候选作废。 */
static void route_update(uint8_t id)
{
    uint8_t need = at_least_one(g_visionCfg.routeConfirmFrames);
    uint32_t now = HAL_GetTick();

    if ((s_route != VISION_ID_NONE) && (id == s_route))
    {
        route_candidate_clear();        /* 回到当前路线：取消未完成的变更 */
        return;
    }

    if (id != VISION_ID_NONE)           /* id 已经过 1..3 值域检查 */
    {
        if (s_route_cand == id)
        {
            if (s_route_cand_frames < 255u)
            {
                s_route_cand_frames++;
            }
        }
        else
        {
            s_route_cand          = id; /* 换了数字：从头累计 */
            s_route_cand_frames   = 1u;
            s_route_cand_since_ms = now;
        }
        s_route_miss = 0u;

        if ((s_route_cand_frames >= need) &&
            ((g_visionCfg.routeSettleMs == 0u) ||
             ((uint32_t)(now - s_route_cand_since_ms) >=
              (uint32_t)g_visionCfg.routeSettleMs)))
        {
            s_route = id;               /* 确认/更新路线 */
            route_candidate_clear();    /* 调试显示干净：route 非 0、cand 归 0 */
        }
    }
    else if (s_route_cand != VISION_ID_NONE)
    {
        /* 候选期间的 id=0 帧：允许短暂漏识别，连续超过 routeMissFrames 才重置 */
        if (s_route_miss < 255u)
        {
            s_route_miss++;
        }
        if (s_route_miss > g_visionCfg.routeMissFrames)
        {
            route_candidate_clear();
        }
    }
}

/* 灯色逻辑：
 *  - 稳定 GREEN：必须连续 greenOffFrames 个非绿有效帧才撤销（防单帧丢识别/毛刺）；
 *    撤销时立即输出新的非绿灯色，green age 清零。
 *  - 非 GREEN：非绿灯色立即反映（RED/黄/未知绝不停留在旧绿）；
 *    要返回 GREEN，必须连续 greenOnFrames 个有效帧都是 GREEN；
 *    green_start 记首个 GREEN 候选帧的时刻（比确认时刻更早，age 偏保守）。 */
static void light_update(uint8_t raw)
{
    uint8_t on_need  = at_least_one(g_visionCfg.greenOnFrames);
    uint8_t off_need = at_least_one(g_visionCfg.greenOffFrames);
    uint32_t now = HAL_GetTick();

    if (s_light == VISION_LIGHT_GREEN)
    {
        if (raw == VISION_LIGHT_GREEN)
        {
            s_light_off_frames = 0u;
            return;
        }

        if (s_light_off_frames < 255u)
        {
            s_light_off_frames++;
        }
        if (s_light_off_frames >= off_need)
        {
            s_light              = raw; /* raw 非绿：红/黄/未知 */
            s_light_off_frames   = 0u;
            s_green_start_ms     = 0u;
            s_light_cand         = raw;
            s_light_cand_frames  = 0u;
        }
        return;
    }

    /* 当前稳定状态不是 GREEN */
    if (raw == VISION_LIGHT_GREEN)
    {
        if (s_light_cand == VISION_LIGHT_GREEN)
        {
            if (s_light_cand_frames < 255u)
            {
                s_light_cand_frames++;
            }
        }
        else
        {
            s_light_cand        = VISION_LIGHT_GREEN;
            s_light_cand_frames = 1u;
            s_light_cand_ms     = now;  /* 首个 GREEN 帧时刻 */
        }

        if (s_light_cand_frames >= on_need)
        {
            s_light            = VISION_LIGHT_GREEN;
            s_green_start_ms   = s_light_cand_ms;
            s_light_off_frames = 0u;
        }
    }
    else
    {
        s_light             = raw;      /* 非绿立即生效，不保持旧值 */
        s_light_cand        = raw;
        s_light_cand_frames = 0u;
        s_green_start_ms    = 0u;
    }
}

/* 一帧通过 CRC 和值域检查后的统一处理（真实串口帧与模拟帧共用）。
 * light_trusted 由调用方决定：
 *   真实帧 = 0：按协议"号码牌在画面(ID!=0)时灯色不可信"，强制视为未知；
 *   模拟帧 = 1：模拟的 simId 与 simLight 互相独立，可同时模拟选路+恒绿。 */
static void vision_apply_payload(uint8_t id, uint8_t light, uint8_t light_trusted)
{
    uint8_t trusted_light;

    if ((id > 3u) || (light > 3u))      /* 值域保护：扩展帧/坏值丢弃 */
    {
        s_bad_count++;
        return;
    }

    s_last_ms = HAL_GetTick();
    s_online  = 1u;
    s_frame_count++;

    s_raw_id = id;

    if (light_trusted != 0u)
    {
        trusted_light = light;
    }
    else
    {
        /* 规则二：号码牌在画面时（ID!=0）灯色不可信，按未知即不可通行处理，
         * 不能沿用上一帧的 GREEN 让 mission 误以为还能走。 */
        trusted_light = (id == VISION_ID_NONE) ? light : VISION_LIGHT_NONE;
    }
    s_raw_light = trusted_light;

    route_update(id);
    light_update(trusted_light);
}

/* 收满 6 字节：CRC 校验后交给统一处理 */
static void vision_on_frame(void)
{
    if (crc8(&s_frame[2], 3u) != s_frame[5])   /* 校验 LEN/ID/LIGHT */
    {
        s_bad_count++;                         /* 坏帧直接丢，不刷新在线时刻 */
        return;
    }

    vision_apply_payload(s_frame[3], s_frame[4], 0u);
}

/* 喂 1 个字节给状态机 */
static void vision_feed(uint8_t b)
{
    switch (s_state)
    {
    case ST_WAIT_AA:
        if (b == FRAME_HEAD0)
        {
            s_frame[0] = b;
            s_idx      = 1u;
            s_state    = ST_WAIT_55;
        }
        break;

    case ST_WAIT_55:
        if (b == FRAME_HEAD1)
        {
            s_frame[s_idx++] = b;
            s_state          = ST_WAIT_LEN;
        }
        else if (b == FRAME_HEAD0)
        {
            s_idx = 1u;                 /* 又来一个 AA，就地重新对齐 */
        }
        else
        {
            s_state = ST_WAIT_AA;
        }
        break;

    case ST_WAIT_LEN:
        if (b == FRAME_LEN_FIELD)
        {
            s_frame[s_idx++] = b;
            s_state          = ST_DATA;
        }
        else if (b == FRAME_HEAD0)
        {
            s_frame[0] = FRAME_HEAD0;   /* 新帧可能已经开始 */
            s_idx      = 1u;
            s_state    = ST_WAIT_55;
        }
        else
        {
            s_state = ST_WAIT_AA;
        }
        break;

    case ST_DATA:
        s_frame[s_idx++] = b;
        if (s_idx >= FRAME_LEN)
        {
            vision_on_frame();
            s_state = ST_WAIT_AA;
        }
        break;

    default:
        s_state = ST_WAIT_AA;
        break;
    }
}

/* ============================================================
 * 对外接口
 * ============================================================ */

void vision_init(void)
{
    s_head              = 0u;
    s_tail              = 0u;
    s_state             = ST_WAIT_AA;
    s_idx               = 0u;
    s_route               = VISION_ID_NONE;
    s_route_cand          = VISION_ID_NONE;
    s_route_cand_frames   = 0u;
    s_route_miss          = 0u;
    s_route_cand_since_ms = 0u;
    light_filter_clear();
    s_raw_id            = VISION_ID_NONE;
    s_raw_light         = VISION_LIGHT_NONE;
    s_online            = 0u;
    s_last_ms           = 0u;
    s_frame_count       = 0u;
    s_bad_count         = 0u;
}

void vision_start(void)
{
    vision_init();

    /* 视觉模块按协议走 USART2（PA2/PA3，115200 8N1）。
     * 中断优先级必须 >= 5（configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY）。 */
    HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
}

void vision_new_round(void)
{
    route_candidate_clear();
    s_route = VISION_ID_NONE;       /* 新一局重新识别号码牌，上一局路线不残留 */

    /* 丢掉切 AUTO 前已经排队但还没解析的旧串口字节，以及解析到一半的旧帧。
     * 只清路线不清缓冲的话，vision_poll() 下一拍会把准备阶段/上一局的号码牌
     * 帧继续喂给状态机，3 帧后旧路线又会“复活”。 */
    s_tail  = s_head;
    s_state = ST_WAIT_AA;
    s_idx   = 0u;

    light_filter_clear();           /* 重新确认绿灯，不能沿用上一局绿灯状态 */
    s_online  = 0u;                 /* 等新一局第一帧到达 */
    s_raw_id  = VISION_ID_NONE;
    s_raw_light = VISION_LIGHT_NONE;
}

void vision_uart_rx_cplt(void)
{
    vision_push_byte(s_rx_byte);
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
}

void vision_uart_error(void)
{
    /* ORE/FE 等错误后 HAL 会把接收停掉，这里必须重新挂，否则永久收不到 */
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
}

void vision_push_byte(uint8_t b)
{
    ring_push(b);
}

void vision_poll(void)//循环调用
{
    uint8_t b;

    while (ring_pop(&b) != 0)       /* 把缓冲里的字节全部处理掉 */
    {
        if (g_visionCfg.simEnable == 0u)
        {
            vision_feed(b);
        }
        /* simEnable=1 时丢弃真实串口字节，避免模拟结束后旧数据突然参与解析 */
    }

    if (g_visionCfg.simEnable != 0u)
    {
        /* 每个 10ms poll 当一帧模拟数据；值域检查与真实帧一致，
         * 但 simId/simLight 互相独立（见 vision_apply_payload 注释）。 */
        vision_apply_payload(g_visionCfg.simId, g_visionCfg.simLight, 1u);
    }

    /* 掉线判断（无符号减法，HAL_GetTick() 回绕也不会误判）：
     * 掉线立即不可通行，清灯色滤波；已确认的号码牌路线是历史信息，保留。 */
    if ((s_online != 0u) &&
        ((uint32_t)(HAL_GetTick() - s_last_ms) > (uint32_t)g_visionCfg.frameTimeoutMs))
    {
        s_online = 0u;
        route_candidate_clear();
        light_filter_clear();
    }
}

uint8_t vision_route(void)
{
    return s_route;
}

uint8_t vision_light(void)
{
    return s_light;
}

uint8_t vision_online(void)
{
    return s_online;
}

uint8_t vision_raw_id(void)
{
    return s_raw_id;
}

uint8_t vision_raw_light(void)
{
    return s_raw_light;
}

uint8_t vision_route_cand(void)
{
    return s_route_cand;
}

uint8_t vision_route_cand_frames(void)
{
    return s_route_cand_frames;
}

uint32_t vision_green_age_ms(void)
{
    if (s_light != VISION_LIGHT_GREEN)
    {
        return 0u;
    }
    if (g_visionCfg.simEnable != 0u)
    {
        /* 模拟"恒为绿灯"没有红/黄循环，若按真实首帧计时，1.2s 后就会因
         * tunnelGreenMaxAgeMs 超龄永远不发车。模拟模式统一按"刚变绿"处理，
         * 只用于把整条流程跑通；真实视觉帧仍严格从首个 GREEN 帧计时。 */
        return 0u;
    }
    return (uint32_t)(HAL_GetTick() - s_green_start_ms);
}

uint32_t vision_frames(void)
{
    return s_frame_count;
}

uint32_t vision_bad_frames(void)
{
    return s_bad_count;
}
