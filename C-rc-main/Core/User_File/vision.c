/* ============================================================
 * vision.c —— 视觉串口接收与解析
 *
 * 数据流：
 *   USART2 中断 → HAL_UART_RxCpltCallback → vision_push_byte()
 *                                              ↓ 环形缓冲
 *   主循环 → vision_poll() → 取出字节 → 状态机解帧 → CRC 校验
 *                                              ↓
 *                                       锁存路线 / 更新灯色
 *
 * 全模块只有这几个函数对外，其余都是 static，外部改不了内部状态。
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
#define VISION_TIMEOUT_MS   200u    /* 超过这么久没帧 = 掉线 */

/* ------------------------ 环形缓冲 ------------------------ */
static uint8_t           s_ring[RX_RING_SIZE];
static volatile uint16_t s_head;    /* 写指针：只有中断会改 */
static volatile uint16_t s_tail;    /* 读指针：只有主循环会改 */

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

/* ------------------------ 解析结果 ------------------------ */
static uint8_t  s_route;        /* 锁存后的路线 */
static uint8_t  s_light;        /* 当前灯色 */
static uint8_t  s_online;       /* 是否在线 */
static uint32_t s_last_ms;      /* 最近一次有效帧的时刻 */

/* ============================================================
 * 内部函数
 * ============================================================ */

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

/* 收满 6 字节：校验 + 更新结果 */
static void vision_on_frame(void)
{
    uint8_t id;
    uint8_t light;

    if (crc8(&s_frame[2], 3u) != s_frame[5])   /* 校验 LEN/ID/LIGHT */
    {
        return;                                /* 坏帧直接丢 */
    }

    id    = s_frame[3];
    light = s_frame[4];

    if ((id > 3u) || (light > 3u))             /* 值域保护 */
    {
        return;
    }

    s_last_ms = HAL_GetTick();                 /* 刷新在线时刻 */
    s_online  = 1u;

    /* 规则一：路线读到非 0 就锁死，之后不再改 */
    if ((s_route == VISION_ID_NONE) && (id != VISION_ID_NONE))
    {
        s_route = id;
    }

    /* 规则二：只有号码牌不在画面时，灯色才可信 */
    if (id == VISION_ID_NONE)
    {
        s_light = light;
    }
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

static uint8_t  s_rx_byte;      /* USART2 单字节中断接收落点 */

void vision_init(void)
{
    s_head    = 0u;
    s_tail    = 0u;
    s_state   = ST_WAIT_AA;
    s_idx     = 0u;
    s_route   = VISION_ID_NONE;
    s_light   = VISION_LIGHT_NONE;
    s_online  = 0u;
    s_last_ms = 0u;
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
        vision_feed(b);
    }

    /* 掉线判断：无符号减法，HAL_GetTick() 回绕也不会误判 */
    if ((s_online != 0u) &&
        ((uint32_t)(HAL_GetTick() - s_last_ms) > VISION_TIMEOUT_MS))
    {
        s_online = 0u;
        s_light  = VISION_LIGHT_NONE;   /* 掉线：灯色清零，不许再走 */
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
