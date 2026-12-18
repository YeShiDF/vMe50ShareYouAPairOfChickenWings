/* vision.c —— 视觉串口：收字节 + 解协议（USART2：PA2=TX, PA3=RX, 115200 8N1）
   主循环只调 vision_poll()，结果用 vision_route / vision_light / vision_online 取。 */

#include "vision.h"
#include "stm32f1xx_hal.h"

#define RING_SIZE   128u
#define FRAME_LEN   6u
#define TIMEOUT_MS  200u

static uint8_t           s_ring[RING_SIZE];
static volatile uint16_t s_head, s_tail;   /* 中断写 head，主循环写 tail */
static uint8_t           s_frame[FRAME_LEN];
static uint8_t           s_idx, s_state;   /* s_state: 0=AA 1=55 2=LEN 3=DATA */
static uint8_t           s_route, s_light, s_online;
static uint32_t          s_last_ms;
static volatile uint32_t s_bytes;
static uint32_t          s_frames, s_errors;
static uint8_t           s_raw[16];        /* 最近 16 个原始字节，调试用 */
static volatile uint32_t s_raw_cnt;

static void ring_push(uint8_t b)
{
    uint16_t next = (uint16_t)((s_head + 1u) % RING_SIZE);
    if (next == s_tail) return;            /* 满了就丢，中断里不能等 */
    s_ring[s_head] = b;
    s_head = next;
}

static int ring_pop(uint8_t *b)
{
    if (s_tail == s_head) return 0;        /* 空 */
    *b = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1u) % RING_SIZE);
    return 1;
}

static uint8_t crc8(const uint8_t *d, uint8_t n)
{
    uint8_t c = 0u, i, j;
    for (i = 0u; i < n; i++) {
        c ^= d[i];
        for (j = 0u; j < 8u; j++)
            c = (c & 0x80u) ? (uint8_t)((c << 1) ^ 0x07u) : (uint8_t)(c << 1);
    }
    return c;
}

static void on_frame(void)
{
    uint8_t id = s_frame[3], light = s_frame[4];
    if (crc8(&s_frame[2], 3u) != s_frame[5]) { s_errors++; return; }  /* 坏帧 */
    if (id > 3u || light > 3u) return;                                /* 值域 */
    s_last_ms = HAL_GetTick();
    s_online = 1u;
    s_frames++;
    if (s_route == 0u && id != 0u) s_route = id;  /* 路线只锁一次 */
    if (id == 0u) s_light = light;                /* 不读牌时才更新灯色 */
}

static void feed(uint8_t b)
{
    switch (s_state) {
    case 0:                                    /* 等 0xAA */
        if (b == 0xAAu) { s_frame[0] = b; s_idx = 1u; s_state = 1u; }
        break;
    case 1:                                    /* 等 0x55 */
        if (b == 0x55u) { s_frame[s_idx++] = b; s_state = 2u; }
        else if (b == 0xAAu) s_idx = 1u;       /* 又一个 AA：就地重对齐 */
        else s_state = 0u;
        break;
    case 2:                                    /* 等 LEN=0x02 */
        if (b == 0x02u) { s_frame[s_idx++] = b; s_state = 3u; }
        else if (b == 0xAAu) { s_frame[0] = 0xAAu; s_idx = 1u; s_state = 1u; }
        else s_state = 0u;
        break;
    default:                                   /* 收 ID / LIGHT / CRC */
        s_frame[s_idx++] = b;
        if (s_idx >= FRAME_LEN) { on_frame(); s_state = 0u; }
        break;
    }
}

void vision_init(void)
{
    s_head = s_tail = 0u;
    s_idx = s_state = 0u;
    s_route = s_light = s_online = 0u;
    s_last_ms = 0u;
    s_bytes = 0u; s_frames = 0u; s_errors = 0u; s_raw_cnt = 0u;

    /* PA3 打开内部上拉：空闲 UART 应为高电平，若对面没驱动/线悬空
       就不会一直读到 0x00（把硬件问题暴露成"安静"而不是"乱码"） */
    {
        GPIO_InitTypeDef g = {0};
        g.Pin = GPIO_PIN_3;
        g.Mode = GPIO_MODE_INPUT;
        g.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(GPIOA, &g);
    }

    (void)USART2->SR;                          /* 先读 SR 再读 DR 清标志 */
    (void)USART2->DR;
    USART2->CR1 |= USART_CR1_RXNEIE;           /* 打开接收中断 */
}

void vision_irq_handler(void)
{
    uint32_t sr = USART2->SR;
    if ((sr & USART_SR_RXNE) != 0u) {
        uint8_t b = (uint8_t)(USART2->DR & 0xFFu);
        s_raw[s_raw_cnt & 15u] = b;
        s_raw_cnt++;
        s_bytes++;
        ring_push(b);
    } else if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u) {
        (void)USART2->DR;                      /* 清错误，否则中断反复进来 */
    }
}

void vision_poll(void)
{
    uint8_t b;
    while (ring_pop(&b)) feed(b);
    if (s_online && (uint32_t)(HAL_GetTick() - s_last_ms) > TIMEOUT_MS) {
        s_online = 0u;
        s_light = VISION_LIGHT_NONE;
    }
}

uint8_t vision_route(void)  { return s_route; }
uint8_t vision_light(void)  { return s_light; }
uint8_t vision_online(void) { return s_online; }

uint32_t vision_rx_bytes(void)  { return s_bytes; }
uint32_t vision_rx_frames(void) { return s_frames; }
uint32_t vision_rx_errors(void) { return s_errors; }

uint16_t vision_raw_snapshot(uint8_t *out, uint16_t max)
{
    uint16_t n = (s_raw_cnt < 16u) ? (uint16_t)s_raw_cnt : 16u;
    uint16_t i;
    if (n > max) n = max;
    for (i = 0u; i < n; i++)
        out[i] = s_raw[(uint8_t)((s_raw_cnt - n + i) & 15u)];
    return n;
}
