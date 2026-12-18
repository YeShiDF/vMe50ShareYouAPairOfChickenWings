#ifndef __VISION_H
#define __VISION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 视觉协议 v1.1：AA 55 02 ID LIGHT CRC8（6 字节，115200 8N1）
   CRC8 覆盖 LEN/ID/LIGHT：poly 0x07 / init 0x00 / 不反射 / xorout 0 */

#define VISION_ID_NONE      0u   /* 号码牌未识别 */
#define VISION_LIGHT_NONE   0u   /* 灯色未识别 */
#define VISION_LIGHT_RED    1u
#define VISION_LIGHT_GREEN  2u
#define VISION_LIGHT_YELLOW 3u

void vision_init(void);          /* 开机调用一次 */

void vision_poll(void);          /* 主循环每圈调用一次 */

/* 三个结论 */
uint8_t vision_route(void);      /* 0=未锁存，1/2/3=已锁存路线 */
uint8_t vision_light(void);      /* 0=未识别，1=红，2=绿，3=黄 */
uint8_t vision_online(void);     /* 1=200ms 内收到过有效帧 */

/* 这三个只给调试打印用 */
uint32_t vision_rx_bytes(void);
uint32_t vision_rx_frames(void);
uint32_t vision_rx_errors(void);

/* 调试：取最近最多 max 个原始字节（按收到顺序，最早→最新） */
uint16_t vision_raw_snapshot(uint8_t *out, uint16_t max);

/* USART2 中断入口（stm32f1xx_it.c 调用，别处不用管） */
void vision_irq_handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __VISION_H */
