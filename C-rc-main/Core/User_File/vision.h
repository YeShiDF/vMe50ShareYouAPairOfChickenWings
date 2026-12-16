#ifndef __VISION_H
#define __VISION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ============================================================
 * 视觉串口协议 v1.1 —— 对外接口
 *
 * 帧格式（6 字节）：AA 55 02 ID LIGHT CRC8
 *   ID    0=未识别  1/2/3=号码牌数字
 *   LIGHT 0=未识别  1=红  2=绿  3=黄
 *   CRC8  poly 0x07 / init 0x00 / 不反射 / xorout 0
 *         覆盖 LEN、ID、LIGHT 三字节
 * ============================================================ */

/* 号码牌取值 */
#define VISION_ID_NONE        0u   /* 未识别 */

/* 灯色取值 */
#define VISION_LIGHT_NONE     0u   /* 未识别（含黄灯期，视觉端不会发 3） */
#define VISION_LIGHT_RED      1u
#define VISION_LIGHT_GREEN    2u
#define VISION_LIGHT_YELLOW   3u   /* 保留：当前视觉端不产生此值 */

/* 初始化：清空缓冲、解析状态、结果 */
void vision_init(void);

/* 启动：vision_init + 打开 USART2 中断接收并挂第一字节；只在任务初始化时调一次 */
void vision_start(void);

/* 供 HAL_UART_RxCpltCallback / HAL_UART_ErrorCallback 在 USART2 分支调用 */
void vision_uart_rx_cplt(void);
void vision_uart_error(void);

/* 中断里调用：只把字节塞进环形缓冲，不做任何解析 */
void vision_push_byte(uint8_t b);

/* 主循环里调用：取空缓冲 → 逐字节解析 → 检查掉线 */
void vision_poll(void);

/* 读结果 */
uint8_t vision_route(void);    /* 锁存的路线 0=未锁存 1/2/3 */
uint8_t vision_light(void);    /* 当前灯色 0/1/2/3 */
uint8_t vision_online(void);   /* 1=200ms 内收到过有效帧 */

#ifdef __cplusplus
}
#endif

#endif /* __VISION_H */
