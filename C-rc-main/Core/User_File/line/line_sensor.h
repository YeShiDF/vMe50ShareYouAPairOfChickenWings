
#ifndef C_RC_MAIN_LINE_SENSOR_H
#define C_RC_MAIN_LINE_SENSOR_H

#include <stdint.h>

#include "line_types.h"
#include "main.h"

#define LINE_SENSOR_NUM 5

#define LINE_LL_PORT GPIOA
#define LINE_LL_PIN GPIO_PIN_11
#define LINE_LM_PORT GPIOA
#define LINE_LM_PIN GPIO_PIN_10
#define LINE_RM_PORT GPIOB
#define LINE_RM_PIN GPIO_PIN_13
#define LINE_RR_PORT GPIOB
#define LINE_RR_PIN GPIO_PIN_14
#define LINE_M_PORT  GPIOB
#define LINE_M_PIN   GPIO_PIN_15

/* 硬件层传感器表：保留在 sensor 头里，line_types.h 保持纯类型 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    int stat;           /* 最近一次归一化读数：BLACK / WHITE，供调试器看 */
} line_sensor_t;

void lineSensorInit(void);
int sensorRead(line_sensor_num_t sensor_num);  /* 返回 BLACK 或 WHITE */
uint8_t sensorGetBits(void);                   /* bit0..4 = LL,LM,M,RM,RR，1=黑 */
void sensorSample(line_frame_t *frame);        /* 一次任务周期只读一帧 */

#endif // C_RC_MAIN_LINE_SENSOR_H
