
#ifndef C_RC_MAIN_LINE_SENSOR_H
#define C_RC_MAIN_LINE_SENSOR_H

#include <stdint.h>

#include "line_types.h"
#include "line_config.h"
#include "main.h"

#define LINE_SENSOR_NUM 5

#define LINE_LL_PORT GPIOA
#define LINE_LL_PIN GPIO_PIN_15
#define LINE_LM_PORT GPIOA
#define LINE_LM_PIN GPIO_PIN_12
#define LINE_RM_PORT GPIOC
#define LINE_RM_PIN GPIO_PIN_0
#define LINE_RR_PORT GPIOB
#define LINE_RR_PIN GPIO_PIN_15
#define LINE_M_PORT  GPIOA
#define LINE_M_PIN   GPIO_PIN_11

/* 硬件层传感器表：保留在 sensor 头里，line_types.h 保持纯类型 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    int stat;           /* 最近一次归一化读数：BLACK / WHITE，供调试器看 */
} line_sensor_t;

void lineSensorInit(void);
line_sensor_mode_t lineSensorMode(void);      /* 按 g_lineCfg.sensorMode 归一化后的当前模式 */
int sensorRead(line_sensor_num_t sensor_num);  /* 返回 BLACK 或 WHITE */
uint8_t sensorGetBits(void);                   /* 5CH: bit0..4=LL,LM,M,RM,RR；3CH只用bit1/2/3=LM,M,RM */
void sensorSample(line_frame_t *frame);        /* 一次任务周期只读一帧 */

#endif // C_RC_MAIN_LINE_SENSOR_H
