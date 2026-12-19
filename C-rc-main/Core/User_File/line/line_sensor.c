#include "line_sensor.h"

#include "line_config.h"

/* 顺序必须和 line_sensor_num_t / bits 位号一致：LL, LM, M, RM, RR */
line_sensor_t line_sensor[LINE_SENSOR_NUM] = {
    {LINE_LL_PORT, LINE_LL_PIN, WHITE},
    {LINE_LM_PORT, LINE_LM_PIN, WHITE},
    {LINE_M_PORT,  LINE_M_PIN,  WHITE},
    {LINE_RM_PORT, LINE_RM_PIN, WHITE},
    {LINE_RR_PORT, LINE_RR_PIN, WHITE},
};

line_sensor_mode_t lineSensorMode(void)
{
    /* 任何非 5CH 的值都按当前应急 3CH 处理，避免调试器写错值后完全不读传感器 */
    return (g_lineCfg.sensorMode == LINE_SENSOR_5CH) ? LINE_SENSOR_5CH : LINE_SENSOR_3CH;
}

void lineSensorInit(void)
{
    if (lineSensorMode() == LINE_SENSOR_3CH) {
        /* 应急三路：只碰 LM/M/RM，不去读已损坏的 LL/RR */
        (void)sensorRead(LM);
        (void)sensorRead(M);
        (void)sensorRead(RM);
        return;
    }

    for (uint8_t i = 0; i < LINE_SENSOR_NUM; i++) {
        (void)sensorRead((line_sensor_num_t)i);
    }
}

int sensorRead(line_sensor_num_t sensor_num)
{
    if ((uint32_t)sensor_num >= LINE_SENSOR_NUM) {
        return WHITE;
    }

    /* 归一化：无论模块输出高有效还是低有效，对外只返回 BLACK / WHITE */
    uint8_t raw = (HAL_GPIO_ReadPin(line_sensor[sensor_num].port,
                                    line_sensor[sensor_num].pin) == GPIO_PIN_SET) ? 1u : 0u;
    if (g_lineCfg.sensorActiveLow != 0u) {
        raw = (uint8_t)!raw;
    }

    line_sensor[sensor_num].stat = (raw != 0u) ? BLACK : WHITE;
    return line_sensor[sensor_num].stat;
}

uint8_t sensorGetBits(void)
{
    uint8_t bits = 0;

    if (lineSensorMode() == LINE_SENSOR_3CH) {
        /* 三路应急：位号仍沿用原位置（LM=bit1、M=bit2、RM=bit3），
         * 所以 rawBits 里只有 0x02/0x04/0x08 被置位，LL/RR 两位恒 0，
         * 上层分类/调试面板不需要重新记位号。 */
        if (sensorRead(LM) == BLACK) {
            bits |= (uint8_t)(1u << LM);
        }
        if (sensorRead(M) == BLACK) {
            bits |= (uint8_t)(1u << M);
        }
        if (sensorRead(RM) == BLACK) {
            bits |= (uint8_t)(1u << RM);
        }
        return bits;
    }

    for (uint8_t i = 0; i < LINE_SENSOR_NUM; i++) {
        if (sensorRead((line_sensor_num_t)i) == BLACK) {
            bits |= (uint8_t)(1u << i);
        }
    }
    return bits;
}

void sensorSample(line_frame_t *frame)
{
    if (frame == NULL) {
        return;
    }

    /* 一次读完当前模式参与判线的传感器，后续分类、控制、任务只用这一帧 */
    frame->bits = sensorGetBits();
    frame->tickMs = HAL_GetTick();
}
