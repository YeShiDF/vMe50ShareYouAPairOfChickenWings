
#ifndef C_RC_MAIN_LINE_DEBUG_H
#define C_RC_MAIN_LINE_DEBUG_H

#include <stdint.h>

#include "line_config.h"
#include "line_mission.h"
#include "line_types.h"

/* 单项调试模式状态；由 line_task 每 10ms 调一次 lineDebugStep()。
 * 这些模式不读视觉路线/灯色（LINE_DBG_TUNNEL 除外），用于绕开完整任务单独调巡线。 */
typedef struct {
    line_debug_mode_t mode;       /* 当前状态对应的模式 */
    line_fault_t faultCode;       /* 非 0 表示本模式异常中止 */
    uint8_t  stopped;             /* 1=本次测试已完成或故障停车，输出保持 0 */
    uint8_t  started;
    uint8_t  lineSeen;            /* FOLLOW/CORNER：启动后是否已看到过线（0=仍在起始格直行找线） */
    uint8_t  cornerPivot;         /* LINE_DBG_CORNER：正在原地转弯 */
    uint8_t  cornerArmed;         /* LINE_DBG_CORNER：已连续稳定看到正常中线，允许 Branch 触发转弯 */
    uint8_t  cleanActive;         /* 正在连续看到严格正常中线 */
    uint32_t cleanSinceMs;        /* cleanActive 起始时刻（cornerRearmMs 稳定计时用） */
    int8_t   pivotDir;            /* +1 左，-1 右 */
    int32_t  pivotStartTurn;      /* 本次原地转开始时的 turnCounts，编码器定角用 */
    uint32_t pivotSinceMs;
    uint8_t  greenActive;
    uint32_t greenSinceMs;
    uint8_t  tunnelPhase;         /* 0=等绿灯 1=正在直行过隧道 */
    uint32_t stateSinceMs;
} line_debug_t;

line_debug_mode_t lineDebugCurrentMode(void);
void lineDebugReset(line_debug_t *d);
void lineDebugFault(line_debug_t *d, line_fault_t code);
void lineDebugStep(line_debug_t *d, const line_inputs_t *in, line_intent_t *it);

#endif // C_RC_MAIN_LINE_DEBUG_H
