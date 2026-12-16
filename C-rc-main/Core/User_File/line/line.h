
#ifndef C_RC_MAIN_LINE_H
#define C_RC_MAIN_LINE_H

/* 兼容入口：freertos.c 只需要 StartLineTask()。
 * 其他模块请直接包含对应的 line_*.h，不要依赖本文件。 */
#include "line_types.h"
#include "line_task.h"

#endif // C_RC_MAIN_LINE_H
