#include "arm_cmd_queue.h"

static cmd_queue_t s_q;

cmd_queue_t *CmdQueue_Handle(void)
{
    return &s_q;
}

int CmdQueue_Push(cmd_queue_t *q, uint8_t code)
{
    uint8_t next;

    if (q == NULL) return -1;

    next = (uint8_t)((q->head + 1U) % CMD_QUEUE_SIZE);
    if (next == q->tail)            return -1;      /* 满 */

    q->buf[q->head] = code;
    q->head = next;
    return 0;
}

int CmdQueue_Pop(cmd_queue_t *q, uint8_t *code)
{
    if ((q == NULL) || (code == NULL)) return -1;
    if (q->head == q->tail)            return -1;   /* 空 */

    *code = q->buf[q->tail];
    q->tail = (uint8_t)((q->tail + 1U) % CMD_QUEUE_SIZE);
    return 0;
}

uint8_t CmdQueue_Count(cmd_queue_t *q)
{
    if (q == NULL) return 0;

    return (uint8_t)((q->head + CMD_QUEUE_SIZE - q->tail) % CMD_QUEUE_SIZE);
}

void CmdQueue_Clear(cmd_queue_t *q)
{
    if (q == NULL) return;
    q->head = 0U;
    q->tail = 0U;
}
