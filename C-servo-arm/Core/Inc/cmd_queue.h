#ifndef CMD_QUEUE_H
#define CMD_QUEUE_H

#include <stdint.h>
#include <stddef.h>   /* NULL */

#define CMD_QUEUE_SIZE  (16U)     /* 最多装 15 条，留一格判满 */

/* 队列里存的东西：一个字节的命令码（0x00 ~ 0x0A）
 * 队友负责从串口/手柄收到 [码][~码]，校验通过后把"码"推进来 */
typedef struct {
    uint8_t          buf[CMD_QUEUE_SIZE];
    volatile uint8_t head;    /* 生产者写 */
    volatile uint8_t tail;    /* 消费者写 */
} cmd_queue_t;

cmd_queue_t *CmdQueue_Handle(void);

int     CmdQueue_Push (cmd_queue_t *q, uint8_t code);
int     CmdQueue_Pop  (cmd_queue_t *q, uint8_t *code);
uint8_t CmdQueue_Count(cmd_queue_t *q);
void    CmdQueue_Clear(cmd_queue_t *q);

#endif /* CMD_QUEUE_H */
