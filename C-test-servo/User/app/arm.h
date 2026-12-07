/**
  ******************************************************************************
  * @file    arm.h
  * @brief   机械臂：指令码 -> 点动一步。四颗舵机的最小控制层。
  ******************************************************************************
  */
#ifndef __ARM_H
#define __ARM_H

#include <stdint.h>

/* 关节下标，同时也是 servo_app 里的数组下标 */
typedef enum
{
  ARM_ROT = 0,      /* 底座 */
  ARM_LIFT,         /* 肩  */
  ARM_REACH,        /* 肘  */
  ARM_GRIP,         /* 夹爪 */
  ARM_NUM
} arm_joint_t;

/* 每 10ms 调一次 Arm_Task，这个值要和调用周期一致 */
#define ARM_TASK_MS     (10U)

/* 长按连发间隔。设为 0 表示不连发（推一次只走一步） */
#define ARM_REPEAT_MS   (200U)

/* 松开判定：超过这么久没收到新指令，就当手松开了。
   必须小于 ARM_REPEAT_MS，否则单发一次会多走一步。 */
#define ARM_HOLD_MS     (150U)
#define ARM_BASE_BURST_MS   (200U)   /* 底座点动：实测 120ms≈9°，200ms≈15°（75°/s） */
#define ARM_BASE_TIMEOUT_MS (3000U)  /* 底座最长连转时间（安全兜底） */

/* 每步的角度 */
#define ARM_STEP_BASE   (20)
#define ARM_STEP_ARM    (15)
#define ARM_STEP_GRIP   (25)

/* 指令码：每帧 [码][~码] */
#define ARM_CMD_STOP      (0x00U)   /* 松开 */
#define ARM_CMD_ROT_L     (0x01U)   /* 底座左 */
#define ARM_CMD_ROT_R     (0x02U)   /* 底座右 */
#define ARM_CMD_LIFT_UP   (0x03U)   /* 肩抬   */
#define ARM_CMD_LIFT_DN   (0x04U)   /* 肩压   */
#define ARM_CMD_REACH_OUT (0x05U)   /* 肘伸   */
#define ARM_CMD_REACH_IN  (0x06U)   /* 肘收   */
#define ARM_CMD_GRIP_OPEN (0x07U)   /* 爪开   */
#define ARM_CMD_GRIP_SHUT (0x08U)   /* 爪合   */
#define ARM_CMD_HOME      (0x09U)   /* 回中位 */
#define ARM_CMD_FOLD      (0x0AU)   /* 收拢   */

void    Arm_Init(void);              /* 上电调一次 */
void    Arm_Cmd(uint8_t cmd);        /* 收到一条指令 */
void    Arm_Task(void);              /* 每 10ms 调一次 */
void    Arm_Jog(uint8_t j, int16_t d);  /* 手动点动，调试用 */
void    Arm_Home(void);              /* 四轴回中点 */
int16_t Arm_GetAngle(uint8_t j);     /* 读目标角度 */

#endif /* __ARM_H */
