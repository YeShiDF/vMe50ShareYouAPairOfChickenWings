/**
  ******************************************************************************
  * @file    arm.c
  * @brief   指令码 -> 点动。按下走一步，按住每 200ms 再走一步。
  *          角度直接用整度，限幅在 Arm_Set 里统一做。
  ******************************************************************************
  */
#include "arm.h"
#include "servo_app.h"
#include "main.h"

typedef struct
{
  int16_t min;    /* 机械下限，上板标定后改 */
  int16_t max;    /* 机械上限 */
  int16_t deg;    /* 当前目标角度 */
} joint_t;

/* 顺序必须和 arm_joint_t 一致：底座 / 肩 / 肘 / 夹爪
   min/max 是 2026-11-30 在实物上量出来的，改硬件要重新标 */
static joint_t s_j[ARM_NUM] =
{
  {   0, 270, 135 },   /* 底座：360° 连续旋转，角度无意义，走"速度模式" */
  {  68, 147, 108 },   /* 肩：实测 PWM 1003(收拢)~1592(伸开)，中心 1300 */
  { 206, 270, 238 },   /* 肘：PWM 2024(收拢)~2500(展开)，中心 2262 */
  {  30, 240, 135 }    /* 夹爪：机械还没修好，先给保守值 */
};

/* 收拢姿态：上电 / 失联 / 收车时用 */
static const int16_t s_fold[ARM_NUM] = { 135, 70, 210, 135 };

/* 底座是 360° 连续旋转舵机：没有"角度"，只有"速度"。
   1500 = 停，>1500 正转，<1500 反转。这里用角度值代表 PWM。 */
#define ARM_BASE_STOP_DEG   (135)   /* → 1500，停 */
#define ARM_BASE_SPIN_DEG   (175)   /* → 1796，正转 */
#define ARM_BASE_BACK_DEG   (95)    /* → 1203，反转 */

static uint8_t  s_key = ARM_CMD_STOP;   /* 当前按住的指令 */
static uint32_t s_ms  = 0U;             /* 上次走步的时刻 */
static uint32_t s_base_until = 0U;      /* 底座这一下要转到什么时候 */
static uint32_t s_rx_ms = 0U;           /* 上次收到指令的时刻（用来判断松手） */

/* 唯一的出口：先夹限位，再判断是否真的变了 */
static void Arm_Set(uint8_t j, int16_t deg)
{
  if (deg < s_j[j].min) deg = s_j[j].min;
  if (deg > s_j[j].max) deg = s_j[j].max;

  if (deg != s_j[j].deg)
  {
    s_j[j].deg = deg;
    ServoApp_SetAngle(j, deg);
  }
}

/* 底座：直接给它一个"速度"，不是位置 */
static void Arm_Base(int16_t dir)
{
  int16_t d = (dir > 0) ? ARM_BASE_SPIN_DEG : ARM_BASE_BACK_DEG;

  s_j[ARM_ROT].deg = d;
  ServoApp_SetAngle(ARM_ROT, d);
}

/* 底座停转：必须显式发 1500，否则会一直转下去 */
static void Arm_BaseStop(void)
{
  s_j[ARM_ROT].deg = ARM_BASE_STOP_DEG;
  ServoApp_SetAngle(ARM_ROT, ARM_BASE_STOP_DEG);
}

/* 走一步：指令码 -> 哪个关节、往哪个方向 */
static void Arm_Step(uint8_t cmd)
{
  switch (cmd)
  {
    case ARM_CMD_ROT_L:     Arm_Base(-1); break;
    case ARM_CMD_ROT_R:     Arm_Base(+1); break;
    case ARM_CMD_LIFT_UP:   Arm_Set(ARM_LIFT,  s_j[ARM_LIFT].deg  + ARM_STEP_ARM);  break;
    case ARM_CMD_LIFT_DN:   Arm_Set(ARM_LIFT,  s_j[ARM_LIFT].deg  - ARM_STEP_ARM);  break;
    case ARM_CMD_REACH_OUT: Arm_Set(ARM_REACH, s_j[ARM_REACH].deg + ARM_STEP_ARM);  break;
    case ARM_CMD_REACH_IN:  Arm_Set(ARM_REACH, s_j[ARM_REACH].deg - ARM_STEP_ARM);  break;
    case ARM_CMD_GRIP_OPEN: Arm_Set(ARM_GRIP,  s_j[ARM_GRIP].deg  + ARM_STEP_GRIP); break;
    case ARM_CMD_GRIP_SHUT: Arm_Set(ARM_GRIP,  s_j[ARM_GRIP].deg  - ARM_STEP_GRIP); break;
    default: break;
  }
}

void Arm_Init(void)
{
  uint8_t i;

  /* servo_app 上电已经摆到各自的安全位，这里把角度对齐，并把越界的夹回来 */
  for (i = 0U; i < ARM_NUM; i++)
  {
    int16_t d = ServoApp_GetAngle(i);

    if (d < s_j[i].min) d = s_j[i].min;
    if (d > s_j[i].max) d = s_j[i].max;

    s_j[i].deg = d;
    ServoApp_SetAngle(i, d);
  }

  s_key = ARM_CMD_STOP;
  s_ms  = HAL_GetTick();
}

void Arm_Jog(uint8_t j, int16_t d)//微调
{
  if (j < ARM_NUM)
  {
    Arm_Set(j, s_j[j].deg + d);
  }
}

void Arm_Home(void)//全部初始化
{
  uint8_t i;

  for (i = 0U; i < ARM_NUM; i++)
  {
    Arm_Set(i, (s_j[i].min + s_j[i].max) / 2);
  }
}

void Arm_Cmd(uint8_t cmd)//cmd最早进入的函数
{
  uint8_t i;

  /* 松开、或者不认识的码：停掉连发，底座也必须停 */
  if ((cmd == ARM_CMD_STOP) || (cmd > ARM_CMD_FOLD))
  {
    if (s_key != ARM_CMD_STOP)
    {
      Arm_BaseStop();            /* 底座是速度模式，不显式发 1500 会一直转 */
    }

    s_key = ARM_CMD_STOP;
    return;
  }

  /* 遥控器按住会每 20ms 重发同一个码，这里只认第一次 */
  if (cmd == s_key)
  {
    s_rx_ms = HAL_GetTick();   /* 但只要它还在发，就说明手没松 */
    return;
  }

  /* 底座是 360 度速度模式：没有"角度"可走，只能"转一小段时间再停"，
     这就是"按一下动一下"的实现方式 */
  if ((cmd == ARM_CMD_ROT_L) || (cmd == ARM_CMD_ROT_R))
  {
    if (cmd != s_key)
    {
      Arm_Base((cmd == ARM_CMD_ROT_L) ? -1 : 1);
      s_base_until = HAL_GetTick() + ARM_BASE_BURST_MS;
    }

    s_key   = cmd;
    s_rx_ms = HAL_GetTick();
    return;
  }

  s_key   = cmd;
  s_ms    = HAL_GetTick();
  s_rx_ms = HAL_GetTick();

  switch (cmd)
  {
    case ARM_CMD_HOME:
      Arm_Home();
      s_key = ARM_CMD_STOP;      /* 一次性，不连发 */
      break;

    case ARM_CMD_FOLD:
      for (i = 0U; i < ARM_NUM; i++)
      {
        Arm_Set(i, s_fold[i]);
      }
      s_key = ARM_CMD_STOP;
      break;

    default:
      Arm_Step(cmd);             /* 按下立刻走第一步，手感才跟手 */
      break;
  }
}

void Arm_Task(void)
{
#if (ARM_REPEAT_MS > 0)
  if (s_key == ARM_CMD_STOP)
  {
    return;
  }

  /* 底座点动：到时间就停，不等松手 */
  if ((s_key == ARM_CMD_ROT_L) || (s_key == ARM_CMD_ROT_R))
  {
    if ((int32_t)(HAL_GetTick() - s_base_until) >= 0)
    {
      Arm_BaseStop();
      s_key = ARM_CMD_STOP;
    }
    return;
  }

  /* 松手判定：一段时间没再收到同一个码，就当成松开了。
     没有这一步，串口手动发一次之后 s_key 会一直卡着，
     下次再发同一个码会被"重复码"逻辑吞掉 —— 表现为"只动一次"。 */
  if ((HAL_GetTick() - s_rx_ms) >= ARM_HOLD_MS)
  {
    s_key = ARM_CMD_STOP;
    return;
  }

  if ((HAL_GetTick() - s_ms) >= ARM_REPEAT_MS)
  {
    Arm_Step(s_key);
    s_ms = HAL_GetTick();
  }
#endif
}

int16_t Arm_GetAngle(uint8_t j)
{
  return (j < ARM_NUM) ? s_j[j].deg : 0;
}
