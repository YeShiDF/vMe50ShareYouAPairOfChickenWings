/**
  ******************************************************************************
  * @file    servo_app.c
  * @brief   应用层实现：角度 -> PWM -> 同步帧，中间带限速。
  ******************************************************************************
  */
#include "servo_app.h"

/* 上电默认参数，改这里就行，不用动逻辑 */
static servo_unit_t s_servo[SERVO_NUM] =
{
  { .id = 1U, .range_deg = 270U, .offset_deg = 0, .speed_dps = 300U, .cur_deg = 135, .tgt_deg = 135 },
  { .id = 2U, .range_deg = 270U, .offset_deg = 0, .speed_dps = 300U, .cur_deg = 135, .tgt_deg = 135 },
  { .id = 3U, .range_deg = 270U, .offset_deg = 0, .speed_dps = 300U, .cur_deg = 135, .tgt_deg = 135 },
  { .id = 4U, .range_deg = 270U, .offset_deg = 0, .speed_dps = 300U, .cur_deg = 135, .tgt_deg = 135 }
};

/* 最近一次总线操作的结果，调试时能看到"到底哪一步失败" */
static bus_servo_status_t s_last_status = BUS_SERVO_OK;

/* 目标有变化才发帧：1=有未发送的新目标 */
static volatile uint8_t s_dirty = 0U;

/* ============================ 内部函数 ============================ */

/**
  * @brief  角度 -> PWM 脉宽。
  * @note   行程 0~range_deg 线性映射到 500~2500。
  */
static uint16_t deg_to_pwm(const servo_unit_t *u, int16_t deg)
{
  int32_t d    = (int32_t)deg + (int32_t)u->offset_deg;
  int32_t span = (int32_t)u->range_deg;
  int32_t pwm;

  if (span <= 0)
  {
    return BUS_SERVO_PWM_MIN;
  }

  /* 先夹到机械行程内，防止算出发散的值把舵机顶到限位 */
  if (d < 0)
  {
    d = 0;
  }
  if (d > span)
  {
    d = span;
  }

  /* 加 span/2 是为了四舍五入，避免整数除法总是往下取整 */
  pwm = (int32_t)BUS_SERVO_PWM_MIN + (((d * 2000) + (span / 2)) / span);

  if (pwm < (int32_t)BUS_SERVO_PWM_MIN)
  {
    pwm = (int32_t)BUS_SERVO_PWM_MIN;
  }
  if (pwm > (int32_t)BUS_SERVO_PWM_MAX)
  {
    pwm = (int32_t)BUS_SERVO_PWM_MAX;
  }

  return (uint16_t)pwm;
}

/* ============================ 对外接口 ============================ */

/* 上电时每个关节停的安全角度（度）。
   底座 135 = 中位；肩 168 在 135~202 中间；肘 67 在 40~94 中间；夹爪 135。
   ★ 千万别写死 135（=1500），肘的上限只有 1200，1500 会顶住结构。 */
static const int16_t s_boot_deg[SERVO_NUM] = { 135, 108, 238, 135 };

void ServoApp_Init(UART_HandleTypeDef *huart)
{
  uint8_t  ids[SERVO_NUM];
  uint16_t pwms[SERVO_NUM];
  uint8_t  i;

  BusServo_Init(huart);

  /* 上电先摆到各自的机械安全位，让结构有个确定的基准 */
  for (i = 0U; i < SERVO_NUM; i++)
  {
    s_servo[i].cur_deg = s_boot_deg[i];
    s_servo[i].tgt_deg = s_servo[i].cur_deg;

    ids[i]  = s_servo[i].id;
    pwms[i] = deg_to_pwm(&s_servo[i], s_servo[i].cur_deg);
  }

  s_last_status = BusServo_SetPwmSync(ids, pwms, SERVO_NUM, 800U);
}

void ServoApp_Task(void)
{
  uint8_t  ids[SERVO_NUM];
  uint16_t pwms[SERVO_NUM];
  uint8_t  i;

  if (s_dirty == 0U)
  {
    return;                        /* 目标没变，不占总线 */
  }
  s_dirty = 0U;

  for (i = 0U; i < SERVO_NUM; i++)
  {
    ids[i]  = s_servo[i].id;
    pwms[i] = deg_to_pwm(&s_servo[i], s_servo[i].tgt_deg);
  }

  /* 一帧发完。T 给 250ms，让舵机自己插值走完，主控不再每 10ms 改目标 */
  s_last_status = BusServo_SetPwmSync(ids, pwms, SERVO_NUM, SERVO_MOVE_TIME_MS);
}

void ServoApp_SetAngle(uint8_t idx, int16_t deg)
{
  if (idx >= SERVO_NUM)
  {
    return;
  }

  if (deg < 0)
  {
    deg = 0;
  }
  if (deg > (int16_t)s_servo[idx].range_deg)
  {
    deg = (int16_t)s_servo[idx].range_deg;
  }

  if (deg != s_servo[idx].tgt_deg)
  {
    s_servo[idx].tgt_deg = deg;
    s_servo[idx].cur_deg = deg;
    s_dirty = 1U;
  }
}

void ServoApp_SetAll(const int16_t *deg)
{
  uint8_t i;

  if (deg == NULL)
  {
    return;
  }

  for (i = 0U; i < SERVO_NUM; i++)
  {
    ServoApp_SetAngle(i, deg[i]);
  }
}

int16_t ServoApp_GetAngle(uint8_t idx)
{
  if (idx >= SERVO_NUM)
  {
    return 0;
  }
  return s_servo[idx].cur_deg;
}

uint8_t ServoApp_ScanPresent(void)//检测是否离线
{
  uint8_t  mask = 0U;
  uint8_t  i;

  for (i = 0U; i < SERVO_NUM; i++)
  {
    if (BusServo_Ping(s_servo[i].id) == BUS_SERVO_OK)
    {
      mask |= (uint8_t)(1U << i);
    }
  }

  return mask;
}

bus_servo_status_t ServoApp_LastStatus(void)//获取上一次舵机状态
{
  return s_last_status;
}
