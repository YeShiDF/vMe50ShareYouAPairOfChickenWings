/**
  ******************************************************************************
  * @file    cmd.h
  * @brief   遥控指令接收模块（拆包 / 序号过滤 / 解析 / 保活）
  ******************************************************************************
  * 这个模块自带任务创建，不需要在 CubeMX 里配任务。迁移工程时只做两件事
  * （都在 USER CODE 区，CubeMX 重新生成不会丢）：
  *     1. freertos.c 的 USER CODE BEGIN Includes 里  #include "cmd.h"
  *     2. freertos.c 的 USER CODE BEGIN Init     里  cmdInit();
  *   串口那一侧：HAL_UART_RxCpltCallback 里调 bufWrtieCmd(&rxBit, 1)。
  *
  * 帧格式（发送端必须完全一致）
  *   0        : 0x91            包头
  *   1        : LEN             整帧字节数（含包头和校验）
  *   2,3      : SEQ             大端序号
  *   4..LEN-2 : 数据（TYPE + 参数）
  *   LEN-1    : SUM = 帧[0] … 帧[LEN-2] 的累加和
  ******************************************************************************
  */

#ifndef C_RC_MAIN_CMD_H
#define C_RC_MAIN_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "log.h"
#include "arm.h"

#define DATA_PAC_HEAD       0x91

/* 运动帧的 TYPE，数据区 4 字节：TYPE | vx(int8) | vy(int8) | AUX */
#define CMD_TYPE_MOTION     0x10

/* 遥控驾驶方案（遥控端不用改，只改这里）：
 *   0 = 四向平移（原方案）：左右摇杆 = 横移(left)，前后摇杆 = 前后(front)
 *   1 = 前后 + 旋转（新方案）：前后摇杆 = 前后（满推 ±15%，单独 1.5 倍），
 *       左右摇杆 = 旋转（2 倍增益，满推 ±20%），横移恒 0；
 *       leftTurn/rightTurn 按键仍是 ±90% 高速旋转（保留用于耍帅/原地快转）。 */
#define CMD_DRIVE_SCHEME    1
/* 新方案下左右摇杆的旋转增益：满推 ±10%(MAX_SPEED_REMOTE_MODE) × 2 = ±20% */
#define CMD_STICK_ROT_GAIN  2

/* 运行模式。由遥控的 AUX 按键轮换，其它模块（循迹、机械臂）用它判断
 * 现在该不该接管底盘。 */
typedef enum {
    CMD_MODE_STBY   = 0,    /* 待机：不动，等第一次按键 */
    CMD_MODE_AUTO   = 1,    /* 自动：循迹接管 */
    CMD_MODE_REMOTE = 2,    /* 遥控：摇杆接管 */
} cmd_mode_t;

typedef enum {
    Heart_Beat_Normal,
    Heart_Beat_Lost,
}Cmd_Heart_Beat_Stat_t;


/**
 * @brief 取当前模式（供循迹等模块判断控制权）
 */
cmd_mode_t cmdGetMode(void);

/* 多久没收到新帧就判定失联（毫秒） */
#define CMD_TIMEOUT_MS      400

/**
 * @brief  指令接收模块初始化：创建 cmdRx 任务
 * @retval 0 成功；-1 创建失败（通常是 osKernelInitialize() 还没调用，或堆不够）
 *
 * @note   必须在 osKernelInitialize() 之后调用。本工程放在
 *         freertos.c 的 USER CODE BEGIN Init 里，那正好在 osKernelInitialize()
 *         之后、osKernelStart() 之前。
 *         幂等：重复调用不会创建第二个任务。
 */
int cmdInit(void);

void cmd_Alive();

/**
 * @brief  任务入口。一般不用直接调，由 cmdInit() 创建
 */
void StartTaskCmdRx(void *argument);
void StartTaskCmdHeartBeat(void *argument);
#ifdef __cplusplus
}
#endif

#endif //C_RC_MAIN_CMD_H
