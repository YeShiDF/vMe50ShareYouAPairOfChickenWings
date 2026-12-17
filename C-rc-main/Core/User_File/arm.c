#include "arm.h"                                      // 包含本模块对外接口
#include "servo.h"                                    // 使用底层舵机驱动 Servo_Move/Servo_Stop/Servo_ReadPwm
#define SERVO_NUM  4u                                 // 舵机总数：1 底座、2 肩、3 肘、4 爪
#define Q_SIZE     8u                                 // 指令队列容量（环形队列留 1 空位，最多存 7 条）
#define READ_MS    50u                                // 连续运动时每 50ms 读一次 PWM 判断限位
#define POSE_MS    500u                               // 回中位/收拢姿态的运动时间
#define MS_PER_PWM 4u                                 // 每 1 个 PWM 单位分配 4ms → 速度约 250 PWM/秒
#define BASE_STOP  1500u                              // 底座速度模式停止值（1500 = 不转）
#define BASE_OFF   290u                               // 底座左右转偏移：1500±290 → 1210/1790
#define BASE_TOUT  3000u                              // 底座 3 秒无新指令自动停（防 0x00 丢帧）
#define TOL        8u                                 // 到达限位的判定容差（PWM 单位）
typedef struct { uint16_t lo, hi; } limit_t;          // 每颗舵机的 PWM 限位结构
static const limit_t s_lmt[SERVO_NUM] = {             // 限位表：下标 0~3 对应 1~4 号舵机
    { 1500u, 1500u }, { 1003u, 1588u }, { 1039u, 2119u }, { 1708u, 2020u } // 1号占位; 2号肩1003~1588; 3号肘1039~2119; 4号爪1708~2020
};                                                    // 限位表结束
static const uint16_t s_mid[SERVO_NUM] = { 1500u, 1300u, 1579u, 1864u }; // 回中位 PWM（1号占用不参与，2/3/4 号）
static const uint8_t s_id[6]  = { 2u, 2u, 3u, 3u, 4u, 4u }; // 指令 0x03~0x08 依次对应舵机号 2,2,3,3,4,4
static const int8_t  s_dir[6] = { 1, -1, 1, -1, 1, -1 };    // 0x03~0x08 运动方向（+1 往 PWM 大走，-1 往小走）
static volatile uint8_t s_q[Q_SIZE];                  // 指令码环形队列（可能被其它上下文投递）
static volatile uint8_t s_head, s_tail;               // 环形队列头、尾下标
static uint8_t  s_run_code, s_run_id, s_base_cmd;     // 当前连续运动指令码(0=无)、运动舵机号、底座指令(0停 1左 2右)
static int8_t   s_run_dir;                            // 当前连续运动方向（+1/-1）
static uint32_t s_base_ms, s_read_ms;                 // 底座最近发指令时刻、最近读 PWM 时刻
                                                      // 空行，分隔变量与函数
void Arm_Post(uint8_t code)                           // 对外接口：队友把指令码投进队列
{                                                     // 函数体开始
    uint8_t next = (uint8_t)((s_head + 1u) % Q_SIZE); // 环形队列下一个可写位置
    if (next != s_tail) { s_q[s_head] = code; s_head = next; } // 未满则写入并推进头指针；满则丢弃
}                                                     // 函数结束
static void base_out(int8_t dir)                      // 控制底座：dir>0 右转，dir<0 左转，dir=0 停
{                                                     // 函数体开始
    uint16_t pwm = BASE_STOP;                         // 默认 1500（停）
    if (dir > 0) pwm = BASE_STOP + BASE_OFF;          // 正方向 1790
    else if (dir < 0) pwm = BASE_STOP - BASE_OFF;     // 反方向 1210
    s_base_ms = HAL_GetTick();                        // 记录本次底座指令时刻（超时计时起点）
    Servo_Move(1u, pwm, 0u);                          // 给 1 号舵机发指令，T=0 速度模式表示持续转
}                                                     // 函数结束
static void base_stop(void)                           // 若底座正在转则停掉
{                                                     // 函数体开始
    if (s_base_cmd != 0u) { s_base_cmd = 0u; base_out(0); } // 有方向状态就清状态并给底座发 1500
}                                                     // 函数结束
static void run_stop(void)                            // 停止当前连续运动
{                                                     // 函数体开始
    if (s_run_code != 0u) { Servo_Stop(s_run_id); s_run_code = 0u; } // 正有舵机在动就发 PDST 停住并清状态
}                                                     // 函数结束
static void run_start(uint8_t code)                   // 启动某个关节的连续运动
{                                                     // 函数体开始
    uint8_t i = (uint8_t)(code - 0x03u);              // 指令码 0x03~0x08 映射为表下标 0~5
    uint8_t id = s_id[i];                             // 查表得到舵机号 2/3/4
    int8_t dir = s_dir[i];                            // 查表得到方向 +1/-1
    uint16_t cur, target, dist;                       // 当前 PWM、目标 PWM、距离差
    /* 先锁存"正在运动"的状态，再去读 PWM / 发指令。
     * 否则下面任何一条提前 return（读不到 PWM、已经在限位）都会让 s_run_code 留在 0，
     * 松手时 cmd 层发回来的那个同码就会被当成"新指令"-> run_start，
     * 表现就是"按下停、松开动"。 */
    s_run_code = code;                                // 锁存当前运行指令码
    s_run_id = id;                                    // 记录当前运行舵机号
    s_run_dir = dir;                                  // 记录运行方向
    s_read_ms = HAL_GetTick();                        // 记录读 PWM 节拍起点
    if (Servo_ReadPwm(id, &cur) != 0) return;         // 先读当前 PWM 记录位置；读不到就不动，避免盲动
    target = (dir > 0) ? s_lmt[id - 1u].hi : s_lmt[id - 1u].lo; // 方向对应的一侧限位就是目标
    if ((dir > 0) ? (cur + TOL >= target) : (cur <= target + TOL)) return; // 已在目标限位附近就不发指令
    dist = (dir > 0) ? (uint16_t)(target - cur) : (uint16_t)(cur - target); // 计算要走多远
    Servo_Move(id, target, (uint16_t)(dist * MS_PER_PWM)); // 一次性发远端目标+时间，舵机匀速连续走到限位
}                                                     // 函数结束
static void arm_pose(const uint16_t *pose)            // 把一组姿态同时发给 2/3/4 号舵机
{                                                     // 函数体开始
    uint8_t i;                                        // 循环变量
    for (i = 1u; i < SERVO_NUM; i++)                  // i=1,2,3 → 2/3/4 号（跳过 1 号速度模式底座）
        Servo_Move((uint8_t)(i + 1u), pose[i], POSE_MS); // 给对应舵机发目标位置，耗时 500ms
}                                                     // 函数结束
static void handle(uint8_t code)                      // 按指令码执行动作（内部函数）
{                                                     // 函数体开始
    if ((code >= 0x03u) && (code <= 0x08u)) {         // 肩/肘/爪运动指令
        base_stop();                                  // 收到机械臂移动指令时先停底盘
        if (code == s_run_code) run_stop();           // 重复收到同一指令 → 停（再按同一个键停）
        else { run_stop(); run_start(code); }         // 否则先停旧关节再启动新关节
        return;                                       // 本指令处理完返回
    }                                                 // if 结束
    if ((code == 0x01u) || (code == 0x02u)) {         // 底座左/右
        if (s_base_cmd != code) {                     // 只有方向变化才发，重复同方向忽略
            s_base_cmd = code;                        // 记住当前底座方向
            base_out((code == 0x01u) ? -1 : 1);       // 0x01→-1(左,1210)，0x02→+1(右,1790)
        }                                             // if 结束
        return;                                       // 返回
    }                                                 // if 结束
    if (code == 0x00u) { s_base_cmd = 0u; base_out(0); return; } // 松开：只停底座，不动 2/3/4
    if ((code == 0x09u) || (code == 0x0Au)) { base_stop(); run_stop(); arm_pose(s_mid); } // 回中位/收拢：停底盘+停运动+摆姿态
}                                                     // 函数结束
void Arm_Init(UART_HandleTypeDef *huart)              // 初始化函数
{                                                     // 函数体开始
    Servo_Init(huart);                                // 把 USART3 句柄交给底层舵机驱动初始化
    s_head = s_tail = 0u;                             // 清空指令队列
    s_run_code = 0u;                                  // 复位连续运动状态
    s_base_cmd = 0u;                                  // 复位底座状态
}                                                     // 函数结束
void Arm_Loop(void)                                   // 主循环周期调用
{                                                     // 函数体开始
    uint32_t now;                                     // 当前时刻变量
    uint16_t cur;                                     // 读 PWM 的结果变量
    while (s_tail != s_head) {                        // 队列里还有指令就逐条处理
        uint8_t code = s_q[s_tail];                   // 取出队尾指令
        s_tail = (uint8_t)((s_tail + 1u) % Q_SIZE);   // 队尾下标后移
        handle(code);                                 // 执行这条指令
    }                                                 // while 结束
    now = HAL_GetTick();                              // 取当前毫秒时间
    if ((s_base_cmd != 0u) && ((now - s_base_ms) >= BASE_TOUT)) { // 底座有方向且距上次发指令 ≥3000ms
        s_base_cmd = 0u;                              // 清底座方向状态
        base_out(0);                                  // 发 1500 停止底座
    }                                                 // if 结束
    if ((s_run_code != 0u) && ((now - s_read_ms) >= READ_MS)) { // 有连续运动且距上次读 PWM ≥50ms
        if (Servo_ReadPwm(s_run_id, &cur) == 0) {     // 读当前舵机实时 PWM，成功才判断
            if (((s_run_dir > 0) && (cur + TOL >= s_lmt[s_run_id - 1u].hi)) || // 往大走已接近上限
                ((s_run_dir < 0) && (cur <= s_lmt[s_run_id - 1u].lo + TOL)))   // 或往小走已接近下限
                run_stop();                           // 到限位：发 PDST 停住并清状态
        }                                             // 读成功分支结束
        s_read_ms = now;                              // 无论成功与否都更新节拍时间
    }                                                 // if 结束
}                                                     // 函数结束
