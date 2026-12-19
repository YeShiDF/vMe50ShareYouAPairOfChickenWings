#ifndef __VISION_H
#define __VISION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ============================================================
 * 视觉串口协议 v1.1 —— 对外接口
 *
 * 帧格式（6 字节）：AA 55 02 ID LIGHT CRC8
 *   ID    0=未识别  1/2/3=号码牌数字（1靠建筑区，2中间，3靠中轴线）
 *   LIGHT 0=未识别（含黄灯期，视觉端不会发 3） 1=红  2=绿  3=黄
 *   CRC8  poly 0x07 / init 0x00 / 不反射 / xorout 0
 *         覆盖 LEN、ID、LIGHT 三字节
 *
 * 规则实现（均在本模块内完成，mission 只读过滤后的结果）：
 *   号码牌：同一数字连续 N 个有效帧、并持续稳定 routeSettleMs 后才报告为路线；
 *           之后若号码牌变成另一个数字，重新确认并稳定后路线会更新（不是上电锁死）；
 *           id=0 的帧不会清掉已经确认的路线；新一局由 vision_new_round() 清空，
 *           并丢弃进入新一局前已缓冲的旧串口字节/半帧，下一局只认新收到的帧。
 *   红绿灯：只把"连续确认的稳定绿灯"当可通行；红灯/黄灯(0)/未知/视觉掉线立即
 *           不通行。号码牌出现在画面（ID!=0）时灯色按协议不可信，视为未知。
 *           绿灯起始时刻由本模块记录，供 mission 用 vision_green_age_ms()
 *           判断是否还在安全发车窗口内。
 *
 * 调试开关（RAM 变量，调试器直接改）：
 *   g_visionCfg.simEnable = 1：不解析串口（真实字节丢弃），改为每个 10ms poll
 *   用 g_visionCfg.simId / simLight 生成一帧模拟数据。未接视觉模块时：
 *     - 改 simId=1/2/3 连续 3 个周期（30ms）、再等 routeSettleMs 后 vision_route() 生效；
 *     - 改 simLight=1/2/0/3 即可测红灯停、绿灯确认、黄灯/未知不可走。
 *   模拟的 simId 与 simLight 互相独立（真实帧仍遵守"ID!=0 灯色不可信"）；
 *   模拟绿灯没有红/黄循环，vision_green_age_ms() 在模拟模式恒返回 0，
 *   这样 FULL 流程用"恒绿"模拟也能过隧道，不会被安全窗口卡死。
 *   当前工程默认：simEnable=1、simId=1（红方岔道左转）、simLight=2（恒绿）；
 *   最后测真实模块时只把 g_visionCfg.simEnable 改回 0。
 * ============================================================ */

/* 号码牌取值 */
#define VISION_ID_NONE        0u   /* 未识别 */

/* 灯色取值 */
#define VISION_LIGHT_NONE     0u   /* 未识别（含黄灯期，视觉端不会发 3） */
#define VISION_LIGHT_RED      1u
#define VISION_LIGHT_GREEN    2u
#define VISION_LIGHT_YELLOW   3u   /* 保留：当前视觉端不产生此值 */

/* 运行时可调配置（放 RAM，调试器可改；改完立即在下一次 vision_poll 生效） */
typedef struct {
    uint8_t  simEnable;         /* 1=模拟调试（忽略串口，用 simId/simLight 造帧）；0=正常接串口 */
    uint8_t  simId;             /* 模拟号码牌 0..3 */
    uint8_t  simLight;          /* 模拟灯色 0/1/2/3：0=未知/黄灯，1=红，2=绿，3=黄 */

    uint8_t  routeConfirmFrames;/* 号码牌连续确认帧数（>=1；视觉帧率低时别调太大） */
    uint8_t  routeMissFrames;   /* 确认过程中允许连续的 id=0 帧数（防识别抖动） */
    uint16_t routeSettleMs;     /* 号码牌确认后还要持续稳定多久才报告路线（0=仅按帧数）。
                                 * 用于比赛开始号码牌随机切换：旧数字不会在切换前被立刻采用。
                                 * 实际帧率 20Hz 时，500ms 约 10 帧；可用调试器改 RAM 观察。 */
    uint8_t  greenOnFrames;     /* 连续有效帧 GREEN 才确认稳定绿灯（>=1） */
    uint8_t  greenOffFrames;    /* 稳定绿灯时连续非绿帧才撤销（>=1，防单帧毛刺；
                                 * 改 1 = 一帧非绿立即撤绿，但更容易被丢帧打断） */
    uint16_t frameTimeoutMs;    /* 多久没有有效帧算掉线（掉线立即不可通行） */
} vision_cfg_t;

/* 非 const：供调试器直接修改；不要在其他模块重复定义 */
extern vision_cfg_t g_visionCfg;

/* 初始化：清空缓冲、解析状态、路线/滤波结果（配置 g_visionCfg 不动） */
void vision_init(void);

/* 启动：vision_init + 打开 USART2 中断接收并挂第一字节；只在任务初始化时调一次 */
void vision_start(void);

/* 供 HAL_UART_RxCpltCallback / HAL_UART_ErrorCallback 在 USART2 分支调用 */
void vision_uart_rx_cplt(void);
void vision_uart_error(void);

/* 中断里调用：只把字节塞进环形缓冲，不做任何解析 */
void vision_push_byte(uint8_t b);

/* 主循环里调用（line 任务每 10ms 一次）：取空缓冲 → 解析 → 滤波 → 检查掉线 */
void vision_poll(void);

/* 新一局：清空路线/候选与灯色滤波，丢弃已缓冲的旧串口字节和解析到一半的帧
 * （保留帧计数）；line 任务每次从非 AUTO 进入 AUTO 时调用。
 * 这样上一局/上电准备阶段看到的号码牌不会在切 AUTO 后又被旧字节立刻确认回来。 */
void vision_new_round(void);

/* 读结果 */
uint8_t vision_route(void);      /* 当前稳定路线 0=未确认 1/2/3；号码牌变化后经确认窗口会更新 */
uint8_t vision_light(void);      /* 过滤后的稳定灯色 0/1/2/3；只有稳定 GREEN 才返回 GREEN */
uint8_t vision_online(void);     /* 1=frameTimeoutMs 内收到过有效帧 */

/* 调试快照用只读接口（line 任务写入 g_lineDbg） */
uint8_t  vision_raw_id(void);            /* 最近有效帧的原始号码牌 ID（掉线时保留最后值） */
uint8_t  vision_raw_light(void);         /* 最近有效帧的可信灯色（ID!=0 时为 0） */
uint8_t  vision_route_cand(void);        /* 正在确认的数字（新路线或待变更路线），0=无 */
uint8_t  vision_route_cand_frames(void); /* 该数字已连续出现的帧数 */
uint32_t vision_green_age_ms(void);      /* 稳定绿灯从首帧算起的毫秒数；非绿返回 0；
                                          * 模拟模式(simEnable=1)恒返回 0（视为刚变绿） */
uint32_t vision_frames(void);            /* 收到的有效帧总数（不涨=串口/接线问题） */
uint32_t vision_bad_frames(void);        /* CRC 错或值域非法的帧数 */

#ifdef __cplusplus
}
#endif

#endif /* __VISION_H */
