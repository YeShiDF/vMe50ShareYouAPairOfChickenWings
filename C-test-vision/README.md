# 视觉串口接收模块（vision.h / vision.c）

MaixCAM 视觉模块 → STM32 的串口对接。本模块只做一件事：
**把 USART2 上收到的 6 字节协议帧，解析成三个结论（路线 / 灯色 / 在线）。**

- 协议：视觉协议 v1.1，`AA 55 02 ID LIGHT CRC8`，6 字节，115200 8N1，视觉端 20Hz 发送
- 依赖：USART2（PA2=TX，PA3=RX）、HAL 库、`HAL_GetTick()`
- 文件：`vision.h`（声明 + 常量）、`vision.c`（实现）
- **不依赖 debug_uart**，`debug_uart.h/.c` 是调试打印用的，不用一起拷

---

## 一、接线

| MaixCAM | 车板 H2 孔位 | STM32 引脚 | 是否必须 |
|---|---|---|---|
| A19（UART1_TX） | 第 9 孔 USART2_RX | PA3 | **必须** |
| GND | 第 12 孔 GND | — | **必须共地** |
| VBUS（5V） | 第 11 孔 5V | — | 可选（也可单独供电） |
| — | 第 10 孔 USART2_TX | PA2 | 本阶段用不到 |

> 第 10 孔是 PA2（STM32 发 → 视觉收），本协议是单向的，可以不接。

## 二、CubeMX 要求

- USART2：Mode = Asynchronous，115200，8 数据位，无校验，1 停止位，Flow Control None
- NVIC：勾选 USART2 global interrupt（必须！否则收不到数据）
- 引脚：PA2 = USART2_TX，PA3 = USART2_RX

## 三、接入步骤（4 步）

**1. 把 `vision.c` 加进 CMakeLists.txt**

```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/vision.c
)
```

**2. 在 `stm32f1xx_it.c` 里改 USART2 中断入口**

```c
#include "vision.h"

void USART2_IRQHandler(void)
{
    vision_irq_handler();     /* 原来的 HAL_UART_IRQHandler(&huart2) 换成这行 */
}
```

**3. 在 `main.c` 里接上两个调用**

```c
#include "vision.h"

/* 初始化外设之后，调用一次 */
vision_init();

while (1)
{
    vision_poll();            /* 主循环每一圈都要调，别漏 */
    /* ... 用下面的三个函数取结果 ... */
}
```

**4. 不要再用 HAL 的方式收 USART2**

不要再调用 `HAL_UART_Receive_IT(&huart2, &rx_byte, 1)`，
也不要再写 `HAL_UART_RxCpltCallback` 往 vision 里塞字节。
新驱动在 `vision_init()` 里自己打开了 USART2 的接收中断，字节由 `vision_irq_handler()` 收进环形缓冲，
主循环 `vision_poll()` 里再解析。两条路同时开会重复收字节。

## 四、API 怎么用

| 函数 | 返回 | 什么时候用 |
|---|---|---|
| `void vision_init(void);` | — | 开机调一次（外设初始化之后） |
| `void vision_poll(void);` | — | 主循环每圈调一次 |
| `uint8_t vision_route(void);` | 0=未锁存，1/2/3=路线 | 读路线 |
| `uint8_t vision_light(void);` | 0=未识别，1=红，2=绿，3=黄 | 读灯色 |
| `uint8_t vision_online(void);` | 1=200ms 内收到过有效帧 | 判断视觉是否在线 |

### 三个结论的规则

- **route**：第一次读到非 0 的 ID 就锁存，之后**不再变**（号码牌离开画面时视觉端会发 0，不能跟着变回 0）。
  要重新锁存只能复位单片机。
- **light**：只在 `ID == 0` 的帧里更新（视觉端在识别号码牌时会把 light 强制发 0，那时的 0 不是"灯灭了"）。
- **online**：超过 200ms 没收到有效帧就变 0，同时 light 清零。收到有效帧就回到 1。

### 典型调用

```c
#include "vision.h"

vision_init();

while (1)
{
    vision_poll();

    if (!vision_online())      { /* 视觉掉线：停车 */ }
    uint8_t r = vision_route();
    if (r != 0)                { /* 路线已锁存：1 靠近建筑区 / 2 中间 / 3 靠近中轴线 */ }
    if (vision_light() == VISION_LIGHT_GREEN) { /* 绿灯，可以进隧道 */ }
}
```

## 五、协议速查

帧格式（固定 6 字节）：

| 偏移 | 字段 | 取值 |
|---|---|---|
| 0 | 帧头 1 | 0xAA |
| 1 | 帧头 2 | 0x55 |
| 2 | LEN | 0x02（后面数据字节数） |
| 3 | ID | 0=未识别，1=靠近建筑区，2=中间，3=靠近中轴线 |
| 4 | LIGHT | 0=未识别，1=红，2=绿，3=黄 |
| 5 | CRC8 | 对 LEN、ID、LIGHT 三个字节计算 |

CRC8 参数：poly 0x07，init 0x00，不反射，xorout 0。

常用帧：

| 场景 | 完整字节 |
|---|---|
| 号码牌 1 + 红灯 | `AA 55 02 01 01 C4` |
| 号码牌 2 + 绿灯 | `AA 55 02 02 02 F2` |
| 号码牌 3 + 黄灯 | `AA 55 02 03 03 E0` |
| 号码牌 1 + 灯未识别 | `AA 55 02 01 00 C3` |
| 两者均未识别 | `AA 55 02 00 00 D6` |

## 六、调试用函数（可选）

```c
uint32_t vision_rx_bytes(void);     /* 收到的原始字节数 */
uint32_t vision_rx_frames(void);    /* 解析成功的帧数 */
uint32_t vision_rx_errors(void);    /* CRC 校验失败的帧数 */
uint16_t vision_raw_snapshot(uint8_t *out, uint16_t max);  /* 最近最多 16 个原始字节 */
```

可以用 `printf` 打到调试口看，不用也可以不调。

## 七、注意事项

- 本模块**写死了 USART2**（代码里直接访问 `USART2->SR/DR/CR1`，并把 PA3 设成上拉输入），
  如果换串口，要改 `vision.c` 里 `vision_init()` 和 `vision_irq_handler()` 的寄存器访问。
- `vision_init()` 会把 PA3 设为内部上拉：这样线没接/对面没发时线上是高电平，
  不会把悬空噪声当数据收进来。
- 主循环 `vision_poll()` 必须经常调（至少每 200ms 调一次，建议每圈都调）。
