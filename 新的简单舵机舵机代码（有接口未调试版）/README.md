# 新的简单舵机舵机代码（有接口未调试版）

STM32F103RCT6 + 四路总线舵机（USART3 半双工，PB10）。只用几个函数把「命令码」变成「舵机动作」，
没有点动状态机、没有超时、没有多段插补——接口留好了，实物还没联调。

## 状态

- 能编译、能链接：FLASH 10260 B（3.91%），RAM 2176 B（4.43%）
- 队列 / 分发表 / 舵机帧 三层已写完
- **没有接实物调试过**，之前的临时上电自测段已从代码里删除
- 串口收包与校验归遥控解析层（队友），本工程只认已经校验过的命令码

## 对外接口

| 函数 | 位置 | 说明 |
|---|---|---|
| `void App_Init(UART_HandleTypeDef *huart)` | Core/Src/app.c | 绑定舵机总线、清空队列。必须在 `MX_USART3_UART_Init()` 之后调用 |
| `void App_Loop(void)` | Core/Src/app.c | 主循环里反复调用：取队列 → 翻译成动作 → 发帧 |
| `int CmdQueue_Push(cmd_queue_t *q, uint8_t code)` | Core/Src/cmd_queue.c | 0 = 成功，-1 = 满。**全工程只能有一处调用** |
| `int CmdQueue_Pop(cmd_queue_t *q, uint8_t *code)` | Core/Src/cmd_queue.c | 0 = 取到，-1 = 空 |
| `uint8_t CmdQueue_Count(cmd_queue_t *q)` | Core/Src/cmd_queue.c | 当前条数 |
| `void CmdQueue_Clear(cmd_queue_t *q)` | Core/Src/cmd_queue.c | 清空 |
| `cmd_queue_t *CmdQueue_Handle(void)` | Core/Src/cmd_queue.c | 取队列句柄 |
| `void Servo_Init(UART_HandleTypeDef *huart)` | Core/Src/servo.c | 记下总线句柄 |
| `void Servo_Move(uint8_t id, uint16_t pwm, uint16_t ms)` | Core/Src/servo.c | 发 `#001P1500T1000!`，pwm 夹在 500~2500 |

遥控那一层只要一句：

```c
CmdQueue_Push(CmdQueue_Handle(), code);
```

## 命令码

| 码 | 动作 | 码 | 动作 |
|---|---|---|---|
| 00 | 松开 | 06 | 肘收 |
| 01 | 底座左 | 07 | 爪开 |
| 02 | 底座右 | 08 | 爪合 |
| 03 | 肩抬 | 09 | 回中位 |
| 04 | 肩压 | 0A | 收拢 |
| 05 | 肘伸 | | |

单发一次转 2°，按住由上游每 20 ms 重发一次。

## 接线

- 舵机总线：USART3，PB10，115200 8N1，半双工单线，4.7 kΩ 上拉
- 舵机 ID 1~4：底座 / 肩 / 肘 / 爪
- 遥控串口：UART5（PC12 / PD2），由队友负责解析

## 编译与烧录

```bat
flash.bat
```

先 `ninja -C build\Debug`，再用 openocd 烧 `build\Debug\new_error.elf`。
需要 arm-none-eabi-gcc 13.3 在系统 PATH 里。

## 目录

```
Core/Inc/      app.h  cmd_queue.h  servo.h  uart.h  main.h
Core/Src/      app.c  cmd_queue.c  servo.c  uart.c  main.c
cmake/         CubeMX 生成的 CMake 工具链与源文件列表
Drivers/       CMSIS + STM32F1xx HAL
```
