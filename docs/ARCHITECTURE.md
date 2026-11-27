# 工程结构说明（ARCHITECTURE）

> 适用版本：CubeMX + CMake 移植版（2026-11-27）
> 用途：说清"现在是什么结构、为什么这么分"。改代码前先读第 2 节和第 6 节。
> 交接/标定相关内容见 [HANDOVER.md](HANDOVER.md)。

## 1. 工程概览

| 项 | 值 |
|---|---|
| MCU | STM32F407VET6，LQFP100，512 KB Flash / 128 KB RAM + 64 KB CCM |
| 主频 | 168 MHz（HSI 16 MHz → PLL M=8 / N=168 / P=2，**未使用外部晶振**） |
| 总线 | HCLK 168 / APB1 42（定时器 84）/ APB2 84 |
| 工具链 | CMake ≥ 3.22 + Ninja + arm-none-eabi-gcc（实测 GCC 13.3 / STM32CubeCLT 1.18） |
| 固件包 | STM32Cube FW_F4 V1.28.3 |
| 配置工具 | STM32CubeMX 6.17，`opto.ioc` 是**唯一硬件真源** |
| C 标准 | C11（CubeMX CMake 模板要求） |
| 调度模型 | 裸机、无 RTOS。中断做实时收发，主循环做解析与决策，TIM6 中断做定位 |
| 优化 | Debug `-O0 -g3`；Release `-Os -g0`（烧录用 Release） |
| 占用 | Release：FLASH 25.6 KB / 512 KB，RAM 8.2 KB / 128 KB |

## 2. 分层与依赖

```
应用层      main.c                启动顺序 + 主循环（只调 robot_state_task）
              │
决策层      robot_state.c         状态机 / 菜单 / 导航控制律 / 像素→世界
              │
定位层      nav_ekf.c             光流+编码器+IMU 融合，跑在 TIM6 中断里
            mecanum.c             麦轮正/逆运动学（纯数学，无硬件依赖）
              │
数据服务    uart_ring.h           环形缓冲，header-only，四路串口共用
            f103_uart.c           USART2  双向（发 $spd，收 $MAll）
            optical_flow.c        USART1  只收（UP-F7 光流）
            imu10.c               USART3  收发（JY901，配置指令偶发）
            vision.c              UART5   只收（K230 棋子检测）
              │
驱动层      oled.c / font.c       SSD1306，帧缓冲 + 脏页刷新；16×16 中文字库
            servo.c               TIM2 CH1/CH2 双路 PWM（双杆围栏）
            motor.c               四轮速度缓存 + 合成一条 $spd
              │
硬件        CubeMX 生成的 HAL 初始化（gpio/usart/i2c/tim/dma）+ CMSIS
```

### 依赖规则

1. **驱动层不回调应用层**。串口驱动只负责"把字节搬进环形缓冲 + 解出结构体"，
   不决定什么时候用这些数据。
2. **外设初始化归 CubeMX**。驱动的 `*_init()` 只做 CubeMX 不管的事
   （开 NVIC、开 RXNE 中断、启动定时器），不再自己配 GPIO 和波特率。
3. **决策层不直接写外设寄存器**，一律经 `motor.c` / `servo.c` 的接口。
4. **定位层不认识视觉和状态机**，只吃光流/编码器/IMU 三路原始量。
5. **`mecanum.c` 不包含任何 HAL 头**，可以拿到 PC 上单测。

## 3. 硬件资源映射

配置全在 `opto.ioc` 里，改引脚改它、重新生成即可；下表是当前结果。

| 功能 | 外设 | 引脚 | 参数 |
|---|---|---|---|
| F103 驱动板 | USART2 | PA2 TX / PA3 RX | 115200 8N1，TX 走 DMA1 Stream6 Ch4 |
| 光流 UP-F7 | USART1 | PA9 TX / PA10 RX | 115200 8N1，实际只接 RX |
| 10 轴 IMU | USART3 | PC10 TX / PC11 RX | 115200 8N1 |
| K230 视觉 | UART5 | PC12 TX / PD2 RX | 115200 8N1 |
| 舵机左杆 | TIM2_CH1 | PA15 | 50 Hz，PSC 83 / ARR 19999，CCR 单位 µs |
| 舵机右杆 | TIM2_CH2 | PB3 | 同上 |
| 定位节拍 | TIM6 | — | PSC 8399 / ARR 99 → 100 Hz 更新中断 |
| OLED | I2C1 | PB8 SCL / PB9 SDA | 400 kHz，7 位地址 0x78 |
| 抽签按键 | GPIO | PC1 / PC2 / PC3 | 上拉输入，按下接地；PC2 预留未用 |
| 调试 | SYS | PA13 SWDIO / PA14 SWCLK | Serial Wire（**非 JTAG**） |

> ⚠ PA15 / PB3 原本是 JTDI / JTDO，让给 TIM2 之后 JTAG 不可用，但 **SWD 照常下载调试**。
> ⚠ I2C1 是开漏总线，**必须有上拉电阻**（模块自带 4.7 kΩ 即可），芯片内部 40 kΩ 顶不住 400 kHz。

## 4. 启动顺序

`main.c` 里分两段：CubeMX 生成的 `MX_*_Init()`，和 `USER CODE BEGIN 2` 里的应用初始化。

```c
HAL_Init();                 // SysTick 时基、NVIC 分组 4
SystemClock_Config();       // HSI → 168 MHz
MX_GPIO_Init();
MX_DMA_Init();              // 必须在 MX_USART2_UART_Init 之前
MX_USART1_UART_Init();
MX_USART2_UART_Init();      // 里面会 __HAL_LINKDMA 到 huart2.hdmatx
MX_I2C1_Init();
MX_TIM2_Init();             // 只配置，不启动
MX_TIM6_Init();             // 只配置，不启动
MX_UART5_Init();
MX_USART3_UART_Init();
```

之后是应用初始化，**顺序有依赖，不要随意调换**：

| 顺序 | 调用 | 依赖 / 原因 |
|---|---|---|
| 1 | `oled_init()` | 依赖 `MX_I2C1_Init()`；放最前面便于排查后面卡在哪 |
| 2 | `f103_uart_init()` | 开 RXNE + NVIC，依赖 `MX_USART2_UART_Init()` |
| 3 | `f103_send_upload()` | 发 `$upload:1,0,0#` 开启编码器上报；必须在 uart 初始化之后 |
| 4 | `optflow_init()` | 依赖 `MX_USART1_UART_Init()` |
| 5 | `imu10_init()` | 依赖 `MX_USART3_UART_Init()` |
| 6 | `vision_init()` | 依赖 `MX_UART5_Init()` |
| 7 | `motor_init()` | 发一次零速度刹车，会用到第 2 步的串口 |
| 8 | `servo_init()` | 依赖 `MX_TIM2_Init()`，内部 `HAL_TIM_PWM_Start` 启动两路 |
| 9 | `robot_state_init()` | 进 IDLE 菜单；此时所有输入输出已就绪 |

`nav_ekf` 的 TIM6 **不在启动时开启**，而是等 PC3 确认阵营后才由 `nav_ekf_init()`
启动——因为开中断的同时就开始 1 秒陀螺零偏标定，必须等裁判发令、车静止。

## 5. 运行时数据流

### 5.1 统一模式：中断入环 → 主循环解析

四路串口共用同一套结构，区别只在报文格式：

```
设备 ──115200──► USARTx_IRQHandler ──uart_ring_push──► 环形缓冲（1 KB）
                                                          │
主循环 robot_state_task()                                  ▼
   ├─ f103_uart_process()    ──► f103_mall[4]（四轮累计编码器）
   ├─ vision_process()       ──► vision_pieces[] / vision_count
   ├─ optflow_process()      ──► 累加 s_acc_dx/dy（μs）
   └─ imu10_process()        ──► imu10_gyro[] / imu10_euler[] / imu10_mag[]
                                        │
TIM6 中断 100 Hz                        ▼
   nav_ekf_step() ──► [x, y, yaw] ──► robot_state 状态机 ──► chassis_drive()
                                                              │
                                                    mecanum_inverse()
                                                              ▼
                                                    motor_flush() ──► $spd
                                                              │
                                                    HAL_UART_Transmit_DMA
```

**为什么 ISR 不解析**：115200 下每 87 μs 就来一个字节，四个口同时来就是每 22 μs 一次中断。
在 ISR 里跑状态机/atoi 会把中断执行时间从几十周期拉到几百周期，直接挤掉 TIM6 的定位节拍。
现在 ISR 只有三件事：清 TC、读 DR 入环、清 ORE。

### 5.2 各链路细节

**F103 驱动板（USART2）** —— 唯一双向的口。

- 下发 `$spd:m1,m2,m3,m4#`，速度 -1000~1000（mm/s），超限夹边界。
- 上收 `$MAll:a,b,c,d#`（累计编码器）与 `$MTEP` / `$MSPD`（识别后直接丢弃）。
- 发送**只走 DMA**，且"忙则丢弃"：`if (huart2.gState != READY) { f103_tx_drop++; return; }`。
  `$spd` 是周期指令，排队会让延迟累积，不如丢帧。
- 通道映射：`m1=左前FL m2=左后RL m3=右前FR m4=右后RR`（注意 m2/m3 是交错的）。

**光流（USART1）** —— 14 字节定长帧：`0xFE 0xFE | dx(2) | dy(2) | t(2) | ... | XOR | 0xAA`。
解出的积分量按 `dx_mm = dx_raw / 10000 × 离地高度` 换算。
累加值供 TIM6 消费，累加处用临界区保护（`__disable_irq`），因为消费在中断里发生。

**IMU（USART3）** —— JY901 协议，11 字节定长：`0x55 | TYPE | 8 数据 | SUM`。
只取三类帧：角速度、欧拉角、磁力计。收数时同步累加校验和，收完直接比对，不回扫。
模块必须用上位机预配置成 115200 / 200 Hz / RSW=0x1E / 9 轴算法（详见 HANDOVER）。

**K230（UART5）** —— 行协议：`$P,seq,n,side1,cx1,cy1,...*XOR\n`。
`side` 0=红 1=白，`cx/cy` 是 1920×1080 像素坐标。XOR 覆盖 `$` 之后 `*` 之前的所有字节。
没检测到棋子也要发 `n=0` 的帧保持心跳，主循环靠 `vision_online()`（1 秒内有帧）判在线。

### 5.3 定位融合（TIM6，100 Hz，dt 固定 10 ms）

`nav_ekf_step()` 的八个步骤：

| 步骤 | 做法 | 参数 |
|---|---|---|
| 航向 | 陀螺积分为主；检测到转弯时切编码器差速 | `NAV_ALPHA_STRAIGHT=1.0` / `NAV_ALPHA_TURN=0.0`，阈值 `0.1 rad/s` |
| 磁力计 | **不直接修航向，而是修陀螺零偏**（低通，避免把磁干扰注入姿态） | 增益 `5e-4`，10 Hz，车速 >150 mm/s 时暂停 |
| 位移 | 光流为主、编码器兜底；转弯时光流降权 | `NAV_FLOW_WEIGHT=0.8` / 转弯 `0.3` |
| 静止 | ZUPT：位移增量 <0.5 mm 且角速度 <0.02 rad/s 连续 10 拍 → 冻结位置 | — |
| 积分 | 中点法（用 `θ + Δθ/2`） | — |
| 标定 | 上电后 100 拍（1 s）取陀螺均值；标准差 >0.005 判"车在动"并重来 | `NAV_CALIB_SAMPLES` |

> 关键设计：融合跑在**硬件定时器中断**里，`dt` 是写死的 10 ms。
> 早期版本放在主循环，OLED 刷一次屏 70 ms，EKF 的 dt 就跟着变 70 ms，积分直接发散。

### 5.4 状态机（robot_state）

```
IDLE（抽签菜单，PC1 切换红/蓝，PC3 确认）
  ├─ 确认 → nav_ekf_init(起点) → 启动 TIM6 → 1 s 零偏标定（车必须静止）
  ▼
SEEK    视觉挑「离己方球门最近」的己方棋 → 航向优先导航过去
  │      没有目标就原地慢转扫视；标定未完成时停车等待
  ▼ 距离 ≤ 150 mm
ALIGN   双杆张开，用像素 cx 做横移闭环，慢速前进让棋进入双杆之间
  ├─ 未收满 COLLECT_TARGET(3) → 回 SEEK（双杆半开）
  ▼ 收满
PUSH    双杆合拢成围栏，对准球门 Y 中心 ±150 mm，正面直推
  └─ 推入 → 计数归零 → 回 SEEK（双杆张开）
```

控制律：航向误差 >0.1 rad 先原地转（P=3.0 + 角速度阻尼 D=0.2），
对准后直行，接近目标 30 cm 内按距离线性减速，下限 100 mm/s。

## 6. 中断与优先级

NVIC 分组 4（4 位抢占、0 位子优先级），数字越小越优先。

| 中断 | 抢占优先级 | 处理函数位置 | 谁使能 | 作用 |
|---|---|---|---|---|
| TIM6_DAC | **2** | `nav_ekf.c` | `nav_ekf_timer_start()` | 100 Hz 融合，最高优先级 |
| USART1 | 3 | `optical_flow.c` | `optflow_init()` | 光流入环 |
| USART2 | 3 | `f103_uart.c` | `f103_uart_init()` | 编码器入环 + DMA 发送 TC 收尾 |
| USART3 | 3 | `imu10.c` | `imu10_init()` | IMU 入环 |
| UART5 | 3 | `vision.c` | `vision_init()` | 视觉入环 |
| DMA1_Stream6 | 3 | `stm32f4xx_it.c`（CubeMX 生成） | `dma.c` | USART2_TX 发送完成 |
| SysTick | 15 | `stm32f4xx_it.c` | HAL | `HAL_GetTick()` 时基 |

**中断归属规则**（CubeMX 里配的和代码里开的必须对得上）：

- 四个串口的**全局中断在 CubeMX 里全部不勾**，由各驱动自己
  `HAL_NVIC_SetPriority/EnableIRQ`。因为这些 ISR 是手写的，不走 `HAL_UART_IRQHandler`
  （RXNE 直接塞环形缓冲）；如果 CubeMX 生成同名函数，会直接重复定义。
- **TIM6 全局中断同样不勾**，`nav_ekf.c` 里有自己的 `TIM6_DAC_IRQHandler`。
- **DMA1 Stream6 中断勾上**，CubeMX 生成标准 `HAL_DMA_IRQHandler(&hdma_usart2_tx)`，
  驱动里不再重复定义。

> ⚠ USART2 的 TC 必须在 ISR 里处理，否则是中断风暴：`HAL_UART_Transmit_DMA` 的流程是
> "DMA 完成 → 打开 TCIE → 等 TC 置位 → 由 ISR 清标志、关 TCIE、把 `gState` 恢复 READY"。
> 不处理 TC 的话标志永远置位、TCIE 一直开着，NVIC 反复进中断，主程序被完全饿死。

## 7. 共享状态所有权

只列跨模块可见的，文件内 `static` 不计。

| 模块 | 变量 | 写者 | 读者 |
|---|---|---|---|
| `f103_uart` | `f103_mall[4]`、`f103_mall_count` | 主循环解析 | `nav_ekf`（TIM6 中断） |
| `f103_uart` | `f103_rx_bytes`、`f103_last_line` | USART2 ISR | 调试器 |
| `optical_flow` | `optflow_dx_raw/dy_raw/valid`、`frame_count` | 主循环解析 | `nav_ekf` |
| `optical_flow` | `s_acc_dx/dy/t_us` | 主循环（临界区） | `nav_ekf` 中断消费 |
| `imu10` | `imu10_gyro[]`、`imu10_euler[]`、`imu10_mag[]` | USART3 ISR 入环 / 主循环解析 | `nav_ekf` |
| `vision` | `vision_pieces[]`、`vision_count` | 主循环解析 | `robot_state` |
| `nav_ekf` | `s_x/s_y/s_yaw` | TIM6 中断 | `robot_state` 主循环 |
| `nav_ekf` | `s_gyro_bias`、`s_calibrated` | TIM6 中断 | 主循环（`nav_ekf_calibrated()`） |
| `servo` | `TIM2->CCR1/CCR2` | 主循环 | 硬件 |
| `robot_state` | `s_state`、`s_team`、`s_collect_cnt` | 主循环 | 主循环 |

约定：**跨上下文（中断/主循环）共享的变量一律 `volatile`**；
读-改-写跨上下文时用临界区（目前只有光流累加一处）。

## 8. 时序预算

| 任务 | 周期 | 实际耗时 | 说明 |
|---|---|---|---|
| 主循环 | 无固定周期 | 约 1~12 ms | 解析四路 + 状态机 + OLED（刷屏那一圈最慢） |
| TIM6 融合 | 10 ms | 约 60 μs | 优先级最高，不受主循环影响 |
| 四路串口接收 | 事件驱动 | ISR 约 55 周期/字节 | 四路满载 46 kB/s 时约 1.5% CPU |
| 主循环解包 | 每圈 | 约 45 周期/字节 | 满载再加 1.2% |
| OLED 状态页 | 200 ms | 约 17 ms（6 页有变化） | 400 kHz；菜单是静态帧，脏页比对后**发 0 字节** |
| K230 视觉 | 30~40 fps | — | 30~60 字节/帧 |
| IMU | 200 Hz | — | 11 字节/帧 |
| F103 编码器 | ~100 Hz | — | 约 30 字节/帧 |

## 9. 命名与新增模块约定

- 函数：`module_verb_noun()`，小写下划线。初始化 `module_init()`，
  周期调用 `module_task()` / `module_step()`，取值 `module_get_xxx()`。
- 串口接收一律用 `Core/Inc/uart_ring.h`，不要自己再抄一份读写指针。
  容量必须是 2 的幂（内部用 `& mask`）；各驱动有编译期 `#if` 检查。
- `main.c` 只保留 CubeMX 生成段和 `USER CODE` 段里的初始化/主循环调用，
  新功能不要往 `main()` 里堆。
- 新增源文件要加进**根** `CMakeLists.txt` 的 `target_sources()`。
  ⚠ 不要加到 `cmake/stm32cubemx/CMakeLists.txt`——那个文件每次 CubeMX 生成都会被覆盖，
  根 `CMakeLists.txt` 只在第一次生成，之后归你管。
- 新增外设请在 CubeMX 里配（让 `.ioc` 保持唯一真源），不要在驱动里手写 GPIO 初始化。

## 10. 已知问题

按影响排序。

1. **`pixel_to_world()` 是占位实现**（`robot_state.c`）。
   现在假设相机正俯视、像素与地面线性对应（1 px ≈ 2 mm、前向固定 0.3 m），
   没考虑镜头畸变。结果是视觉给的世界坐标只有粗略量级，SEEK 只能"大致朝那个方向走"。
   要做准必须现场标单应性矩阵 H（≥4 组对应点），替换这个函数。**这是精度瓶颈的头号原因。**
2. **`vision_settle_line()` 占 424 字节栈**（`char *tokens[30×3+3]`）。
   调用链 `main(8) → robot_state_task(104) → vision_process(16) → settle(424)` 合计 552 B；
   TIM6 中断若此刻打进来再加约 136 B，峰值约 690 B，而栈只有 1024 B。
   目前没溢出，但余量只有 330 B。改法：改成边走边解析不存 tokens，或把
   `VISION_MAX_PIECES` 从 30 降到 12。
3. **收集确认靠软件计数**：`ALIGN` 里前进固定时间就 `+1`，没有视觉确认棋真的进了双杆。
   误判会导致 PUSH 时杆间是空的。
4. **没有卡住检测**：下发速度大但位移小不会触发脱困动作。
5. **没有攻防策略**：不避让对方车，不防守己方球门。
6. **OLED 首帧仍是整屏 23 ms**：`OLED_ShowFrame()` 已经做了逐页脏检测，
   菜单这类静态画面刷新后是 0 开销，但每次**换页**（菜单→状态页）第一帧仍要发全文。
   状态页按 5 Hz 刷新，单次约 17 ms。如果实测主循环发涩，可把状态页再降到 2 Hz。
7. **三个未使用告警**：`enter_idle()`、`s_btn2_last`（PC2 本就没接功能）、
   `s_tx_len`（f103）。都是历史遗留，不影响运行。
8. **`f103_last_line` 无读者**：每行都拷贝一份原文给调试器 Watch 用，代码里没人读。
9. **`PA6` 未配置**：原 VL53L0X 的 XSHUT，现工程里已彻底移除，
   如果那颗传感器还焊在板上，需要在 CubeMX 里配成开漏输出低把它摁在复位态。
