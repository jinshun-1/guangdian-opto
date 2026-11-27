# 光电象棋对抗车

> 第十五届全国大学生光电设计竞赛 · 赛题 1「智能车光电象棋对抗」
> STM32F407VET6 · STM32CubeMX + CMake + arm-none-eabi-gcc · 裸机无 RTOS

麦轮小车靠车载视觉识别棋子，用「双杆围栏推板」把己方棋子精准推入己方球门区计分。
120 秒双车对抗，全程自主。

```
抽签选边 → 摆进发车区 → 按 PC3 → 静止 1 秒（陀螺标定）→ 全自动
自动流程：找棋 → 横移对准 → 收集 3 枚 → 合拢成围栏 → 推入球门 → 计数归零 → 继续
```

## 设计要点

- **两级调度**：中断只搬字节，主循环解析 + 决策，融合定位独占 TIM6 中断。
- **四路串口同一套骨架**：RXNE 中断 → 1 KB 环形缓冲 → 主循环按报文状态机解析。
- **定位 100 Hz 固定 dt**：光流 + 编码器 + IMU 三源互补，跑在硬件定时器里，
  不受主循环刷屏抖动影响。
- **只推不夹**：双杆围栏留 67 mm 以上间隙，棋子全程贴地滑动（赛题合规要求）。

## 硬件

| 部件 | 型号 | 接口 |
|---|---|---|
| 主控 | STM32F407VET6（LQFP100，168 MHz，512 KB Flash） | — |
| 底盘 | 4×520 电机 + 4×75 mm 麦克纳姆轮 | — |
| 电机驱动板 | STM32F103RCT6 驱动板（轮速闭环） | USART2 |
| 光流 | 优象 UP-F7-QX01 | USART1 |
| IMU | 维特智能 JY901（10 轴） | USART3 |
| 视觉 | K230（YOLO 棋子检测） | UART5 |
| 执行机构 | 2×MG90S「双杆围栏推板」 | TIM2 CH1/CH2 |
| 显示 | SSD1306 128×64 OLED | I2C1 |
| 输入 | 轻触按键 ×2（抽签） | PC1 / PC3 |

## 引脚分配

| 功能 | 引脚 | 参数 |
|---|---|---|
| F103 驱动板 | PA2 TX / PA3 RX | 115200 8N1，TX 走 DMA1 Stream6 |
| 光流 | PA9 TX / PA10 RX | 115200 8N1 |
| IMU | PC10 TX / PC11 RX | 115200 8N1 |
| K230 视觉 | PC12 TX / PD2 RX | 115200 8N1 |
| 舵机 左 / 右 | PA15 / PB3 | TIM2 PWM，50 Hz，CCR = 脉宽 µs |
| OLED | PB8 SCL / PB9 SDA | I2C1，400 kHz，地址 0x78 |
| 按键 | PC1 切换 / PC3 确认 | 上拉输入，按下接地 |
| 调试 | PA13 / PA14 | **SWD**（PA15/PB3 让给 TIM2，JTAG 不可用） |

> ⚠ I2C 是开漏总线，OLED 模块必须带 4.7 kΩ 上拉电阻，芯片内部 40 kΩ 撑不住 400 kHz。
> ⚠ 所有外设必须共地，舵机单独供电。

## 构建

需要 CMake ≥ 3.22、Ninja、arm-none-eabi-gcc（推荐直接装 **STM32CubeCLT**，一条包带齐），
以及 STM32Cube FW_F4 V1.28.3。

```bash
cmake --preset Release
cmake --build --preset Release
```

产物在 `build/Release/`：`opto.elf`、`opto.hex`、`opto.bin`、`opto.map`。
用 STM32CubeProgrammer 或 ST-LINK Utility 烧 `opto.hex`。

> 烧 **Release**（`-Os`）。Debug 是 `-O0`，浮点融合慢好几倍，只用来挂调试器单步。

改硬件配置：打开 `opto.ioc` → 修改 → Generate Code。`.ioc` 是硬件的唯一真源。

## 目录结构

```
Core/Src, Core/Inc     应用层（迁移过来的业务代码，见下表）
Drivers/               STM32 HAL + CMSIS（V1.28.3，只保留用到的）
cmake/                 工具链 + CubeMX 生成的子工程
opto.ioc               CubeMX 工程
CMakeLists.txt         根构建脚本（应用源文件列表在这里加）
docs/                  架构说明与交接文档
```

| 模块 | 职责 |
|---|---|
| `main.c` | 启动顺序 + 主循环 |
| `robot_state.c` | 状态机（IDLE/SEEK/ALIGN/PUSH）、菜单、导航控制律 |
| `nav_ekf.c` | 光流+编码器+IMU 融合定位，TIM6 中断 100 Hz |
| `mecanum.c` | 麦克纳姆轮正/逆运动学（纯数学） |
| `f103_uart.c` | F103 驱动板：`$spd` 下发 + `$MAll` 编码器上报 |
| `optical_flow.c` | UP-F7 光流 14 字节定长帧解析 |
| `imu10.c` | JY901 11 字节帧解析 + 配置指令 |
| `vision.c` | K230 行协议解析（棋子红白 + 像素坐标） |
| `motor.c` / `servo.c` | 四轮速度下发 / 双杆舵机 PWM |
| `oled.c` / `font.c` | SSD1306 帧缓冲驱动 + 16×16 中文字库 |
| `uart_ring.h` | 环形缓冲，header-only，四路串口共用 |

## 文档

- [架构说明](docs/ARCHITECTURE.md) —— 分层依赖、中断归属、数据流、时序预算、已知问题
- [交接文档](docs/HANDOVER.md) —— 接线、构建烧录、**标定清单**、上车检查、故障排查

## 已知限制

1. `pixel_to_world()` 是占位实现（线性近似，未标单应性矩阵 H），
   视觉给的世界坐标只有粗略量级——这是当前最大的精度瓶颈。
2. 收集确认按时间计数，没有视觉确认棋子真的进了双杆。
3. 无卡住检测、无攻防策略。
4. `vision_settle_line()` 占 424 字节栈（总栈 1024 B），余量偏紧。

## 许可

STM32 HAL 驱动版权归 STMicroelectronics（见 `Drivers/` 下的 LICENSE）。
