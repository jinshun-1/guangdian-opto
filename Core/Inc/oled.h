/*********************************************************************************************************************
* SSD1306 128x64 OLED 显示驱动（硬件 I2C1）—— STM32F407 HAL 移植版
*
* 用途：TFT 暂时不可用期间的显示 + 启动进度指示。屏幕上留下的最后一行 = 程序卡住的位置。
* 接线：SCL=PB9  SDA=PB8  VCC=3.3V  GND=GND
*       ⚠ 硬件 I2C 已由 CubeMX 配好（I2C1 @400kHz，PB8/PB9 复用开漏），本驱动不再管 GPIO。
*       ⚠ 开漏总线必须有上拉电阻：模块自带的 4.7k 够用；没有就外接 4.7k×2 到 3.3V，
*         否则总线永远拉不高，HAL 只会返回超时，现象是屏幕全黑。
* 注意：本驱动刻意不使用 HAL_Delay()，改用忙等延时 —— 避免"SysTick 中断没起来 → HAL_Delay
*       死等"这个故障把调试用的显示本身也一起卡死。所以 oled_init() 可以放心地放在
*       main() 里很靠前的位置（但必须在 MX_I2C1_Init() 之后）。
*********************************************************************************************************************/
#ifndef __OLED_H
#define __OLED_H

#include "main.h"

/* ---- 接线（引脚由 CubeMX 的 I2C1 配置决定，这里仅作记录）---- */
#define OLED_SCL_PORT   GPIOB
#define OLED_SCL_PIN    GPIO_PIN_9      /* PB9 -> 模块 SCL（I2C1_SCL） */
#define OLED_SDA_PORT   GPIOB
#define OLED_SDA_PIN    GPIO_PIN_8      /* PB8 -> 模块 SDA（I2C1_SDA） */

/* SSD1306 从机地址（8 位写地址，HAL 要的就是这个格式）：
   模块背面标 0x78 用这个；标 0x7A 的改成 0x7A */
#define OLED_I2C_ADDR   0x78

/* ⚠ 已改为硬件 I2C1 @400kHz，原来软件模拟用的 OLED_I2C_DELAY 微调参数作废。
   刷一页 128 字节约 2.9ms，整屏 8 页约 23ms，比原来软件模拟（实测约 264kHz）慢一倍左右；
   换来的是时序由硬件保证、不再靠忙等凑，也不会因为改 CPU 主频而变快变慢。*/

#define OLED_WIDTH      128
#define OLED_HEIGHT     64
#define OLED_PAGES      (OLED_HEIGHT / 8)   /* 8 页，页 = 行 */

#define OLED_FONT_W     6                   /* 字宽 = 5 像素字形 + 1 像素间距 */
#define OLED_ROW_MAX    8                   /* 128x64：8 行 */
#define OLED_COL_MAX    21                  /* 128 / 6 = 21 列 */

void oled_init(void);                                               /* 初始化（含上电忙等，不依赖 SysTick） */
void oled_clear(void);                                              /* 清显存（要 oled_refresh 才可见） */
void oled_refresh(void);                                            /* 把整块显存（8 页）刷到屏幕 */
void oled_refresh_pages(uint8_t first, uint8_t last);               /* 只刷指定页范围（页=行），用于主循环里降开销 */
void oled_clear_row(uint8_t row);                                   /* 清空整行显存（刷数值前先擦） */
void oled_show_string(uint8_t row, uint8_t col, const char *str);   /* row 0~7, col 0~20 */
void oled_show_int(uint8_t row, uint8_t col, int32_t num);          /* 行内显示十进制整数 */

#endif
