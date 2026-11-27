/*********************************************************************************************************************
* F103 驱动板串口通信驱动 —— USART2（PA2=TX / PA3=RX，115200 8N1）
*
* 职责：与下层 STM32F103RCT6 电机驱动板通信。
*   · F407 → F103：`$upload:1,0,0#`（上电开启 $MAll 上报）、`$spd:a,b,c,d#`（四轮速度指令）
*   · F103 → F407：`$MAll:a,b,c,d#`（累计编码器）、`$MTEP:a,b,c,d#`（周期增量，丢弃）、
*                  `$MSPD:a,b,c,d#`（轮速 mm/s，当前不用于闭环，丢弃）
*
* 协议要点（F103 侧，无校验和）：
*   · 帧头 $，帧尾 #，中间 "TYPE:data"，大小写不敏感
*   · 有效通道：a = M1 = 左轮，c = M3 = 右轮；b(M2)/d(M4) 忽略
*   · $spd 速度范围 -1000~1000（超出无效）
*
* 底层：RXNE 中断接收（逐字节入环形缓冲）+ DMA 发送（非阻塞，禁止 HAL_UART_Transmit 阻塞版）。
*       帧解析在主循环里做（f103_uart_process），ISR 只做入环。
*********************************************************************************************************************/
#ifndef __F103_UART_H
#define __F103_UART_H

#include "main.h"

/* ---- 接线（要改脚位改这里）---- */
#define F103_UART_TX_PORT    GPIOA
#define F103_UART_TX_PIN     GPIO_PIN_2      /* PA2 = USART2_TX -> F103 的 RX */
#define F103_UART_RX_PORT    GPIOA
#define F103_UART_RX_PIN     GPIO_PIN_3      /* PA3 = USART2_RX <- F103 的 TX */

#define F103_UART_BAUD       115200u
#define F103_UART_RX_BUF_SIZE 1024u          /* 环形接收缓冲，必须是 2 的幂 */
#define F103_LINE_MAX        64u             /* 一行报文最大长度 */

/* ---- 诊断计数器（主循环写、显示/调试读）---- */
extern volatile uint32_t f103_rx_bytes;      /* 累计收到的字节数 */
extern volatile uint32_t f103_line_count;    /* 成功解出的完整行数 */
extern volatile uint32_t f103_err_count;     /* 丢掉的畸形行数 */
extern volatile uint32_t f103_tx_drop;       /* DMA 忙被丢弃的发送次数 */
extern volatile char     f103_last_line[F103_LINE_MAX];  /* 最近一行的原文 */

/* ---- 最新 $MAll 编码器累计值（左轮=a=下标0，右轮=c=下标2）----
   ⚠ F407 不做里程解算，只透传；这里的原始值供 $RAW_MALL 打包用 */
extern volatile int32_t  f103_mall[4];
extern volatile uint32_t f103_mall_count;    /* $MAll 累计行数，判"有没有新数据"看这个 */

/* 初始化 USART1（RXNE 中断 + DMA 发送），必须在 SystemClock_Config() 之后调 */
void f103_uart_init(void);

/* 把环形缓冲里的字节解析掉；主循环每圈调（非阻塞）*/
void f103_uart_process(void);

/* 上电开启 $MAll 上报：发送 `$upload:1,0,0#` */
void f103_send_upload(void);

/* 下发四轮速度指令 `$spd:m1,m2,m3,m4#`；m1/m3 为左右轮，m2/m4 填 0。
   内部把速度夹到 -1000~1000，DMA 非阻塞发送，忙则丢弃（周期发送兜底）*/
void f103_send_spd(int16_t m1, int16_t m2, int16_t m3, int16_t m4);

#endif /* __F103_UART_H */
