/*********************************************************************************************************************
* 视觉模块（K230 棋子检测）—— STM32F407 HAL，UART5
*
* 协议（与 K230 Python 侧约定，2026-11-24）：
*   $P,<seq>,<n>,<side1>,<cx1>,<cy1>,<side2>,<cx2>,<cy2>,...*<XOR>\n
*     $P      帧头
*     seq     帧序号 0~255 循环
*     n       本帧棋子数 0~30
*     side    阵营 0=红(甲队) 1=白(乙队)
*     cx,cy   棋子中心像素坐标（0~1920 / 0~1080，左上角原点）
*     *XOR    $ 之后 * 之前所有字节（含逗号）的逐字节异或，2 位大写十六进制
*     \n      帧尾
*
* 硬件：UART5（PC12=TX / PD2=RX，AF8，115200 8N1），复用 cam_uart 的口。
* ⚠ 接入后必须废弃 cam_uart.c（循迹协议不再用），否则 UART5_IRQHandler 重复定义。
*
* ⚠ 像素 → 地面 → 世界坐标（单应性 H）暂未接入，见下方注释；本模块只负责解析出
*   棋子列表 [side, cx, cy]，坐标变换由状态机/导航层做。
*********************************************************************************************************************/
#ifndef __VISION_H
#define __VISION_H

#include "main.h"

/* ---- 总开关：1 = 启用（废弃 cam_uart 后开 1）---- */
#ifndef VISION_ENABLE
#define VISION_ENABLE 1
#endif

/* ---- 串口 / 缓冲 ---- */
#define VISION_TX_PORT      GPIOC
#define VISION_TX_PIN       GPIO_PIN_12
#define VISION_RX_PORT      GPIOD
#define VISION_RX_PIN       GPIO_PIN_2
#define VISION_BAUD         115200u
#define VISION_RX_BUF_SIZE  1024u       /* 2 的幂 */
#define VISION_LINE_MAX     512u        /* 一帧最大长度（30 枚 × ~11 字节 + 开销） */
#define VISION_MAX_PIECES   30u         /* 单帧最多棋子数 */

/* ---- 单枚棋子 ---- */
typedef struct
{
    uint8_t  side;      /* 0=红(甲队) 1=白(乙队) */
    uint16_t cx;        /* 像素 X */
    uint16_t cy;        /* 像素 Y */
} vision_piece_t;

/* ---- 解析结果 ---- */
extern volatile uint8_t          vision_seq;          /* 最新帧序号 */
extern volatile uint8_t          vision_count;        /* 本帧棋子数 */
extern volatile vision_piece_t   vision_pieces[VISION_MAX_PIECES];
extern volatile uint32_t         vision_frame_count;  /* 有效帧数（判新帧用） */
extern volatile uint32_t         vision_err_count;    /* 畸形/校验失败帧数 */

/* ---- 诊断 ---- */
extern volatile uint32_t vision_rx_bytes;
extern volatile uint8_t  vision_last_bytes[8];

void     vision_init(void);          /* 初始化 UART5，必须 SystemClock_Config 之后 */
void     vision_process(void);       /* 主循环调：解析环形缓冲（非阻塞） */
uint8_t  vision_online(void);        /* 最近 1s 内收到过有效帧 */

#endif /* __VISION_H */
