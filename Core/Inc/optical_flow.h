/*********************************************************************************************************************
* 光流传感器驱动（优象 UP-F7-QX01）—— STM32F407 HAL
*
* 硬件：USART1（PA9=TX 未用 / PA10=RX），115200 8N1，LVTTL 3.3V 电平，5V 供电。
*   ⚠ USART1 的 GPIO + NVIC 复用 usart.c 的 HAL_UART_MspInit 的 USART1 分支（PA9/PA10 AF7，
*     优先级 3），本文件不再重复配置，只建自己的 huart 句柄并开 RXNE 中断。
*
* Upix 协议：14 字节定长帧
*   [0]=0xFE  [1]=0x0A  [2..3]=flow_x_integral(LE,int16,原始×10000)
*   [4..5]=flow_y_integral(LE,×10000)  [6..7]=integration_timespan(LE,us)
*   [8..9]=ground_distance(预留忽略)    [10]=valid(0x00无效,0xFF最可靠)
*   [11]=version(忽略)  [12]=XOR(byte2~byte11 共10字节异或)  [13]=0x55
*
* 位移换算：位移mm = (flow_integral / 10000) × 离地高度mm（角位移 rad × 高度）
*   所以离地高度是标定参数（OPTFLOW_HEIGHT_MM），必须上车实测。
*
* 方向标定：flow_x/flow_y 与车体前/左方向的对应及正负号，必须上车实测后改下面 3 个宏
*   （前进/左移时看读数符号，错就翻 SIGN，装反 90° 就开 SWAP）。
*********************************************************************************************************************/
#ifndef __OPTICAL_FLOW_H
#define __OPTICAL_FLOW_H

#include "main.h"

/* ---- 串口 / 缓冲 ---- */
#define OPTFLOW_UART            USART1
#define OPTFLOW_BAUD            115200u
#define OPTFLOW_RX_BUF_SIZE     256u        /* 必须是 2 的幂 */

/* ---- 帧常量 ---- */
#define OPTFLOW_FRAME_LEN       14u
#define OPTFLOW_HEAD0           0xFEu
#define OPTFLOW_HEAD1           0x0Au
#define OPTFLOW_TAIL            0x55u

/* ---- 标定参数（上车实测填）---- */
#define OPTFLOW_HEIGHT_MM       25.0f       /* 光流镜头离地高度 mm，有效测距 15~55 */
#define OPTFLOW_VALID_MIN       0x40u       /* valid 低于此值判不可靠 */

/* ---- 方向映射（上车标定）---- */
#define OPTFLOW_SWAP_XY         0           /* 1 = flow_x/y 与车体 x/y 互换 */
#define OPTFLOW_SIGN_X          1.0f        /* ±1 */
#define OPTFLOW_SIGN_Y          1.0f        /* ±1 */

/* ---- 解析结果 ---- */
extern volatile int16_t  optflow_dx_raw;      /* flow_x_integral（×10000）*/
extern volatile int16_t  optflow_dy_raw;      /* flow_y_integral（×10000）*/
extern volatile uint16_t optflow_timespan_us; /* 累计时间（us）*/
extern volatile uint8_t  optflow_valid;       /* 置信度 */
extern volatile uint32_t optflow_frame_count; /* 有效帧数 */

/* ---- 诊断 ---- */
extern volatile uint32_t optflow_rx_bytes;    /* 累计收字节 */
extern volatile uint32_t optflow_err_count;   /* 校验失败帧数 */

void  optflow_init(void);           /* 初始化 USART1，必须 SystemClock_Config 之后 */
void  optflow_process(void);        /* 主循环调：解析环形缓冲（非阻塞）*/

/* 换算后的位移（mm，已含方向映射/符号/高度）；dt 单位秒 */
float   optflow_get_dx_mm(void);
float   optflow_get_dy_mm(void);
float   optflow_get_dt_s(void);
uint8_t optflow_is_valid(void);     /* 本帧是否可信（valid >= 门限）*/

/* 累计位移的消费接口：光流是增量传感器（每帧一个独立增量，170~200Hz），
   驱动内部把每帧增量累加；融合层按自己的周期调本函数，取出"上次消费到现在"
   的累计位移（mm）并清零。dt_s 为这段累计对应的真实时间（秒）。 */
void    optflow_consume(float *dx_mm, float *dy_mm, float *dt_s);

#endif /* __OPTICAL_FLOW_H */
