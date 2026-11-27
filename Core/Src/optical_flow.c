/*********************************************************************************************************************
* 光流传感器驱动（优象 UP-F7-QX01）—— 实现
* 协议 / 换算 / 标定说明见 optical_flow.h
*
* 结构照 f103_uart.c 那套：环形缓冲 + 逐字节入环 + 定长帧状态机解析。
* 区别：光流只接收不发送（上电自动吐数据，无需配置指令），故只有 RXNE 中断，
*       没有 DMA 发送，也没有 TC 收尾。
*********************************************************************************************************************/

#include "optical_flow.h"
#include "uart_ring.h"
#include "usart.h"      /* huart1 */

/* 句柄由 CubeMX 生成（usart.c），见 usart.h 的 extern 声明 */

/* ---------- 环形缓冲 ---------- */
static volatile uint8_t s_rx_buf[OPTFLOW_RX_BUF_SIZE];
static uart_ring_t      s_rx;

#if (OPTFLOW_RX_BUF_SIZE & (OPTFLOW_RX_BUF_SIZE - 1)) != 0
#error "OPTFLOW_RX_BUF_SIZE must be a power of two"
#endif

/* ---------- 解析结果 ---------- */
volatile int16_t  optflow_dx_raw      = 0;
volatile int16_t  optflow_dy_raw      = 0;
volatile uint16_t optflow_timespan_us = 0;
volatile uint8_t  optflow_valid       = 0;
volatile uint32_t optflow_frame_count = 0;

/* ---------- 诊断 ---------- */
volatile uint32_t optflow_rx_bytes  = 0;
volatile uint32_t optflow_err_count = 0;

/* ---------- 累计未消费位移（主循环累加、TIM6 中断消费，跨上下文，volatile + 临界区） ---------- */
static volatile int32_t  s_acc_dx_raw = 0;    /* flow_x 累计（×10000） */
static volatile int32_t  s_acc_dy_raw = 0;    /* flow_y 累计（×10000） */
static volatile uint32_t s_acc_t_us   = 0;    /* 累计时间（us） */

/* ---------- 帧状态机 ---------- */
static uint8_t s_state = 0;    /* 0=等 0xFE  1=等 0x0A  2=收数据 */
static uint8_t s_idx   = 0;
static uint8_t s_buf[OPTFLOW_FRAME_LEN];

static void optflow_parse_byte(uint8_t b)
{
    switch(s_state)
    {
    case 0:
        if(b == OPTFLOW_HEAD0) { s_buf[0] = b; s_state = 1; }
        break;

    case 1:
        if(b == OPTFLOW_HEAD1)      { s_buf[1] = b; s_idx = 2; s_state = 2; }
        else if(b == OPTFLOW_HEAD0) { s_buf[0] = b; }            /* 连着的 0xFE，原地重等 */
        else                        { s_state = 0; }
        break;

    case 2:
        s_buf[s_idx++] = b;
        if(s_idx >= OPTFLOW_FRAME_LEN)
        {
            uint8_t xorsum = 0;
            uint8_t i;

            for(i = 2; i < 12; i++) { xorsum ^= s_buf[i]; }

            if((s_buf[12] == xorsum) && (s_buf[13] == OPTFLOW_TAIL))
            {
                optflow_dx_raw      = (int16_t)(((uint16_t)s_buf[3] << 8) | s_buf[2]);
                optflow_dy_raw      = (int16_t)(((uint16_t)s_buf[5] << 8) | s_buf[4]);
                optflow_timespan_us = (uint16_t)(((uint16_t)s_buf[7] << 8) | s_buf[6]);
                optflow_valid       = s_buf[10];
                optflow_frame_count++;

                /* 累加进未消费缓冲，供融合层按自己周期 consume。
                   ⚠ consume 在 TIM6 中断里做，这里关中断保护 read-modify-write，
                     否则中断可能在累加中间清零，导致位移丢失/重复 */
                __disable_irq();
                s_acc_dx_raw += (int32_t)optflow_dx_raw;
                s_acc_dy_raw += (int32_t)optflow_dy_raw;
                s_acc_t_us   += (uint32_t)optflow_timespan_us;
                __enable_irq();
            }
            else
            {
                optflow_err_count++;
            }
            s_state = 0;
        }
        break;
    }
}

/* ---------- 主循环解析 ---------- */
void optflow_process(void)
{
    uint8_t b;

    while(uart_ring_pop(&s_rx, &b) == 0)
    {
        optflow_parse_byte(b);
    }
}

/* ---------- 换算 ---------- */
static float raw_to_mm(int16_t raw)
{
    return ((float)raw / 10000.0f) * OPTFLOW_HEIGHT_MM;
}

float optflow_get_dx_mm(void)
{
#if OPTFLOW_SWAP_XY
    return raw_to_mm((int16_t)optflow_dy_raw) * OPTFLOW_SIGN_Y;
#else
    return raw_to_mm((int16_t)optflow_dx_raw) * OPTFLOW_SIGN_X;
#endif
}

float optflow_get_dy_mm(void)
{
#if OPTFLOW_SWAP_XY
    return raw_to_mm((int16_t)optflow_dx_raw) * OPTFLOW_SIGN_X;
#else
    return raw_to_mm((int16_t)optflow_dy_raw) * OPTFLOW_SIGN_Y;
#endif
}

float optflow_get_dt_s(void)
{
    return (float)optflow_timespan_us / 1000000.0f;
}

uint8_t optflow_is_valid(void)
{
    return (optflow_valid >= OPTFLOW_VALID_MIN) ? 1u : 0u;
}

/* ---------- 累计消费：取出上次消费到现在的累计位移并清零 ---------- */
void optflow_consume(float *dx_mm, float *dy_mm, float *dt_s)
{
    int32_t  ax = s_acc_dx_raw;
    int32_t  ay = s_acc_dy_raw;
    uint32_t at = s_acc_t_us;

    s_acc_dx_raw = 0;
    s_acc_dy_raw = 0;
    s_acc_t_us   = 0;

#if OPTFLOW_SWAP_XY
    *dx_mm = ((float)ay / 10000.0f) * OPTFLOW_HEIGHT_MM * OPTFLOW_SIGN_Y;
    *dy_mm = ((float)ax / 10000.0f) * OPTFLOW_HEIGHT_MM * OPTFLOW_SIGN_X;
#else
    *dx_mm = ((float)ax / 10000.0f) * OPTFLOW_HEIGHT_MM * OPTFLOW_SIGN_X;
    *dy_mm = ((float)ay / 10000.0f) * OPTFLOW_HEIGHT_MM * OPTFLOW_SIGN_Y;
#endif
    *dt_s  = (float)at / 1000000.0f;
}

/* ---------- 初始化 ---------- */
void optflow_init(void)
{
    uart_ring_init(&s_rx, s_rx_buf, OPTFLOW_RX_BUF_SIZE);

    /* 句柄、GPIO(AF7)、波特率全部由 CubeMX 的 MX_USART1_UART_Init 负责；
       光流只收不发，CubeMX 里没勾 USART1 中断，这里自己开。*/
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* ---------- 中断 ---------- */
void USART1_IRQHandler(void)
{
    if(__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET)
    {
        volatile uint32_t sr = USART1->SR;
        uint8_t           b;
        (void)sr;
        b = (uint8_t)(USART1->DR & 0xFFu);

        optflow_rx_bytes++;
        uart_ring_push(&s_rx, b);
    }

    if(__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart1);
    }
}
