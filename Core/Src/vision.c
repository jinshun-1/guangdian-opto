/*********************************************************************************************************************
* 视觉模块（K230 棋子检测）—— 实现
* 协议 / 接线说明见 vision.h
*
* 结构照 grip_cam.c 那套：环形缓冲 + 逐字节入环 + 行状态机（$ 到 \n）+ XOR 校验 + 逗号切词。
* 一帧可含多枚棋子：$P,seq,n,side,cx,cy,side,cx,cy,...*XOR\n（n 后面重复 n 组 side,cx,cy）。
*********************************************************************************************************************/

#include "vision.h"
#include "uart_ring.h"
#include "usart.h"      /* huart5 */

#if VISION_ENABLE

/* 句柄由 CubeMX 生成（usart.c），见 usart.h 的 extern 声明 */

/* ---------- 环形缓冲 ---------- */
static volatile uint8_t s_rx_buf[VISION_RX_BUF_SIZE];
static uart_ring_t      s_rx;

#if (VISION_RX_BUF_SIZE & (VISION_RX_BUF_SIZE - 1)) != 0
#error "VISION_RX_BUF_SIZE must be a power of two"
#endif

/* ---------- 行缓冲 ---------- */
static char    s_line[VISION_LINE_MAX + 1];
static uint8_t s_line_len  = 0;
static uint8_t s_line_over = 0;

/* ---------- 解析结果 ---------- */
volatile uint8_t        vision_seq         = 0;
volatile uint8_t        vision_count       = 0;
volatile vision_piece_t vision_pieces[VISION_MAX_PIECES];
volatile uint32_t       vision_frame_count = 0;
volatile uint32_t       vision_err_count   = 0;

/* ---------- 诊断 ---------- */
volatile uint32_t vision_rx_bytes     = 0;
volatile uint8_t  vision_last_bytes[8] = {0};

/* 最后一次有效帧时刻（判在线） */
static volatile uint32_t s_last_ok_tick = 0;
static volatile uint8_t  s_seen         = 0;

/* ---------- 工具：十六进制转字节 ---------- */
static uint8_t hex2byte(const char *s)
{
    uint8_t v = 0;
    uint8_t i;

    for(i = 0; i < 2u && s[i] != '\0'; i++)
    {
        char c = s[i];
        v <<= 4;
        if(c >= '0' && c <= '9')      { v |= (uint8_t)(c - '0'); }
        else if(c >= 'A' && c <= 'F') { v |= (uint8_t)(c - 'A' + 10); }
        else if(c >= 'a' && c <= 'f') { v |= (uint8_t)(c - 'a' + 10); }
    }
    return v;
}

/* ---------- 工具：字符串转非负整数 ---------- */
static int a2i(const char *s)
{
    int v = 0;
    while(*s >= '0' && *s <= '9')
    {
        v = v * 10 + (int)(*s - '0');
        s++;
    }
    return v;
}

/* ---------- 结算一行：$P,seq,n,side,cx,cy,...*XOR ---------- */
static void vision_settle_line(void)
{
    char    *p   = s_line;
    char    *body;          /* 指向 P（不含 $） */
    char    *star;
    char    *xors;
    uint8_t  xor_sum = 0;
    uint8_t  rx_xor;
    char    *q;
    int      seq, n;
    int      i;

    if(s_line_over)
    {
        s_line_over = 0;
        vision_err_count++;
        return;
    }

    /* 帧头 $P, */
    if(p[0] != '$' || p[1] != 'P' || p[2] != ',')
    {
        vision_err_count++;
        return;
    }

    /* 找 * 分隔 body 与校验 */
    star = p + 3;
    while(*star != '\0' && *star != '*') { star++; }
    if(*star != '*')
    {
        vision_err_count++;
        return;
    }
    *star = '\0';
    body = p + 1;        /* "P,seq,n,..." */
    xors = star + 1;     /* "7D" */

    /* XOR 校验：$ 之后 * 之前所有字节（含逗号） */
    for(q = body; *q != '\0'; q++) { xor_sum ^= (uint8_t)*q; }
    rx_xor = hex2byte(xors);
    if(xor_sum != rx_xor)
    {
        vision_err_count++;
        return;
    }

    /* 切词：body = "P,seq,n,side,cx,cy,side,cx,cy,..." */
    {
        char *tokens[VISION_MAX_PIECES * 3u + 3u];
        int   nt = 0;

        tokens[nt++] = body;
        for(q = body; *q != '\0'; q++)
        {
            if(*q == ',')
            {
                *q = '\0';
                tokens[nt++] = q + 1;
                if(nt >= (int)(VISION_MAX_PIECES * 3u + 3u)) { break; }
            }
        }

        /* tokens[0]="P"  tokens[1]=seq  tokens[2]=n
           tokens[3..] = side1,cx1,cy1, side2,cx2,cy2, ... */
        if(nt < 3)
        {
            vision_err_count++;
            return;
        }

        seq = a2i(tokens[1]);
        n   = a2i(tokens[2]);
        if(n < 0) { n = 0; }
        if(n > (int)VISION_MAX_PIECES) { n = (int)VISION_MAX_PIECES; }

        /* 字段数必须正好 = 3(头) + n*3(每枚3字段) */
        if(nt != 3 + n * 3)
        {
            vision_err_count++;
            return;
        }

        for(i = 0; i < n; i++)
        {
            int side = a2i(tokens[3 + i * 3 + 0]);
            int cx   = a2i(tokens[3 + i * 3 + 1]);
            int cy   = a2i(tokens[3 + i * 3 + 2]);

            if(side > 1) { side = 1; }
            if(cx < 0)   { cx = 0; }
            if(cx > 65535) { cx = 65535; }
            if(cy < 0)   { cy = 0; }
            if(cy > 65535) { cy = 65535; }

            vision_pieces[i].side = (uint8_t)side;
            vision_pieces[i].cx   = (uint16_t)cx;
            vision_pieces[i].cy   = (uint16_t)cy;
        }

        vision_seq    = (uint8_t)seq;
        vision_count  = (uint8_t)n;
        vision_frame_count++;
        s_last_ok_tick = HAL_GetTick();
        s_seen         = 1;
    }
}

/* ---------- 行状态机：$ 起行，\n 结算 ---------- */
static void vision_parse_byte(uint8_t b)
{
    if(b == '$')
    {
        s_line_len  = 0;
        s_line_over = 0;
        s_line[s_line_len++] = (char)b;
    }
    else if(b == '\n')
    {
        if(s_line_len > 0)
        {
            s_line[s_line_len] = '\0';
            vision_settle_line();
        }
        s_line_len  = 0;
        s_line_over = 0;
    }
    else
    {
        if(s_line_len == 0) { return; }     /* 没等到 $ 头，丢弃噪声 */
        if(s_line_len < VISION_LINE_MAX)
        {
            s_line[s_line_len++] = (char)b;
        }
        else
        {
            s_line_over = 1;                /* 超长：等 \n 整行丢 */
        }
    }
}

/* ---------- 主循环解析 ---------- */
void vision_process(void)
{
    uint8_t b;

    while(uart_ring_pop(&s_rx, &b) == 0)
    {
        vision_parse_byte(b);
    }
}

/* ---------- 在线判定：最近 1s 收到过有效帧 ---------- */
uint8_t vision_online(void)
{
    if(!s_seen) { return 0u; }
    return ((HAL_GetTick() - s_last_ok_tick) < 1000u) ? 1u : 0u;
}

/* ---------- 初始化 ---------- */
void vision_init(void)
{
    uart_ring_init(&s_rx, s_rx_buf, VISION_RX_BUF_SIZE);

    /* 句柄、GPIO(PC12/PD2 AF8)、波特率全部由 CubeMX 的 MX_UART5_Init 负责。
       CubeMX 里没勾 UART5 中断（勾了会和本文件的 ISR 重复定义），在这里开。*/
    __HAL_UART_ENABLE_IT(&huart5, UART_IT_RXNE);
    HAL_NVIC_SetPriority(UART5_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
}

/* ---------- 中断 ---------- */
void UART5_IRQHandler(void)
{
    if(__HAL_UART_GET_FLAG(&huart5, UART_FLAG_RXNE) != RESET)
    {
        volatile uint32_t sr = UART5->SR;
        uint8_t           b;
        (void)sr;
        b = (uint8_t)(UART5->DR & 0xFFu);

        vision_rx_bytes++;
        uart_ring_debug_push(vision_last_bytes, 8u, b);
        uart_ring_push(&s_rx, b);
    }

    if(__HAL_UART_GET_FLAG(&huart5, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart5);
    }
}

#endif /* VISION_ENABLE */
