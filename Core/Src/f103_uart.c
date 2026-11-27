/*********************************************************************************************************************
* F103 驱动板串口通信驱动 —— USART2 —— 实现
* 协议 / 接线 / 判读说明见 f103_uart.h
*
* 结构照 cam_uart.c 那套：环形缓冲 + 逐字节入环 + 状态机解析 + 分层诊断计数器。
* 区别：这里还要**发送**（$upload / $spd），发送走 DMA（非阻塞），见文件后半段。
*********************************************************************************************************************/

#include "f103_uart.h"
#include "uart_ring.h"
#include "usart.h"      /* huart2：CubeMX 生成 */
#include <string.h>

/* ---------- 串口句柄（USART2）----------
   ⚠ 句柄、GPIO、DMA 全部由 CubeMX 生成（MX_USART2_UART_Init -> HAL_UART_MspInit）：
     PA2=TX / PA3=RX，AF7；DMA1 Stream6 Channel4 已经 __HAL_LINKDMA 到 huart2.hdmatx。
     本文件只负责：开 RXNE 中断、开 USART2 的 NVIC、解析、发送。
   ⚠ USART2 的全局中断在 CubeMX 里刻意**没有勾**，由本文件自己开 —— 因为 ISR 是手写的，
     不走 HAL_UART_IRQHandler（RXNE 直接塞环形缓冲，TC 只用来恢复 gState）。*/

/* ---------- 环形缓冲 ---------- */
static volatile uint8_t s_rx_buffer[F103_UART_RX_BUF_SIZE];
static uart_ring_t      s_rx;

#if (F103_UART_RX_BUF_SIZE & (F103_UART_RX_BUF_SIZE - 1)) != 0
#error "F103_UART_RX_BUF_SIZE must be a power of two (uart_ring uses & mask)"
#endif

/* ---------- 行缓冲 ---------- */
static char    s_line[F103_LINE_MAX + 1];
static uint8_t s_line_len  = 0;
static uint8_t s_line_over = 0;     /* 1 = 本行超长，等 # 到了整行丢掉 */

/* ---------- 诊断计数器 ---------- */
volatile uint32_t f103_rx_bytes    = 0;
volatile uint32_t f103_line_count  = 0;
volatile uint32_t f103_err_count   = 0;
volatile uint32_t f103_tx_drop     = 0;
volatile char     f103_last_line[F103_LINE_MAX] = {0};

/* ---------- 解析结果 ---------- */
volatile int32_t  f103_mall[4]      = {0};
volatile uint32_t f103_mall_count   = 0;

/* ---------- 发送缓冲（DMA 非阻塞）----------
   发送时直接把一帧拼进 s_tx_buf，若 DMA 空闲立即启动，忙则丢弃并计数。
   $spd 是周期指令（底盘每拍都发），$RAW_MALL 50Hz，偶发丢一帧由下一次兜底，
   所以用"忙则丢弃"而不是排队 —— 简单且不会累积延迟。 */
static uint8_t  s_tx_buf[64];
static uint16_t s_tx_len = 0;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       极简字符串转整数（支持前后空格和正负号，整串必须是数字）
// 返回参数       1 = 成功；0 = 格式不对
// 备注           和 cam_uart.c 的 _atoi_lite 不同：这里要求整串合法，
//                畸形直接判失败（F103 报文字段是逗号分隔的固定格式）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t _parse_i32(const char *s, int32_t *out)
{
    int32_t v   = 0;
    uint8_t neg = 0;
    uint8_t any = 0;

    while (*s == ' ' || *s == '\t') { s++; }
    if (*s == '-')      { neg = 1; s++; }
    else if (*s == '+') { s++; }

    while (*s >= '0' && *s <= '9')
    {
        if (v > 214748363) { return 0; }        /* 防溢出 */
        v = v * 10 + (int32_t)(*s - '0');
        any = 1;
        s++;
    }

    if (!any || *s != '\0') { return 0; }

    *out = neg ? -v : v;
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       结算一行 F103 报文：$TYPE:d1,d2,d3,d4
// 备注           帧尾 # 在入行时已被剥离，这里 s_line 形如 "$MAll:1,2,3,4"
//-------------------------------------------------------------------------------------------------------------------
static void _settle_line(void)
{
    char   *p;
    char   *colon;
    char   *tok[4];
    int32_t v[4];
    uint8_t i;
    uint8_t is_mall = 0;

    /* 原文留一份给调试，不管解不解得开都留 */
    {
        uint8_t k = 0;
        while (k < (F103_LINE_MAX - 1) && s_line[k] != '\0') { f103_last_line[k] = s_line[k]; k++; }
        f103_last_line[k] = '\0';
    }

    if (s_line_over)
    {
        s_line_over = 0;
        f103_err_count++;
        return;
    }

    /* 帧头 $ */
    p = s_line;
    if (*p != '$') { f103_err_count++; return; }
    p++;

    /* 冒号分隔 TYPE 和 data */
    colon = p;
    while (*colon != '\0' && *colon != ':') { colon++; }
    if (*colon != ':') { f103_err_count++; return; }
    *colon = '\0';

    /* 只认 MAll（透传用）；MTEP/MSPD 识别后直接丢弃（当前不需要） */
    {
        char *t = p;
        /* 大小写不敏感比较 "MALL" */
        if ((t[0] == 'M' || t[0] == 'm') &&
            (t[1] == 'A' || t[1] == 'a') &&
            (t[2] == 'L' || t[2] == 'l') &&
            (t[3] == 'L' || t[3] == 'l') && t[4] == '\0')
        {
            is_mall = 1;
        }
        else
        {
            /* $MTEP / $MSPD 或未知类型：直接丢弃，不做处理 */
            f103_line_count++;
            return;
        }
    }

    /* 按逗号切 4 个字段 */
    {
        char *dp = colon + 1;
        for (i = 0; i < 4; i++)
        {
            char *comma;
            if (i < 3)
            {
                comma = dp;
                while (*comma != '\0' && *comma != ',') { comma++; }
                if (*comma != ',') { f103_err_count++; return; }
                *comma = '\0';
                tok[i] = dp;
                dp = comma + 1;
            }
            else
            {
                tok[i] = dp;    /* 最后一段，后面不能有尾巴 */
            }
        }
    }

    /* 解析 4 个整数，任一失败整行丢 */
    for (i = 0; i < 4; i++)
    {
        if (!_parse_i32(tok[i], &v[i])) { f103_err_count++; return; }
    }

    if (!is_mall) { return; }

    for (i = 0; i < 4; i++) { f103_mall[i] = v[i]; }
    f103_mall_count++;
    f103_line_count++;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       解析环形缓冲里的字节（主循环调，非阻塞）
// 备注           帧头 $ 到帧尾 # 之间是一行；遇到 # 结算，中途 $ 重新起行（抗错位）
//-------------------------------------------------------------------------------------------------------------------
void f103_uart_process(void)
{
    uint8_t b;

    while (uart_ring_pop(&s_rx, &b) == 0)
    {
        if (b == '$')
        {
            /* 帧头：重新起一行（上一行若没到 #，丢弃） */
            s_line_len  = 0;
            s_line_over = 0;
            s_line[s_line_len++] = (char)b;
            continue;
        }

        if (b == '#')
        {
            if (s_line_len > 0)
            {
                s_line[s_line_len] = '\0';
                _settle_line();
            }
            s_line_len  = 0;
            s_line_over = 0;
            continue;
        }

        if (s_line_len == 0)
        {
            /* 还没等到帧头 $ 就来了别的字节：丢弃（噪声） */
            continue;
        }

        if (s_line_len < F103_LINE_MAX)
        {
            s_line[s_line_len++] = (char)b;
        }
        else
        {
            s_line_over = 1;    /* 超长：等 # 到了整行丢 */
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       非阻塞发送：把缓冲丢给 DMA，忙则丢弃并计数
// 备注           ⚠ 禁止用 HAL_UART_Transmit（阻塞版），这里只允许 DMA
//-------------------------------------------------------------------------------------------------------------------
static void _tx_send(const uint8_t *buf, uint16_t len)
{
    if (len == 0) { return; }

    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)buf, len) != HAL_OK)
    {
        f103_tx_drop++;     /* DMA 忙：丢弃。周期指令下一次会重发 */
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       上电开启 $MAll 上报
// 备注           发 `$upload:1,0,0#`：1=开 $MAll，0=关 $MTEP，0=关 $MSPD
//-------------------------------------------------------------------------------------------------------------------
void f103_send_upload(void)
{
    static const uint8_t cmd[] = "$upload:1,0,0#";
    _tx_send(cmd, (uint16_t)(sizeof(cmd) - 1));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       下发四轮速度指令
// 备注           ⚠ 只对编码器类型电机有效；速度范围 -1000~1000，超出夹到边界
//-------------------------------------------------------------------------------------------------------------------
void f103_send_spd(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    int16_t v[4];
    int     n;
    uint8_t i;

    /* ⚠⚠ s_tx_buf 是单缓冲：上一条还在 DMA 发送（约 1.2ms）时主循环已经跑了好几圈，
       直接重拼的话 DMA 读到的就是新旧混合的乱码帧，F103 会整帧丢弃 ——
       现象是指令时断时续。所以忙时直接丢本帧：$spd 是周期指令，下一拍会重发。 */
    if (huart2.gState != HAL_UART_STATE_READY)
    {
        f103_tx_drop++;
        return;
    }

    /* 速度正负不翻转：F103 板 $spd 正值 = 前进（和本工程"正=前进"一致）。
       ⚠ 之前误判"正=后退"加了翻转，导致直冲倒车；实际反的是**编码器读数**，
       已在 nav_fusion.c 里翻转。 */
    v[0] = m1; v[1] = m2; v[2] = m3; v[3] = m4;

    n = 0;
    s_tx_buf[n++] = '$';
    s_tx_buf[n++] = 's';
    s_tx_buf[n++] = 'p';
    s_tx_buf[n++] = 'd';
    s_tx_buf[n++] = ':';

    for (i = 0; i < 4; i++)
    {
        int32_t val = v[i];
        char    rev[8];
        int     rn = 0;

        if (val > 1000)  { val = 1000; }      /* 超出范围无效，夹到边界 */
        if (val < -1000) { val = -1000; }

        if (val < 0) { s_tx_buf[n++] = '-'; val = -val; }
        if (val == 0) { rev[rn++] = '0'; }
        while (val > 0) { rev[rn++] = (char)('0' + (int)(val % 10)); val /= 10; }
        while (rn > 0) { s_tx_buf[n++] = rev[--rn]; }

        if (i < 3) { s_tx_buf[n++] = ','; }
    }

    s_tx_buf[n++] = '#';

    _tx_send(s_tx_buf, (uint16_t)n);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       初始化 USART2 的接收侧（GPIO / 波特率 / DMA 全部由 CubeMX 负责）
// 备注           ⚠ 必须在 SystemClock_Config() 和 MX_USART2_UART_Init() 之后调用
//                ⚠ CubeMX 已经把 DMA1 Stream6 Channel4 链到 huart2.hdmatx，并在 dma.c 里
//                  把该中断设成优先级 3 并使能，这里不再重复配置。
//-------------------------------------------------------------------------------------------------------------------
void f103_uart_init(void)
{
    uart_ring_init(&s_rx, s_rx_buffer, F103_UART_RX_BUF_SIZE);

    /* ---- RXNE 中断：每收到一个字节进一次，ISR 里塞环形缓冲 ---- */
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

    /* ---- USART2 全局中断：优先级 3，低于 TIM6 融合定位的 2 ----
       ⚠ CubeMX 里刻意没勾这个中断（勾了 CubeMX 会生成同名 ISR，和本文件重复定义），所以在这里开 */
    HAL_NVIC_SetPriority(USART2_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       USART2 中断：TC（DMA 发送收尾）+ 接收逐字节入环（ISR 只做入环，不解析）
// 备注           ⚠⚠ TC 必须在这里处理，否则是**中断风暴**：
//                HAL_UART_Transmit_DMA 的标准流程是"DMA 完成中断（UART_DMATransmitCplt）
//                打开 TCIE，等 TC 置位后由 ISR 清标志、关 TCIE、把 gState 恢复 READY"。
//                本文件的 ISR 是手写的、不走 HAL_UART_IRQHandler —— 不处理 TC 的话，
//                TC 标志永远置位 + TCIE 一直开着 → NVIC 反复进本中断 → 主程序被完全饿死
//                （实测现象：启动日志停在 "3 MOTOR/ENCODER" 的 OLED 刷新中间，只刷出 "3 MO"）。
//                第一次 DMA 发送发生在 motor_init() 的 motor_flush() 里，正好赶在
//                这一行日志的刷新期间完成 → 中断风暴从这里开始 → 看起来像"卡死"。
//                读 SR 再读 DR 可同时清 RXNE 与溢出标志
//-------------------------------------------------------------------------------------------------------------------
void USART2_IRQHandler(void)
{
    /* ---- TC：DMA 发送的最后一个字节已彻底出线 ----
       清标志 + 关 TCIE + 恢复 gState = READY（下一次 HAL_UART_Transmit_DMA 才能启动）。
       与 HAL_UART_IRQHandler 的 TC 分支行为一致（本工程没有注册 TxCplt 回调，无需调用）。 */
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TC) != RESET)
    {
        __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_TC);          /* F4 的 SR 是写 0 清除 */
        __HAL_UART_DISABLE_IT(&huart2, UART_IT_TC);
        huart2.gState = HAL_UART_STATE_READY;
    }

    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)
    {
        volatile uint32_t sr = USART2->SR;
        uint8_t           b;
        (void)sr;
        b = (uint8_t)(USART2->DR & 0xFFU);

        f103_rx_bytes++;
        uart_ring_push(&s_rx, b);
    }

    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
}

/* DMA1_Stream6_IRQHandler 由 CubeMX 生成在 stm32f4xx_it.c 里
   （HAL_DMA_IRQHandler(&hdma_usart2_tx)），本文件不再重复定义。*/
