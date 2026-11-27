/*********************************************************************************************************************
* 10轴 IMU 模块驱动（维特智能 JY901/WT931 系列协议）—— 实现
* 协议 / 换算 / 上电配置说明见 imu10.h
*
* 结构照 cam_uart.c / f103_uart.c 那套：环形缓冲 + 逐字节入环 + 帧头状态机解析。
* 区别：IMU 主要只接收（上电自动上报），配置指令是偶发（阻塞发送，上电用一次）。
*
* ⚠ USART3 的 GPIO / 波特率 / 句柄由 CubeMX 生成（MX_USART3_UART_Init），本文件只开中断和解析。
* ⚠ IMU10_ENABLE=0 时本文件不定义 USART3_IRQHandler，USART3 让给别的驱动。
*********************************************************************************************************************/

#include "imu10.h"
#include "uart_ring.h"
#include "usart.h"      /* huart3 */

/* ---------- 解析结果（始终定义，供 nav_ekf 等引用，与 IMU10_ENABLE 无关）---------- */
volatile float   imu10_acc[3]   = {0.0f, 0.0f, 0.0f};
volatile float   imu10_gyro[3]  = {0.0f, 0.0f, 0.0f};
volatile float   imu10_euler[3] = {0.0f, 0.0f, 0.0f};
volatile float   imu10_mag[3]   = {0.0f, 0.0f, 0.0f};

/* ---------- 诊断（始终定义）---------- */
volatile uint32_t imu10_rx_bytes    = 0;
volatile uint32_t imu10_frame_count = 0;
volatile uint32_t imu10_err_count   = 0;

#if IMU10_ENABLE

/* 句柄由 CubeMX 生成（usart.c），见 usart.h 的 extern 声明 */

/* ---------- 环形缓冲 ---------- */
static volatile uint8_t s_rx_buf[IMU10_RX_BUF_SIZE];
static uart_ring_t      s_rx;

#if (IMU10_RX_BUF_SIZE & (IMU10_RX_BUF_SIZE - 1)) != 0
#error "IMU10_RX_BUF_SIZE must be a power of two"
#endif

/* ---------- 帧状态机 ---------- */
static uint8_t s_state = 0;    /* 0=找 0x55  1=找 TYPE  2=收 body */
static uint8_t s_idx   = 0;
static uint8_t s_sum   = 0;    /* 0x55 + TYPE + 8 data 的和（不含 SUM） */
static uint8_t s_buf[IMU10_FRAME_LEN];

static uint8_t imu10_valid_type(uint8_t t)
{
    return ((t >= 0x50u && t <= 0x5Au) || t == 0x5Fu) ? 1u : 0u;
}

static int16_t to_i16(uint8_t lo, uint8_t hi)
{
    return (int16_t)(((uint16_t)hi << 8) | lo);
}

static void imu10_parse_frame(uint8_t type)
{
    switch(type)
    {
    case 0x51u:     /* 加速度 Ax Ay Az + 温度 */
        imu10_acc[0] = (float)to_i16(s_buf[2], s_buf[3]) / 32768.0f * 16.0f;
        imu10_acc[1] = (float)to_i16(s_buf[4], s_buf[5]) / 32768.0f * 16.0f;
        imu10_acc[2] = (float)to_i16(s_buf[6], s_buf[7]) / 32768.0f * 16.0f;
        break;

    case 0x52u:     /* 角速度 Wx Wy Wz + 电压 */
        imu10_gyro[0] = (float)to_i16(s_buf[2], s_buf[3]) / 32768.0f * 2000.0f;
        imu10_gyro[1] = (float)to_i16(s_buf[4], s_buf[5]) / 32768.0f * 2000.0f;
        imu10_gyro[2] = (float)to_i16(s_buf[6], s_buf[7]) / 32768.0f * 2000.0f;
        break;

    case 0x53u:     /* 角度 Roll Pitch Yaw + 版本 */
        imu10_euler[0] = (float)to_i16(s_buf[2], s_buf[3]) / 32768.0f * 180.0f;
        imu10_euler[1] = (float)to_i16(s_buf[4], s_buf[5]) / 32768.0f * 180.0f;
        imu10_euler[2] = (float)to_i16(s_buf[6], s_buf[7]) / 32768.0f * 180.0f;
        break;

    case 0x54u:     /* 磁场 Hx Hy Hz + 温度 */
        imu10_mag[0] = (float)to_i16(s_buf[2], s_buf[3]);
        imu10_mag[1] = (float)to_i16(s_buf[4], s_buf[5]);
        imu10_mag[2] = (float)to_i16(s_buf[6], s_buf[7]);
        break;

    default:
        break;      /* 其余帧类型本驱动不关心 */
    }
}

static void imu10_parse_byte(uint8_t b)
{
    switch(s_state)
    {
    case 0:     /* 找帧头 */
        if(b == IMU10_HEAD) { s_buf[0] = b; s_state = 1; }
        break;

    case 1:     /* 找 TYPE */
        if(imu10_valid_type(b))
        {
            s_buf[1] = b;
            s_sum    = IMU10_HEAD + b;
            s_idx    = 2;
            s_state  = 2;
        }
        else if(b == IMU10_HEAD)
        {
            s_buf[0] = b;               /* 连着的 0x55，原地重等 TYPE */
        }
        else
        {
            s_state = 0;
        }
        break;

    case 2:     /* 收 8 数据 + 1 SUM */
        s_buf[s_idx] = b;
        if(s_idx < 10u)
        {
            s_sum += b;
            s_idx++;
        }
        else        /* 第 11 字节 = SUM */
        {
            if((s_sum & 0xFFu) == b)
            {
                imu10_parse_frame(s_buf[1]);
                imu10_frame_count++;
            }
            else
            {
                imu10_err_count++;
            }
            s_state = 0;
        }
        break;
    }
}

/* ---------- 主循环解析 ---------- */
void imu10_process(void)
{
    uint8_t b;

    while(uart_ring_pop(&s_rx, &b) == 0)
    {
        imu10_parse_byte(b);
    }
}

/* ---------- 发送配置指令（阻塞，仅上电/偶发用）---------- */
static void imu10_tx(const uint8_t *buf, uint16_t len)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 100u);
}

void imu10_write_reg(uint8_t reg, uint16_t val)
{
    uint8_t buf[5];
    buf[0] = IMU10_W_HEAD0;
    buf[1] = IMU10_W_HEAD1;
    buf[2] = reg;
    buf[3] = (uint8_t)(val & 0xFFu);
    buf[4] = (uint8_t)(val >> 8);
    imu10_tx(buf, 5u);
}

void imu10_send_unlock(void) { imu10_write_reg(IMU10_REG_KEY, 0xB588u); }
void imu10_set_rate(uint8_t code) { imu10_write_reg(IMU10_REG_RRATE, code); }
void imu10_set_baud(uint8_t code) { imu10_write_reg(IMU10_REG_BAUD, code); }
void imu10_zero_yaw(void) { imu10_write_reg(IMU10_REG_CALSW, 0x04u); }

/* ---------- 初始化 ---------- */
void imu10_init(void)
{
    uart_ring_init(&s_rx, s_rx_buf, IMU10_RX_BUF_SIZE);

    /* 句柄、GPIO(PC10/PC11 AF7)、波特率全部由 CubeMX 的 MX_USART3_UART_Init 负责。
       CubeMX 里没勾 USART3 中断（勾了会和本文件的 ISR 重复定义），在这里开。*/
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART3_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
}

/* ---------- 中断 ---------- */
void USART3_IRQHandler(void)
{
    if(__HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE) != RESET)
    {
        volatile uint32_t sr = USART3->SR;
        uint8_t           b;
        (void)sr;
        b = (uint8_t)(USART3->DR & 0xFFu);

        imu10_rx_bytes++;
        uart_ring_push(&s_rx, b);
    }

    if(__HAL_UART_GET_FLAG(&huart3, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart3);
    }
}

#endif /* IMU10_ENABLE */
