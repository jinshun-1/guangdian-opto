/*********************************************************************************************************************
* 串口接收环形缓冲 —— header-only 公共实现
*
* 原先 bt_uart.c / cam_uart.c / imu_uart_driver.c 各自抄了一份完全相同的
* "写指针 / 读指针 / 满时丢最旧" 实现。这里收拢成一份，语义保持完全一致：
*   · 中断里 push，主循环里 pop
*   · 满时**丢最旧**的字节（读指针也跟着前进一格）
*   · pop 在空缓冲时返回 -1
*
* 容量必须是 2 的幂：内部用 & mask 代替 %，中断里少几次除法。
* 各驱动文件里用 #if 做了编译期检查，改缓冲区大小时别忘了这条约束。
*
* 用法：
*   static volatile uint8_t s_buf[RX_BUF_SIZE];
*   static uart_ring_t      s_rx;
*   ...
*   uart_ring_init(&s_rx, s_buf, RX_BUF_SIZE);   // 在开中断之前
*   uart_ring_push(&s_rx, byte);                  // 中断里
*   while (uart_ring_pop(&s_rx, &b) == 0) { ... } // 主循环里
*********************************************************************************************************************/
#ifndef UART_RING_H
#define UART_RING_H

#include <stdint.h>

typedef struct
{
    volatile uint8_t *buf;      /* 由调用方提供，生命周期必须覆盖整个运行期 */
    uint16_t          mask;     /* 容量 - 1（容量必须是 2 的幂） */
    volatile uint16_t w;        /* 写位置：中断里改 */
    volatile uint16_t r;        /* 读位置：主循环里改 */
} uart_ring_t;

static inline void uart_ring_init(uart_ring_t *ring, volatile uint8_t *buf, uint16_t size)
{
    ring->buf  = buf;
    ring->mask = (uint16_t)(size - 1u);
    ring->w    = 0;
    ring->r    = 0;
}

static inline int uart_ring_is_empty(const uart_ring_t *ring)
{
    return ring->w == ring->r;
}

static inline void uart_ring_push(uart_ring_t *ring, uint8_t byte)
{
    uint16_t next = (uint16_t)((ring->w + 1u) & ring->mask);

    if(next == ring->r)
    {
        ring->r = (uint16_t)((ring->r + 1u) & ring->mask);   /* 满了丢最旧的 */
    }

    ring->buf[ring->w] = byte;
    ring->w = next;
}

static inline int uart_ring_pop(uart_ring_t *ring, uint8_t *out_byte)
{
    if(uart_ring_is_empty(ring)) return -1;

    *out_byte = ring->buf[ring->r];
    ring->r   = (uint16_t)((ring->r + 1u) & ring->mask);
    return 0;
}

/* 诊断用：最近收到的 n 个字节的滑动窗口，新字节放末尾。
   原先每个驱动的中断里都写了一遍同样的 for 循环，这里收拢成一处。
   n = 8 时 last[7] 就是刚收到的那个字节。 */
static inline void uart_ring_debug_push(volatile uint8_t *last, uint8_t n, uint8_t byte)
{
    uint8_t i;

    for(i = 0; i + 1u < n; i++)
    {
        last[i] = last[i + 1u];
    }
    if(n > 0u)
    {
        last[n - 1u] = byte;
    }
}

#endif /* UART_RING_H */
