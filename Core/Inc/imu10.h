/*********************************************************************************************************************
* 10轴 IMU 模块驱动（维特智能 JY901/WT931 系列协议）—— STM32F407 HAL
*
* 硬件：USART3（PC10=TX 接模块RX / PC11=RX 接模块TX），115200 8N1。
*   ⚠ USART3 原为夹爪相机口；新 IMU 接入后必须废弃 grip_cam.c（否则 USART3_IRQHandler 重复）。
*
* 协议（读帧，模块主动上报，11 字节）：
*   0x55 | TYPE | DATA1L DATA1H DATA2L DATA2H DATA3L DATA3H DATA4L DATA4H | SUM
*   SUM = (0x55 + TYPE + 8个数据字节) 的低 8 位；数据为有符号 short，低字节在前。
*   需要的数据帧：0x51 加速度 / 0x52 角速度 / 0x53 角度 / 0x54 磁场
*
* 换算：
*   角速度 = short/32768 × 2000°/s；角度 = short/32768 × 180°；
*   加速度 = short/32768 × 16g；磁场 = short（LSB 原始）
*
* ⚠ 上电配置：模块出厂默认 9600bps + 10Hz，**请先用上位机把模块配成 115200 + 200Hz +
*   输出内容 RSW=0x1E（ACC+GYRO+ANGLE+MAG）并 SAVE**，再交给本驱动（固定 115200 接收）。
*   （200Hz 让陀螺数据更密，配合 nav_ekf 的 100Hz 融合，航向积分更准）
*   本驱动另提供 imu10_write_reg()/imu10_zero_yaw() 等偶发配置指令（需模块已是 115200）。
*********************************************************************************************************************/
#ifndef __IMU10_H
#define __IMU10_H

#include "main.h"

/* ---- 总开关：1 = 启用（USART3 给 IMU），0 = 禁用（集成时废弃 grip_cam 后开 1）---- */
#ifndef IMU10_ENABLE
#define IMU10_ENABLE 1
#endif

/* ---- 串口 / 缓冲 ---- */
#define IMU10_UART          USART3
#define IMU10_BAUD          115200u
#define IMU10_RX_BUF_SIZE   1024u       /* 必须是 2 的幂 */

/* ---- 帧常量 ---- */
#define IMU10_FRAME_LEN     11u
#define IMU10_HEAD          0x55u

/* ---- 写寄存器指令（帧头 0xFF 0xAA + ADDR + DATAL + DATAH）---- */
#define IMU10_W_HEAD0       0xFFu
#define IMU10_W_HEAD1       0xAAu

/* ---- 常用寄存器地址 ---- */
#define IMU10_REG_BAUD      0x04u       /* 波特率 */
#define IMU10_REG_RRATE     0x03u       /* 输出速率 */
#define IMU10_REG_CALSW     0x01u       /* 校准/置零 */
#define IMU10_REG_KEY       0x69u       /* 解锁（写 0xB588） */

/* ---- 解析结果（换算后的物理量）---- */
extern volatile float imu10_acc[3];     /* 加速度 g */
extern volatile float imu10_gyro[3];    /* 角速度 °/s */
extern volatile float imu10_euler[3];   /* 角度 °（Roll/Pitch/Yaw，Yaw 为磁北绝对航向） */
extern volatile float imu10_mag[3];     /* 磁场 LSB 原始 */

/* ---- 诊断 ---- */
extern volatile uint32_t imu10_rx_bytes;    /* 累计收字节 */
extern volatile uint32_t imu10_frame_count; /* 有效帧数 */
extern volatile uint32_t imu10_err_count;   /* 校验失败帧数 */

void imu10_init(void);              /* 初始化 USART3，必须 SystemClock_Config 之后 */
void imu10_process(void);           /* 主循环调：解析环形缓冲（非阻塞）*/

/* ---- 偶发配置指令（需先 imu10_send_unlock()，且模块已是 115200）---- */
void imu10_send_unlock(void);                       /* KEY 写 0xB588 解锁 */
void imu10_write_reg(uint8_t reg, uint16_t val);    /* 写寄存器 */
void imu10_set_rate(uint8_t code);                  /* 输出速率，0x09=100Hz，0x0B=200Hz */
void imu10_set_baud(uint8_t code);                  /* 波特率，0x06=115200 */
void imu10_zero_yaw(void);                          /* 航向角置零 */

#endif /* __IMU10_H */
