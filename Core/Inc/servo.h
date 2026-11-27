/*********************************************************************************************************************
* 双杆围栏推板舵机驱动 —— 两个 MG90S，TIM2 硬件 PWM
*
* 接线：
*   左杆信号 → PA15（TIM2_CH1）
*   右杆信号 → PB3 （TIM2_CH2）
*   ⚠ PA15(JTDI)/PB3(JTDO) 原为 JTAG 脚，复用为 TIM2 后 JTAG 不可用；
*     SWD（PA13=SWDIO / PA14=SWCLK）仍可用，下载/调试不受影响。
*   ⚠ 舵机供电单独（MG90S 堵转电流大，别从 MCU 3.3V 取电，会拉复位）
*
* 作用：双杆松散引导棋子（围栏式推板），全程不夹紧、棋子贴地滑动。
*   · 张开：两杆分开，让目标棋进入两杆之间
*   · 围栏：两杆合拢到"留间隙"（内宽 > 棋子 67mm），框住棋但绝不夹紧
*
* PWM：50Hz，脉宽 500~2500us（MG90S 0°~180°）
*********************************************************************************************************************/
#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"

/* ---- 角度/脉宽（⚠ 上车实测调！）---- */
#define SERVO_OPEN_L_US     2300u   /* 左杆张开脉宽 us */
#define SERVO_OPEN_R_US     700u    /* 右杆张开脉宽 us */
#define SERVO_FENCE_L_US    1200u   /* 左杆围栏脉宽 us（留间隙，不夹紧） */
#define SERVO_FENCE_R_US    1800u   /* 右杆围栏脉宽 us（留间隙，不夹紧） */
#define SERVO_HALF_L_US     1600u   /* 左杆半开脉宽 us（收集了棋，留开口找下一个） */
#define SERVO_HALF_R_US     1400u   /* 右杆半开脉宽 us */

void servo_init(void);                          /* 初始化 TIM2 PWM，上电默认围栏 */
void servo_open(void);                          /* 双杆张开（入抓） */
void servo_fence(void);                         /* 双杆围栏（留间隙框住） */
void servo_half(void);                          /* 双杆半开（框住已收集，留开口） */
void servo_set_us(uint16_t left_us, uint16_t right_us);

#endif /* __SERVO_H */
