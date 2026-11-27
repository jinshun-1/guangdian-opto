/*********************************************************************************************************************
* 四轮麦轮电机驱动 —— STM32F407 HAL
*
* 驱动方式：F407 通过 USART2 下发 `$spd:m1,m2,m3,m4#` 速度指令给 F103 驱动板
*   （F103 自带 MCU + 编码器轮速 PID，F407 只下目标速度 mm/s）。
*   本模块只做：四轮速度缓存 + 按通道映射合并成一条 $spd 下发。
*
* ⚠⚠ 通道映射（2026-11-24 用户确认，F103 驱动板接线顺序）：
*     m1 = 左前(FL)   m2 = 左后(RL)   m3 = 右前(FR)   m4 = 右后(RR)
*   即下发 f103_send_spd(FL, RL, FR, RR)；编码器 f103_mall[0..3] 也是这个顺序。
*
* 速度单位：mm/s（-1000~1000，直接对应 $spd 协议，不用 duty 换算）。
*********************************************************************************************************************/
#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

/* 单轮最大速度 mm/s（$spd 协议上限） */
#define MOTOR_SPEED_MAX     1000

/* ---- 物理轮下标（本模块内部统一用，见 motor.c 的 s_wheel[]） ---- */
#define MOTOR_WHEEL_FL      0   /* 左前 */
#define MOTOR_WHEEL_FR      1   /* 右前 */
#define MOTOR_WHEEL_RL      2   /* 左后 */
#define MOTOR_WHEEL_RR      3   /* 右后 */

/* ---- F103 通道索引（f103_mall[] / $spd 的 m1~m4 位置） ---- */
#define F103_CH_FL          0   /* m1 = 左前 */
#define F103_CH_RL          1   /* m2 = 左后 */
#define F103_CH_FR          2   /* m3 = 右前 */
#define F103_CH_RR          3   /* m4 = 右后 */

void    motor_init(void);

/* 四轮速度设置（mm/s），物理轮序 [FL, FR, RL, RR]，只缓存，配合 motor_flush */
void    motor_set_wheels(int16_t fl, int16_t fr, int16_t rl, int16_t rr);

/* 把缓存四轮速度合并成一条 $spd 下发（按通道映射 m1=FL m2=RL m3=FR m4=RR） */
void    motor_flush(void);

/* ---- 旧两轮接口（duty 0~10000，兼容现有 chassis.c，底盘改造完成后删除） ---- */
void    motor_set_left(int16_t duty);    /* 左侧两轮（FL+RL）同速 */
void    motor_set_right(int16_t duty);   /* 右侧两轮（FR+RR）同速 */

#endif
