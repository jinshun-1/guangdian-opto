/*********************************************************************************************************************
* 双杆围栏推板舵机驱动 —— 实现
* 接线 / 作用 / PWM 说明见 servo.h
*********************************************************************************************************************/

#include "servo.h"
#include "tim.h"        /* htim2 */

void servo_init(void)
{
    /* PSC / ARR / PWM 模式 / 初始脉宽全部由 CubeMX 的 MX_TIM2_Init 配好了
       （PSC=83 → 1MHz 计数，ARR=19999 → 50Hz，CH1/CH2 = PWM mode 1，Pulse=1200/1800）。
       ⚠ 但 MX_TIM2_Init 只配置、不启动，也不会打开 CC1E/CC2E，所以这里补两行启动。
       上电默认停在"围栏"位，和 CubeMX 里的 Pulse 初值一致。*/
    servo_set_us(SERVO_FENCE_L_US, SERVO_FENCE_R_US);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}

void servo_set_us(uint16_t left_us, uint16_t right_us)
{
    if(left_us  < 500u)  { left_us  = 500u; }
    if(left_us  > 2500u) { left_us  = 2500u; }
    if(right_us < 500u)  { right_us = 500u; }
    if(right_us > 2500u) { right_us = 2500u; }

    TIM2->CCR1 = left_us;
    TIM2->CCR2 = right_us;
}

void servo_open(void)
{
    servo_set_us(SERVO_OPEN_L_US, SERVO_OPEN_R_US);
}

void servo_fence(void)
{
    servo_set_us(SERVO_FENCE_L_US, SERVO_FENCE_R_US);
}

void servo_half(void)
{
    servo_set_us(SERVO_HALF_L_US, SERVO_HALF_R_US);
}
