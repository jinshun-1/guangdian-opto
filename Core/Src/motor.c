/*********************************************************************************************************************
* 四轮麦轮电机驱动 —— 实现
* 通道映射 / 单位说明见 motor.h
*********************************************************************************************************************/

#include "motor.h"
#include "f103_uart.h"

/* 缓存四轮速度（mm/s，-1000~1000），下标用 MOTOR_WHEEL_* */
static int16_t s_wheel[4] = {0, 0, 0, 0};

/* ---------- 限幅 ---------- */
static int16_t motor_clamp_speed(int16_t v)
{
    if(v >  (int16_t)MOTOR_SPEED_MAX) { return  (int16_t)MOTOR_SPEED_MAX; }
    if(v < -(int16_t)MOTOR_SPEED_MAX) { return -(int16_t)MOTOR_SPEED_MAX; }
    return v;
}

/* ---------- 初始化：发一次零速度刹车 ---------- */
void motor_init(void)
{
    s_wheel[MOTOR_WHEEL_FL] = 0;
    s_wheel[MOTOR_WHEEL_FR] = 0;
    s_wheel[MOTOR_WHEEL_RL] = 0;
    s_wheel[MOTOR_WHEEL_RR] = 0;
    motor_flush();
}

/* ---------- 四轮速度设置（mm/s）---------- */
void motor_set_wheels(int16_t fl, int16_t fr, int16_t rl, int16_t rr)
{
    s_wheel[MOTOR_WHEEL_FL] = motor_clamp_speed(fl);
    s_wheel[MOTOR_WHEEL_FR] = motor_clamp_speed(fr);
    s_wheel[MOTOR_WHEEL_RL] = motor_clamp_speed(rl);
    s_wheel[MOTOR_WHEEL_RR] = motor_clamp_speed(rr);
}

/* ---------- 下发：合并成一条 $spd（按通道映射）---------- */
void motor_flush(void)
{
    f103_send_spd(s_wheel[MOTOR_WHEEL_FL],   /* m1 = 左前 FL */
                  s_wheel[MOTOR_WHEEL_RL],   /* m2 = 左后 RL */
                  s_wheel[MOTOR_WHEEL_FR],   /* m3 = 右前 FR */
                  s_wheel[MOTOR_WHEEL_RR]);  /* m4 = 右后 RR */
}

/* ---------- 旧两轮接口（duty 0~10000 → /10 得 mm/s，兼容，底盘改造后删除）---------- */
void motor_set_left(int16_t duty)
{
    int16_t spd = (int16_t)(duty / 10);
    s_wheel[MOTOR_WHEEL_FL] = motor_clamp_speed(spd);
    s_wheel[MOTOR_WHEEL_RL] = motor_clamp_speed(spd);
}

void motor_set_right(int16_t duty)
{
    int16_t spd = (int16_t)(duty / 10);
    s_wheel[MOTOR_WHEEL_FR] = motor_clamp_speed(spd);
    s_wheel[MOTOR_WHEEL_RR] = motor_clamp_speed(spd);
}
