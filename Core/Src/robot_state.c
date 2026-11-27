/*********************************************************************************************************************
* 整车状态机调度 —— 智能车光电象棋对抗 实现
* 状态 / 场地 / 接口见 robot_state.h
*
* 控制策略（双杆围栏精准转运单枚己方棋）：
*   SEEK：视觉挑一枚己方棋，导航到它跟前
*   ALIGN：张开双杆，麦轮横移对准，让目标棋进入两杆之间
*   PUSH：双杆合拢成围栏（留间隙不夹紧），推着棋贴地滑入己方球门，推完张开回 SEEK
*
* 依赖：nav_ekf（位姿）、vision（棋子列表）、mecanum（麦轮）、motor（四轮下发）、servo（双杆围栏）。
* ⚠ 像素→世界坐标（单应性 H）暂用占位，现场标定后填 vision 的单应性变换。
*********************************************************************************************************************/

#include "robot_state.h"
#include "nav_ekf.h"
#include "vision.h"
#include "mecanum.h"
#include "motor.h"
#include "servo.h"
#include "f103_uart.h"
#include "optical_flow.h"
#include "imu10.h"
#include "oled.h"
#include <math.h>
#include <stdio.h>

/* ---- 抽签按键（原 control.h 的 CTRL_BTN1/2/3，接 GND，内部上拉）---- */
#define CTRL_BTN1_PORT      GPIOC
#define CTRL_BTN1_PIN       GPIO_PIN_1
#define CTRL_BTN2_PORT      GPIOC
#define CTRL_BTN2_PIN       GPIO_PIN_2
#define CTRL_BTN3_PORT      GPIOC
#define CTRL_BTN3_PIN       GPIO_PIN_3

/* 按键 GPIO 由 CubeMX 的 MX_GPIO_Init() 统一配置（PC1/PC2/PC3 = 上拉输入），
   这里只保留宏定义供 btn_edge() 使用。 */

/* ---- 状态 / 阵营 ---- */
static robot_state_t s_state = ROBOT_STATE_IDLE;
static robot_team_t  s_team  = ROBOT_TEAM_RED;

/* ---- 菜单 ---- */
static robot_team_t s_menu_team = ROBOT_TEAM_RED;
static uint8_t      s_btn1_last = 1, s_btn2_last = 1, s_btn3_last = 1;
static uint8_t      s_status_screen = 0;    /* 0 = 还没从菜单切到状态页 */
static uint32_t     s_status_tick   = 0;

/* ---- 导航目标（目标棋世界坐标）---- */
static float   s_target_x    = 0.0f;     /* 目标棋世界坐标 m */
static float   s_target_y    = 0.0f;

/* ---- PUSH / ALIGN 计时 ---- */
static uint32_t s_push_tick   = 0;
static uint8_t  s_align_phase = 0;      /* 0=横移对准 1=前进让棋进入双杆 */
static uint32_t s_align_tick  = 0;
static uint8_t  s_collect_cnt = 0;      /* 已收集的己方棋数（转运目标 COLLECT_TARGET） */

/* ---- 导航速度参数 ---- */
#define NAV_SPEED_MMPS      300         /* 导航前进速度 mm/s */
#define PUSH_SPEED_MMPS     400         /* 推球前进速度 mm/s */
#define MAX_W_RPS           2.0f        /* 最大转向角速度 rad/s */
#define ANGLE_KP            3.0f        /* 航向 P 增益 */
#define ANGLE_KD            0.2f        /* 航向角速度阻尼（等效 D，抑制原地转过冲） */
#define NAV_SLOW_DIST_M     0.3f        /* 接近目标多少米开始减速 */
#define NAV_MIN_SPEED_MMPS  100         /* 减速下限 mm/s */
#define PUSH_Y_TOL_M        0.15f       /* 推球门 Y 对准容差 m（±150mm） */
#define PUSH_Y_KP           1.5f        /* 推球门 Y 横移 P 增益 */
#define MAX_VY_MMPS         250         /* 横移最大速度 mm/s */
#define ALIGN_REACH_M       0.15f       /* ALIGN：车离棋此距离内算到位，棋进入双杆 m */
#define ALIGN_PX_TOL        40          /* ALIGN：棋像素 cx 离画面中心 ±40px 算对准 */
#define ALIGN_VY_KP         1.0f        /* ALIGN：像素偏移 → 横移速度增益 mm/s per px */
#define COLLECT_TARGET      3           /* 一次转运收集的己方棋数（2~3 个） */

/* ================================================================================================
 *  底层：车体速度下发
 * ================================================================================================ */
static void chassis_drive(float vx_mmps, float vy_mmps, float w_rps)
{
    int16_t wheels[4];
    mecanum_inverse(vx_mmps, vy_mmps, w_rps, wheels);
    motor_set_wheels(wheels[0], wheels[1], wheels[2], wheels[3]);
    motor_flush();
}

static void chassis_stop(void)
{
    motor_set_wheels(0, 0, 0, 0);
    motor_flush();
}

/* 航向控制：P + 角速度阻尼（等效 PD）。
   用陀螺角速度反馈代替误差微分，抑制原地转过冲且抗噪 */
static float yaw_control_w(float err)
{
    float gyro_z = imu10_gyro[2] * NAV_DEG2RAD * NAV_GYRO_SIGN;   /* °/s → rad/s，符号同 nav_ekf */
    float w = err * ANGLE_KP - gyro_z * ANGLE_KD;

    if(w >  MAX_W_RPS) { w =  MAX_W_RPS; }
    if(w < -MAX_W_RPS) { w = -MAX_W_RPS; }
    return w;
}

/* 己方棋 side：红队=0 白队=1 */
static uint8_t my_side(void)
{
    return (s_team == ROBOT_TEAM_RED) ? 0u : 1u;
}

/* 己方球门口 X */
static float my_goal_mouth_x(void)
{
    return (s_team == ROBOT_TEAM_RED) ? GOAL_MOUTH_RED_X : GOAL_MOUTH_BLUE_X;
}

/* ================================================================================================
 *  像素 → 世界坐标（单应性占位，现场标定后替换）
 * ================================================================================================ */
static void pixel_to_world(uint16_t u, uint16_t v, float *wx, float *wy)
{
    /* TODO 占位：单应性 H 未标定。
       当前简化：假设相机俯视、像素坐标与地面坐标近似线性。
       现场标定后改成 H 矩阵变换（见方案里的单应性标定）。 */
    float x = nav_ekf_get_x();
    float y = nav_ekf_get_y();
    float yaw = nav_ekf_get_yaw();

    /* 粗估：画面中心往前 0.3m，1 像素 ≈ 2mm（待实测） */
    float dx = ((float)u - 960.0f) * 0.002f;
    float dy = ((float)v - 540.0f) * 0.002f;
    float fwd = 0.3f;

    /* 车体坐标（前 X、左 Y）→ 世界坐标 */
    *wx = x + fwd * cosf(yaw) - dx * sinf(yaw) + dy * cosf(yaw);
    *wy = y + fwd * sinf(yaw) + dx * cosf(yaw) + dy * sinf(yaw);
}

/* ================================================================================================
 *  状态切换
 * ================================================================================================ */
static void enter_idle(void)
{
    chassis_stop();
    s_state = ROBOT_STATE_IDLE;
}

static void enter_seek(void)
{
    /* 已收集了棋 → 半开（框住已收集的、留开口找下一个）；否则全张 */
    if(s_collect_cnt > 0) { servo_half(); }
    else                  { servo_open(); }

    s_target_x    = 0.0f;
    s_target_y    = 0.0f;
    s_state       = ROBOT_STATE_SEEK;
}

static void enter_align(void)
{
    servo_open();               /* 张开双杆，准备让棋进入两杆之间 */
    s_align_phase = 0;
    s_state = ROBOT_STATE_ALIGN;
}

static void enter_push(void)
{
    servo_fence();              /* 双杆合拢成围栏（留间隙框住棋，不夹紧） */
    s_push_tick = HAL_GetTick();
    s_state = ROBOT_STATE_PUSH;
}

/* ================================================================================================
 *  菜单（IDLE）：PC1 切换发车区，PC3 确认
 * ================================================================================================ */
static uint8_t btn_edge(uint8_t *last, GPIO_TypeDef *port, uint16_t pin)
{
    uint8_t cur     = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 0u : 1u;
    uint8_t pressed = (*last == 1u && cur == 0u);
    *last = cur;
    return pressed;
}

static void menu_step(void)
{
    s_status_screen = 0;

    if(btn_edge(&s_btn1_last, CTRL_BTN1_PORT, CTRL_BTN1_PIN))
    {
        s_menu_team = (s_menu_team == ROBOT_TEAM_RED) ? ROBOT_TEAM_BLUE : ROBOT_TEAM_RED;
    }

    if(btn_edge(&s_btn3_last, CTRL_BTN3_PORT, CTRL_BTN3_PIN))
    {
        /* 确认：设阵营 + 初始位姿 + 进入 SEEK 找棋 */
        s_team = s_menu_team;

        if(s_team == ROBOT_TEAM_RED)
        {
            nav_ekf_init(START_RED_X, START_RED_Y, START_RED_YAW);
        }
        else
        {
            nav_ekf_init(START_BLUE_X, START_BLUE_Y, START_BLUE_YAW);
        }

        enter_seek();
        return;
    }

    /* 全中文菜单：16x16 字模，一行 8 个汉字，共 4 行 */
    OLED_NewFrame();
    OLED_PrintString(32,  0, "光电象棋", &font16x16, OLED_COLOR_NORMAL);
    OLED_PrintString(28, 16, (s_menu_team == ROBOT_TEAM_RED) ? "阵营:红方" : "阵营:蓝方",
                     &font16x16, OLED_COLOR_NORMAL);
    OLED_PrintString(28, 32, (s_menu_team == ROBOT_TEAM_RED) ? "球门:左侧" : "球门:右侧",
                     &font16x16, OLED_COLOR_NORMAL);
    /* "KEY1切换KEY3开始" = 4×8 + 32 + 4×8 + 32 = 128px，正好铺满，不能再加空格 */
    OLED_PrintString( 0, 48, "KEY1切换KEY3开始", &font16x16, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
}

/* ================================================================================================
 *  状态页（非 IDLE 的 OLED 显示，~10Hz）
 * ================================================================================================ */
static void status_show_step(uint32_t now)
{
    char s[22];

    if(!s_status_screen)
    {
        s_status_screen = 1;
        s_status_tick   = 0;        /* 强制本拍立刻画一次 */
    }

    /* 5Hz 足够看数；16px 字体占 6 页，刷一次约 17ms，100ms 周期的话会吃掉两成 CPU */
    if((now - s_status_tick) < 200u) { return; }
    s_status_tick = now;

    /* 状态页保持 ASCII：16 像素高的等宽字体，一行 16 个字符，信息密度比汉字高 */
    OLED_NewFrame();

    {
        const char *name = "IDLE";
        if(s_state == ROBOT_STATE_SEEK)       { name = "SEEK"; }
        else if(s_state == ROBOT_STATE_ALIGN) { name = "ALIGN"; }
        else if(s_state == ROBOT_STATE_PUSH)  { name = "PUSH"; }

        sprintf(s, "%s %d %d", name,
                (int)(nav_ekf_get_x() * 100.0f),
                (int)(nav_ekf_get_y() * 100.0f));
        OLED_PrintASCIIString(0, 0, s, &afont16x8, OLED_COLOR_NORMAL);
    }

    sprintf(s, "YAW %d", (int)(nav_ekf_get_yaw() * 57.29578f));
    OLED_PrintASCIIString(0, 16, s, &afont16x8, OLED_COLOR_NORMAL);

    sprintf(s, "VIS %d", (int)vision_count);
    OLED_PrintASCIIString(0, 32, s, &afont16x8, OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}

/* ================================================================================================
 *  ALIGN：张开双杆，麦轮横移对准，让目标棋进入两杆之间
 * ================================================================================================ */
static void align_step(void)
{
    int   i, best_i = -1;
    float best_err = 1e9f, cx_err = 0.0f;

    if(!nav_ekf_calibrated())
    {
        chassis_stop();
        return;
    }

    /* 找离画面中心最近的己方棋，用它的像素 cx 做横移对准 */
    for(i = 0; i < (int)vision_count; i++)
    {
        if(vision_pieces[i].side != my_side()) { continue; }
        {
            float e = fabsf((float)vision_pieces[i].cx - 960.0f);
            if(e < best_err)
            {
                best_err = e;
                best_i   = i;
                cx_err   = (float)vision_pieces[i].cx - 960.0f;
            }
        }
    }

    /* 没看到己方棋：回 SEEK 重新找 */
    if(best_i < 0)
    {
        enter_seek();
        return;
    }

    switch(s_align_phase)
    {
    case 0:     /* 横移对准：棋像素 cx 到画面中心（方向反了就把 ALIGN_VY_KP 改负） */
        if(fabsf(cx_err) <= (float)ALIGN_PX_TOL)
        {
            s_align_phase = 1;
            s_align_tick  = HAL_GetTick();
        }
        else
        {
            float vy = cx_err * ALIGN_VY_KP;
            if(vy >  MAX_VY_MMPS) { vy =  MAX_VY_MMPS; }
            if(vy < -MAX_VY_MMPS) { vy = -MAX_VY_MMPS; }
            chassis_drive(0.0f, vy, yaw_control_w(0.0f));
        }
        break;

    case 1:     /* 慢速前进让棋进入双杆，固定时间后收集成功 */
        chassis_drive((float)NAV_MIN_SPEED_MMPS, cx_err * ALIGN_VY_KP, yaw_control_w(0.0f));
        if((HAL_GetTick() - s_align_tick) >= 500u)
        {
            s_collect_cnt++;             /* 收集成功 +1 */
            if(s_collect_cnt >= COLLECT_TARGET)
            {
                enter_push();            /* 收集满，转运到球门 */
            }
            else
            {
                enter_seek();            /* 继续找下一个己方棋 */
            }
        }
        break;
    }
}

/* ================================================================================================
 *  SEEK：找己方棋并导航
 * ================================================================================================ */
static void seek_step(void)
{
    float x, y, yaw;
    int   i;

    /* ⚠ 标定未完成（上电后约 1s，车必须静止）：停车等待，不导航 */
    if(!nav_ekf_calibrated())
    {
        chassis_stop();
        return;
    }

    x = nav_ekf_get_x();
    y = nav_ekf_get_y();
    yaw = nav_ekf_get_yaw();

    /* 1. 从视觉找己方棋（找离己方球门最近的那枚） */
    int   best_i = -1;
    float best_d = 0.0f;

    for(i = 0; i < (int)vision_count; i++)
    {
        if(vision_pieces[i].side != my_side()) { continue; }   /* 只要己方棋 */

        float wx, wy;
        pixel_to_world(vision_pieces[i].cx, vision_pieces[i].cy, &wx, &wy);

        float dg = fabsf(wx - my_goal_mouth_x());   /* 离己方球门越近越好推 */
        if(best_i < 0 || dg < best_d)
        {
            best_i = i;
            best_d = dg;
            s_target_x = wx;
            s_target_y = wy;
        }
    }

    /* 2. 没有己方棋：原地缓慢转，扫视找 */
    if(best_i < 0)
    {
        chassis_drive(0.0f, 0.0f, 0.6f);
        return;
    }

    /* 3. 导航到目标棋 */
    {
        float dx = s_target_x - x;
        float dy = s_target_y - y;
        float dist = sqrtf(dx * dx + dy * dy);
        float heading = atan2f(dy, dx);
        float err = nav_wrap_pi(heading - yaw);

        if(dist <= ALIGN_REACH_M)
        {
            /* 到棋前，进 ALIGN（张开双杆横移对准） */
            enter_align();
            return;
        }

        if(fabsf(err) > 0.1f)
        {
            /* 航向优先：先原地转对准（P + 角速度阻尼） */
            chassis_drive(0.0f, 0.0f, yaw_control_w(err));
        }
        else
        {
            /* 对准了，直行（带一点航向微调）；接近目标减速，避免冲过头 */
            float vx = (float)NAV_SPEED_MMPS;

            if(dist < NAV_SLOW_DIST_M)
            {
                vx = (float)NAV_SPEED_MMPS * (dist / NAV_SLOW_DIST_M);
                if(vx < (float)NAV_MIN_SPEED_MMPS) { vx = (float)NAV_MIN_SPEED_MMPS; }
            }
            chassis_drive(vx, 0.0f, yaw_control_w(err));
        }
    }
}

/* ================================================================================================
 *  PUSH：对准推球方向，正面直推
 * ================================================================================================ */
static void push_step(void)
{
    float x = nav_ekf_get_x();
    float y = nav_ekf_get_y();
    float yaw = nav_ekf_get_yaw();

    /* 车头目标航向：朝球门（甲队朝 -X = π，乙队朝 +X = 0） */
    float yaw_target = (s_team == ROBOT_TEAM_RED) ? NAV_PI : 0.0f;
    float err_yaw = nav_wrap_pi(yaw_target - yaw);

    /* dir = cos(目标航向)：甲队 -1、乙队 +1，用于横移符号修正 */
    int8_t dir = (s_team == ROBOT_TEAM_RED) ? -1 : 1;

    /* Y 对准球门中心（±150mm），防止棋推到球门边缘压线/跑出不计分。
       ⚠ 车体"横移左"在世界系的方向 = 世界+Y × cos(yaw)：车头朝左(π)时翻转，
       所以 vy 要乘 dir 修正符号 */
    float err_y = GOAL_MOUTH_Y - y;
    float vy = err_y * PUSH_Y_KP * (float)dir;
    if(vy >  MAX_VY_MMPS) { vy =  MAX_VY_MMPS; }
    if(vy < -MAX_VY_MMPS) { vy = -MAX_VY_MMPS; }

    /* 前进朝球门推（车头已朝球门，vx 恒正）；Y 误差大时减速，先横移对准再全速冲入 */
    float vx = (float)PUSH_SPEED_MMPS;
    if(fabsf(err_y) > PUSH_Y_TOL_M) { vx *= 0.6f; }

    /* 麦轮三自由度：前进 + 横移对准 + 航向锁定 */
    chassis_drive(vx, vy, yaw_control_w(err_yaw));

    /* 判定推进门：车越过球门口 X（棋在车头前，随之进区） */
    uint8_t done = 0;
    if(s_team == ROBOT_TEAM_RED)
    {
        if(x <= GOAL_MOUTH_RED_X) { done = 1; }
    }
    else
    {
        if(x >= GOAL_MOUTH_BLUE_X) { done = 1; }
    }

    /* 兜底超时 */
    if((HAL_GetTick() - s_push_tick) >= 6000u) { done = 1; }

    if(done)
    {
        chassis_stop();
        s_collect_cnt = 0;  /* 围栏清空，收集计数归零 */
        enter_seek();       /* 推完继续找下一批 */
    }
}

/* ================================================================================================
 *  对外接口
 * ================================================================================================ */
void robot_state_init(void)
{
    /* 按键 PC1/PC2/PC3 的上拉输入已由 CubeMX 的 MX_GPIO_Init() 配好，这里不再碰 GPIO */

    s_state = ROBOT_STATE_IDLE;
    s_team  = ROBOT_TEAM_RED;
    chassis_stop();
}

void robot_state_task(void)
{
    uint32_t now = HAL_GetTick();

    /* ① 串口解析（F103 编码器 / K230 视觉 / 光流 / IMU）
          ⚠ 融合定位 nav_ekf 已在 TIM6 中断里跑（nav_ekf_init 启动），这里不用调 */
    f103_uart_process();
    vision_process();
    optflow_process();
    imu10_process();

    /* ② 状态机 */
    switch(s_state)
    {
    case ROBOT_STATE_IDLE:  menu_step();                          break;
    case ROBOT_STATE_SEEK:  seek_step();    status_show_step(now); break;
    case ROBOT_STATE_ALIGN: align_step();   status_show_step(now); break;
    case ROBOT_STATE_PUSH:  push_step();    status_show_step(now); break;
    default:                s_state = ROBOT_STATE_IDLE;            break;
    }
}

robot_state_t robot_state_get(void)
{
    return s_state;
}
