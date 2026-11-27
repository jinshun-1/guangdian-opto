/*********************************************************************************************************************
* 本地融合定位模块 —— 光流 + 编码器(四轮麦轮) + IMU(10轴)，输出世界系位姿 [x, y, yaw]（m / 弧度）
*
* 数据源：
*   · 光流 UP-F7：车体位移 dx/dy（mm，免疫打滑，主位移源）
*   · 编码器 ×4：F103 $MAll 四路累计 → 麦轮正运动学 → 车体速度 vx/vy/ω（兜底位移 + 转弯航向）
*   · IMU 10轴：陀螺 gyro_z（°/s，航向主力，上电静止标定零偏）
*
* 算法（100Hz，TIM6 定时器中断驱动，dt 固定）：
*   1. 编码器差分 → 麦轮正运动学 → vx/vy/ω
*   2. 航向：陀螺积分（减零偏）为主，转弯时改用编码器 ω（自适应 α）
*   3. 位移：光流位移（主）与编码器位移（兜底）按 valid 动态加权
*   4. 车体位移 → 世界坐标（yaw 旋转，中点法积分）
*   5. ZUPT：静止冻结位置 + 缓慢跟踪陀螺零偏
*
* ⚠ 只输出位姿，不做路径规划/控制（那是上层状态机的事）。
* ⚠ 磁力计绝对航向修正暂未接入（需磁场标定 + 磁北→场地对齐），留作后续升级。
* ⚠ 所有角度用 nav_wrap_pi() 包裹。
* ⚠ 融合在 TIM6 中断里跑（100Hz），主循环不用再调；dt 用固定值 NAV_EKF_DT，
*   不受主循环刷屏抖动影响。
*********************************************************************************************************************/
#ifndef __NAV_EKF_H
#define __NAV_EKF_H

#include "main.h"

/* ---- 单位换算 ---- */
#define NAV_PI              3.14159265f
#define NAV_DEG2RAD         0.01745329252f
#define NAV_RAD2DEG         57.295779513f

static inline float nav_wrap_pi(float a)
{
    while(a >  NAV_PI) { a -= 2.0f * NAV_PI; }
    while(a < -NAV_PI) { a += 2.0f * NAV_PI; }
    return a;
}

/* ---- 融合频率（TIM6 中断，改这里调快慢）---- */
#define NAV_EKF_RATE_HZ     100u    /* 融合频率 Hz（100/200） */
#define NAV_EKF_DT          (1.0f / (float)NAV_EKF_RATE_HZ)  /* 固定 dt，s */

/* ---- 编码器标定（上车实测）---- */
#define NAV_MM_PER_PULSE        0.15f   /* 每脉冲地面位移 mm（75mm 轮，跑 1m 数脉冲反推） */
#define NAV_ENC_SIGN            1.0f    /* ±1：前进时位移应为正 */

/* ---- 陀螺符号：车逆时针转 yaw 应增大 ---- */
#define NAV_GYRO_SIGN           1.0f

/* ---- 零偏标定（上电静止约 1s）---- */
#define NAV_CALIB_SAMPLES       100u    /* 100 拍 × 10ms = 1s */
#define NAV_CALIB_STD_MAX       0.005f  /* 静止陀螺标准差上限，rad/s */

/* ---- 航向融合（自适应 α）---- */
#define NAV_ALPHA_STRAIGHT      1.0f    /* 直行：陀螺 */
#define NAV_ALPHA_TURN          0.0f    /* 转弯：编码器（脉冲实打实，陀螺有毛刺） */
#define NAV_TURN_W_THRESH_RPS   0.1f    /* |ω_enc| 超过它判转弯，rad/s */

/* ---- 位移融合：光流权重（valid 时），失效时自动降到 0 ---- */
#define NAV_FLOW_WEIGHT         0.8f    /* 直行：光流主（免疫打滑） */
#define NAV_FLOW_WEIGHT_TURN    0.3f    /* 转弯：光流降权（光流把旋转误测成平移） */

/* ---- 磁力计慢修正（绝对航向锚点，压陀螺长期漂移）----
   ⚠ 前提：模块用 9 轴算法（AXIS6=0 默认），imu10_euler[2] 是磁北绝对航向；
     若设成 6 轴算法，euler[2] 也是积分航向，此修正会失效。
   ⚠ 磁北→场地 offset 用"相对磁航向"自动消除（上电记录初始磁航向，只取变化量） */
#define NAV_MAG_ENABLE          1       /* 1 = 启用磁力计航向慢修正 */
#define NAV_MAG_K               0.0005f /* 磁力计修正增益（很小，慢速压漂移） */
#define NAV_MAG_PERIOD          10u     /* 每 10 个融合周期修正一次（100Hz → 10Hz） */
#define NAV_MAG_MOVE_MMPS       150.0f  /* 车速超过它暂停修正（电机干扰磁力计） */

/* ---- ZUPT ---- */
#define NAV_ZUPT_DS_THRESH_M    0.0005f /* 位移增量阈值 m（0.5mm） */
#define NAV_ZUPT_GYRO_THRESH    0.02f   /* 陀螺角速度阈值 rad/s（约 1.15°/s） */
#define NAV_ZUPT_STATIC_SAMPLES 10u
#define NAV_ZUPT_BIAS_TRACK     0.001f

/* ---- 接口 ---- */
void     nav_ekf_init(float x0, float y0, float yaw0);  /* 设初值并启动 TIM6 中断开始标定 */
void     nav_ekf_step(void);          /* TIM6 中断里调，跑一拍融合（勿在主循环调） */
float    nav_ekf_get_x(void);          /* m */
float    nav_ekf_get_y(void);          /* m */
float    nav_ekf_get_yaw(void);        /* rad */
uint8_t  nav_ekf_calibrated(void);     /* 零偏标定是否完成 */

#endif /* __NAV_EKF_H */
