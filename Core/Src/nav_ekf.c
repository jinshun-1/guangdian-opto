/*********************************************************************************************************************
* 本地融合定位模块 —— 实现
* 算法 / 参数说明见 nav_ekf.h
*
* 编码器通道映射（见 motor.h / f103_uart.h）：
*   f103_mall[0]=M1=左前(FL)  [1]=M2=左后(RL)  [2]=M3=右前(FR)  [3]=M4=右后(RR)
*
* ⚠ 融合在 TIM6 中断里跑（NAV_EKF_RATE_HZ），dt 固定，不依赖主循环。
* ⚠ 共享变量说明：
*   · imu10_gyro / f103_mall：主循环解析写、本中断读（volatile，读原子）
*   · 光流累计 s_acc_*：主循环 optflow_process 累加、本中断 optflow_consume 消费，
*     累加处已加临界区（见 optical_flow.c）
*   · s_x/s_y/s_yaw：本中断写、主循环读（volatile）
*********************************************************************************************************************/

#include "nav_ekf.h"
#include "imu10.h"
#include "optical_flow.h"
#include "f103_uart.h"
#include "mecanum.h"
#include "motor.h"
#include "tim.h"        /* htim6 */
#include <math.h>

/* ---- 位姿（世界系，m / 弧度；中断写、主循环读）---- */
static volatile float s_x   = 0.0f;
static volatile float s_y   = 0.0f;
static volatile float s_yaw = 0.0f;

/* ---- 陀螺零偏（rad/s）---- */
static float   s_gyro_bias = 0.0f;

/* ---- 编码器基准（上次累计值，差分用，顺序同 f103_mall）---- */
static int32_t s_last_enc[4] = {0, 0, 0, 0};

/* ---- 零偏标定状态（s_calibrated 中断写、主循环读，必须 volatile）---- */
static volatile uint8_t  s_calibrated = 0;
static uint32_t s_calib_cnt  = 0;
static float    s_calib_sum  = 0.0f;
static float    s_calib_sumsq = 0.0f;

/* ---- 静止计数（ZUPT）---- */
static uint8_t  s_static_cnt = 0;

/* ---- 磁力计慢修正 ---- */
static float    s_yaw0      = 0.0f;     /* 上电初始场地航向（rad） */
static float    s_yaw_mag0  = 0.0f;     /* 上电初始磁航向（磁北参考，rad） */
static uint8_t  s_mag_cnt   = 0;        /* 磁力计修正降频计数 */

/* ---- TIM6 定时器启动 ---- */
static void nav_ekf_timer_start(void)
{
    /* PSC/ARR 已由 CubeMX 的 MX_TIM6_Init 配好：
       8399 → 84MHz/8400 = 10kHz 计数，99 → 10kHz/100 = 100Hz（与 NAV_EKF_RATE_HZ 一致）。
       MX_TIM6_Init 不启动定时器，也不开更新中断，这里补 NVIC + Start_IT。

       ⚠ CubeMX 里刻意没勾 TIM6 全局中断 —— 勾了会生成 TIM6_DAC_IRQHandler 并调
         HAL_TIM_IRQHandler，和本文件下面的手写 ISR 重复定义，链接会报错。
       ⚠ 优先级 2：高于四路串口的 3，保证 100Hz 融合不被串口接收拖后。*/
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    HAL_TIM_Base_Start_IT(&htim6);                   /* 等价于 DIER=UIE + CR1=CEN */
}

void nav_ekf_init(float x0, float y0, float yaw0)
{
    s_x   = x0;
    s_y   = y0;
    s_yaw = nav_wrap_pi(yaw0);
    s_gyro_bias = 0.0f;
    s_calibrated = 0;
    s_calib_cnt  = 0;
    s_calib_sum  = 0.0f;
    s_calib_sumsq = 0.0f;
    s_static_cnt = 0;
    s_mag_cnt    = 0;

    /* 记录初始航向：场地航向（发车区朝向）+ 磁航向（磁北参考）。
       磁力计修正用"相对磁航向变化"消掉磁北 offset */
    s_yaw0     = nav_wrap_pi(yaw0);
    s_yaw_mag0 = imu10_euler[2] * NAV_DEG2RAD;

    /* 编码器基准从当前累计值开始（避免把历史累计算进去） */
    s_last_enc[0] = f103_mall[0];
    s_last_enc[1] = f103_mall[1];
    s_last_enc[2] = f103_mall[2];
    s_last_enc[3] = f103_mall[3];

    nav_ekf_timer_start();      /* 启动 TIM6 中断，开始零偏标定（车必须静止） */
}

void nav_ekf_step(void)
{
    const float dt = NAV_EKF_DT;    /* 固定步长，由 TIM6 保证 */
    float    gyro_z;                /* 车体 Z 轴角速度，rad/s */
    int32_t  enc[4];                /* 当前编码器累计（顺序同 f103_mall） */
    float    ds[4];                 /* 各轮位移增量 mm（[0]=FL [1]=RL [2]=FR [3]=RR） */
    float    vw[4];                 /* 麦轮正运动学输入，顺序 [FL, FR, RL, RR]，mm/s */
    float    vx_enc, vy_enc, w_enc;
    float    flow_dx, flow_dy, flow_dt;
    uint8_t  flow_ok;
    float    dtheta_gyro, dtheta_enc, dtheta, alpha;
    float    enc_dx, enc_dy, body_dx, body_dy, w_flow;
    float    theta_mid, dsx_m, dsy_m;

    /* ---- 1. 陀螺（°/s → rad/s）---- */
    gyro_z = imu10_gyro[2] * NAV_DEG2RAD * NAV_GYRO_SIGN;

    /* ---- 2. 编码器四轮差分（m1=FL m2=RL m3=FR m4=RR）---- */
    enc[0] = f103_mall[F103_CH_FL];
    enc[1] = f103_mall[F103_CH_RL];
    enc[2] = f103_mall[F103_CH_FR];
    enc[3] = f103_mall[F103_CH_RR];

    ds[0] = (float)(enc[0] - s_last_enc[0]) * NAV_MM_PER_PULSE * NAV_ENC_SIGN;   /* FL */
    ds[1] = (float)(enc[1] - s_last_enc[1]) * NAV_MM_PER_PULSE * NAV_ENC_SIGN;   /* RL */
    ds[2] = (float)(enc[2] - s_last_enc[2]) * NAV_MM_PER_PULSE * NAV_ENC_SIGN;   /* FR */
    ds[3] = (float)(enc[3] - s_last_enc[3]) * NAV_MM_PER_PULSE * NAV_ENC_SIGN;   /* RR */

    s_last_enc[0] = enc[0];
    s_last_enc[1] = enc[1];
    s_last_enc[2] = enc[2];
    s_last_enc[3] = enc[3];

    /* 麦轮正运动学：输入顺序 [FL, FR, RL, RR] */
    vw[0] = ds[0] / dt;     /* FL */
    vw[1] = ds[2] / dt;     /* FR */
    vw[2] = ds[1] / dt;     /* RL */
    vw[3] = ds[3] / dt;     /* RR */
    mecanum_forward(vw, &vx_enc, &vy_enc, &w_enc);

    /* ---- 3. 光流累计消费（车体位移 mm）---- */
    optflow_consume(&flow_dx, &flow_dy, &flow_dt);
    (void)flow_dt;      /* 位移是累计值，不依赖 dt，这里只用 flow_dx/dy */
    flow_ok = optflow_is_valid();

    /* ---- 4. 零偏标定（期间位姿冻结）---- */
    if(s_calibrated == 0)
    {
        s_calib_sum   += gyro_z;
        s_calib_sumsq += gyro_z * gyro_z;
        s_calib_cnt++;

        if(s_calib_cnt >= NAV_CALIB_SAMPLES)
        {
            float mean = s_calib_sum / (float)NAV_CALIB_SAMPLES;
            float var  = s_calib_sumsq / (float)NAV_CALIB_SAMPLES - mean * mean;

            if(var < 0.0f) { var = 0.0f; }

            if(var < (NAV_CALIB_STD_MAX * NAV_CALIB_STD_MAX))
            {
                s_gyro_bias  = mean;
                s_calibrated = 1;
            }
            else
            {
                /* 车在动/振动大：本次标定作废，重来 */
                s_calib_cnt  = 0;
                s_calib_sum  = 0.0f;
                s_calib_sumsq = 0.0f;
            }
        }
        return;
    }

    /* ---- 5. 航向融合（自适应 α：直行陀螺、转弯编码器）---- */
    dtheta_gyro = (gyro_z - s_gyro_bias) * dt;
    dtheta_enc  = w_enc * dt;
    alpha = (fabsf(w_enc) < NAV_TURN_W_THRESH_RPS) ? NAV_ALPHA_STRAIGHT : NAV_ALPHA_TURN;
    dtheta = alpha * dtheta_gyro + (1.0f - alpha) * dtheta_enc;

    /* ---- 5.5 磁力计慢修正（绝对航向锚点，压长期漂移）---- */
#if NAV_MAG_ENABLE
    s_mag_cnt++;
    if(s_mag_cnt >= NAV_MAG_PERIOD)
    {
        s_mag_cnt = 0;

        /* 车速门控：车在动时电机干扰磁力计，暂停修正 */
        {
            float speed = sqrtf(vx_enc * vx_enc + vy_enc * vy_enc);   /* mm/s */

            if(speed < NAV_MAG_MOVE_MMPS)
            {
                /* 磁航向（磁北参考）→ 场地参考（相对变化消 offset） */
                float yaw_mag_now   = imu10_euler[2] * NAV_DEG2RAD;
                float yaw_mag_field = s_yaw0 + nav_wrap_pi(yaw_mag_now - s_yaw_mag0);
                float err_mag       = nav_wrap_pi(yaw_mag_field - s_yaw);

                /* 慢速修正陀螺零偏（漂移的根源），不是直接改航向 */
                s_gyro_bias += NAV_MAG_K * err_mag;
            }
        }
    }
#endif

    /* ---- 6. 位移融合（光流主、编码器兜底；转弯光流降权）---- */
    enc_dx = vx_enc * dt;       /* mm */
    enc_dy = vy_enc * dt;
    if(flow_ok)
    {
        /* 转弯时光流把旋转误测成平移，降权；直行时光流免疫打滑，主用 */
        w_flow = (fabsf(w_enc) < NAV_TURN_W_THRESH_RPS)
               ? NAV_FLOW_WEIGHT : NAV_FLOW_WEIGHT_TURN;
    }
    else
    {
        w_flow = 0.0f;
    }
    body_dx = w_flow * flow_dx + (1.0f - w_flow) * enc_dx;
    body_dy = w_flow * flow_dy + (1.0f - w_flow) * enc_dy;

    /* ---- 7. ZUPT 静止判定 ---- */
    if(fabsf(body_dx) < (NAV_ZUPT_DS_THRESH_M * 1000.0f) &&
       fabsf(body_dy) < (NAV_ZUPT_DS_THRESH_M * 1000.0f) &&
       fabsf(gyro_z - s_gyro_bias) < NAV_ZUPT_GYRO_THRESH)
    {
        s_static_cnt++;
        if(s_static_cnt >= NAV_ZUPT_STATIC_SAMPLES)
        {
            /* 静止：冻结位置，缓慢跟踪陀螺零偏（防 yaw 慢慢漂） */
            s_gyro_bias += NAV_ZUPT_BIAS_TRACK * (gyro_z - s_gyro_bias);
            return;
        }
    }
    else
    {
        s_static_cnt = 0;
    }

    /* ---- 8. 世界坐标积分（中点法）---- */
    theta_mid = s_yaw + 0.5f * dtheta;
    dsx_m = body_dx / 1000.0f;   /* mm → m */
    dsy_m = body_dy / 1000.0f;

    s_x   += dsx_m * cosf(theta_mid) - dsy_m * sinf(theta_mid);
    s_y   += dsx_m * sinf(theta_mid) + dsy_m * cosf(theta_mid);
    s_yaw  = nav_wrap_pi(s_yaw + dtheta);
}

/* ---- TIM6 中断（融合定位 100Hz）---- */
void TIM6_DAC_IRQHandler(void)
{
    if(TIM6->SR & TIM_SR_UIF)
    {
        TIM6->SR = ~TIM_SR_UIF;     /* 清更新中断标志 */
        nav_ekf_step();
    }
}

float nav_ekf_get_x(void)
{
    return s_x;
}

float nav_ekf_get_y(void)
{
    return s_y;
}

float nav_ekf_get_yaw(void)
{
    return s_yaw;
}

uint8_t nav_ekf_calibrated(void)
{
    return s_calibrated;
}
