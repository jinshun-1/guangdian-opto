/*********************************************************************************************************************
* 麦克纳姆轮运动学模块 —— 实现
* 公式 / 单位 / 标定说明见 mecanum.h
*********************************************************************************************************************/

#include "mecanum.h"
#include <math.h>

/* ---------- 逆运动学：车体 → 四轮 ---------- */
void mecanum_inverse(float vx_mmps, float vy_mmps, float w_rps, int16_t out[4])
{
    float k;        /* a + b，单位 m */
    float wy;       /* 横移分量，mm/s（已带符号） */
    float wk;       /* 旋转分量，mm/s（已带符号） */
    float vfl, vfr, vrl, vrr;
    float vmax, scale;

    k  = MECANUM_HALF_WHEELBASE_M + MECANUM_HALF_TRACK_M;
    wy = vy_mmps * MECANUM_SIGN_VY;
    wk = w_rps * MECANUM_SIGN_W * k * 1000.0f;   /* rad/s · m · 1000 = mm/s */

    vfl = vx_mmps - wy - wk;
    vfr = vx_mmps + wy + wk;
    vrl = vx_mmps + wy - wk;
    vrr = vx_mmps - wy + wk;

    /* ---- 归一化：任一超限，四轮等比缩放，保持运动方向只降速 ---- */
    vmax = fabsf(vfl);
    if(fabsf(vfr) > vmax) { vmax = fabsf(vfr); }
    if(fabsf(vrl) > vmax) { vmax = fabsf(vrl); }
    if(fabsf(vrr) > vmax) { vmax = fabsf(vrr); }

    scale = 1.0f;
    if(vmax > (float)MECANUM_MAX_WHEEL_MMPS)
    {
        scale = (float)MECANUM_MAX_WHEEL_MMPS / vmax;
    }

    out[0] = (int16_t)(vfl * scale);
    out[1] = (int16_t)(vfr * scale);
    out[2] = (int16_t)(vrl * scale);
    out[3] = (int16_t)(vrr * scale);
}

/* ---------- 正运动学：四轮 → 车体 ---------- */
void mecanum_forward(const float v_mmps[4], float *vx_mmps, float *vy_mmps, float *w_rps)
{
    float k;
    float v1 = v_mmps[0];   /* FL */
    float v2 = v_mmps[1];   /* FR */
    float v3 = v_mmps[2];   /* RL */
    float v4 = v_mmps[3];   /* RR */

    k = MECANUM_HALF_WHEELBASE_M + MECANUM_HALF_TRACK_M;

    *vx_mmps = ( v1 + v2 + v3 + v4) / 4.0f;
    *vy_mmps = (-v1 + v2 + v3 - v4) / 4.0f * MECANUM_SIGN_VY;
    /* (mm/s)/m → rad/s 需 ×0.001 */
    *w_rps   = (-v1 + v2 - v3 + v4) / (4.0f * k) * 0.001f * MECANUM_SIGN_W;
}
