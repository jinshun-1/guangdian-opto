/*********************************************************************************************************************
* 麦克纳姆轮运动学模块 —— 四轮全向底盘
*
* 提供两个方向的换算：
*   · 逆运动学：车体目标速度 (Vx, Vy, ω) → 四轮线速度（控制用，直接喂 $spd）
*   · 正运动学：四轮轮速（编码器） → 车体速度 (Vx, Vy, ω)（里程计用，喂融合定位）
*
* 轮编号约定：out[0..3] = [FL 左前, FR 右前, RL 左后, RR 右后]（运动学公式的自然顺序）。
*   ⚠ 本模块不关心 F103 物理接线；下发时由 motor.c 做通道映射：
*      m1=左前(FL) m2=左后(RL) m3=右前(FR) m4=右后(RR)，见 motor.h。
*
* 坐标约定：X 前、Y 左、ω 逆时针正（从上方看）。
*
* 公式（逆运动学）：
*     v_FL = Vx - Vy - (a+b)·ω
*     v_FR = Vx + Vy + (a+b)·ω
*     v_RL = Vx + Vy - (a+b)·ω
*     v_RR = Vx - Vy + (a+b)·ω
*
* ⚠ 方向标定：麦轮滚子朝向（X 形 / O 形）及安装正反不同，Vy / ω 的符号必须上车实测，
*   错就翻 MECANUM_SIGN_VY / MECANUM_SIGN_W（只改这里，不改公式）。
* ⚠ 单位：本模块对外统一用 mm/s（线速度）与 rad/s（角速度），与 $spd、编码器一致。
*********************************************************************************************************************/
#ifndef __MECANUM_H
#define __MECANUM_H

#include "main.h"

/* ---- 底盘几何（单位 m，上车实测填）---- */
#define MECANUM_HALF_WHEELBASE_M   0.11f   /* a = 前后轮距的一半 */
#define MECANUM_HALF_TRACK_M       0.10f   /* b = 左右轮距的一半 */

/* ---- 方向符号（上车标定）---- */
#define MECANUM_SIGN_VY            1.0f    /* ±1：横移方向反了翻这个 */
#define MECANUM_SIGN_W             1.0f    /* ±1：原地转方向反了翻这个 */

/* ---- 单轮最大线速度（mm/s），对应 $spd 上限 1000 ---- */
#define MECANUM_MAX_WHEEL_MMPS     1000

/* 逆运动学：车体速度(mm/s, mm/s, rad/s) → 四轮速度(mm/s)
   ⚠ 若某轮超 MECANUM_MAX_WHEEL_MMPS，四轮按比例等比缩放（保持方向、只降速） */
void mecanum_inverse(float vx_mmps, float vy_mmps, float w_rps, int16_t out[4]);

/* 正运动学：四轮速度(mm/s，[FL,FR,RL,RR]) → 车体速度(mm/s, mm/s, rad/s) */
void mecanum_forward(const float v_mmps[4], float *vx_mmps, float *vy_mmps, float *w_rps);

#endif /* __MECANUM_H */
