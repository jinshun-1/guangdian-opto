/*********************************************************************************************************************
* 整车状态机调度模块 —— 智能车光电象棋对抗
*
* 状态：
*   STATE_IDLE   = 0  空闲：OLED 菜单选发车区（甲队发车区 / 乙队发车区，抽签决定）
*   STATE_CHARGE = 1  开局冲中央棋子堆（推土机批量推，不依赖视觉）
*   STATE_SEEK   = 2  找残余己方棋：视觉挑一枚己方棋，导航到它跟前
*   STATE_PUSH   = 3  推棋入球门：麦轮三自由度对准球门口中心（Y ±150mm），直线推入
*
* 流转：IDLE →(PC3) CHARGE →(到中央) PUSH →(推入) SEEK →(到棋前) PUSH → … 循环到终场
*   开局用 CHARGE 批量推（棋子密集、效率高）；推散后用 SEEK 找残余单棋收尾。
*
* 己方棋 / 球门由发车区决定（抽签后固定）：
*   甲队发车区 → 己方=甲队（红字），己方球门=左端（X 0~0.4）
*   乙队发车区 → 己方=乙队（白字），己方球门=右端（X 2.6~3.0）
*
* ⚠ 坐标统一用 m，场地左下角为原点，X 向右、Y 向上（3000×2000mm）。
* ⚠ yaw 用弧度，0 = 朝 +X，π/2 = 朝 +Y，逆时针为正（与 nav_ekf 一致）。
*********************************************************************************************************************/
#ifndef __ROBOT_STATE_H
#define __ROBOT_STATE_H

#include "main.h"

/* ---- 状态 ---- */
typedef enum {
    ROBOT_STATE_IDLE  = 0,   /* 空闲：菜单选发车区 */
    ROBOT_STATE_SEEK  = 1,   /* 视觉找目标己方棋并导航过去 */
    ROBOT_STATE_ALIGN = 2,   /* 张开双杆，麦轮对准让棋进入两杆之间 */
    ROBOT_STATE_PUSH  = 3,   /* 围栏框住棋，转运推入己方球门 */
} robot_state_t;

/* ---- 阵营（抽签结果）---- */
typedef enum {
    ROBOT_TEAM_RED  = 0,    /* 甲队：推红字棋，球门在左端 */
    ROBOT_TEAM_BLUE = 1,    /* 乙队：推白字棋，球门在右端 */
} robot_team_t;

/* ---- 场地几何（m，3000×2000mm）---- */
#define FIELD_W             3.0f
#define FIELD_H             2.0f
#define GOAL_DEPTH          0.4f    /* 球门纵深（X 方向） */
#define GOAL_Y_MIN          0.7f    /* 球门区 Y 下边界 */
#define GOAL_Y_MAX          1.3f    /* 球门区 Y 上边界 */
#define GOAL_MOUTH_Y        1.0f    /* 球门中心 Y */
#define START_SIZE          0.3f    /* 发车区 300×300mm */
#define FIELD_CENTER_X      1.5f    /* 中央棋子堆放区中心 X */
#define FIELD_CENTER_Y      1.0f    /* 中央棋子堆放区中心 Y */

/* 己方球门口中心（推球目标点的 X） */
#define GOAL_MOUTH_RED_X    0.4f    /* 甲队球门口（左端） */
#define GOAL_MOUTH_BLUE_X   2.6f    /* 乙队球门口（右端） */

/* 发车区中心 = 初始位姿（m / 弧度） */
#define START_RED_X         0.15f
#define START_RED_Y         0.15f
#define START_RED_YAW       0.0f            /* 朝场内（+X） */
#define START_BLUE_X        2.85f
#define START_BLUE_Y        1.85f
#define START_BLUE_YAW      3.14159265f     /* 朝场内（-X） */

/* ---- 接口 ---- */
void          robot_state_init(void);   /* 上电进入 IDLE */
void          robot_state_task(void);   /* 主循环每圈调 */
robot_state_t robot_state_get(void);

#endif /* __ROBOT_STATE_H */
