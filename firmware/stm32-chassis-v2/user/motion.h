#ifndef __MOTION_H
#define __MOTION_H

#include "stm32f10x.h"

/**
  ******************************************************************************
  * @file    motion.h
  * @brief   运动控制: 模式选择指令源 -> 缓起缓停 -> 差速逆解 -> 下发 CAN
  *
  * 数据流 (每 20 ms 一拍):
  *   模式 HOST: 上位机速度帧 (0x7B) 里的 vx/wz     ┐
  *   模式 REMOTE: 遥控指令源 (待实现, 当前目标 0)    │
  *   模式 PUSH: 减速到 0 后切 MIT 0 扭矩, 可推行    ┘-> 斜坡 -> 逆解 -> 限幅
  *                                                     -> 0x200+ID 速度帧
  *
  * 逆解 (差速):
  *   v_left  = vx - wz * (TRACK/2)
  *   v_right = vx + wz * (TRACK/2)
  *   omega   = v / R * DIR      (DIR 处理镜像安装/落地方向)
  *
  * ★ 车型由 Keil target 的 VEHICLE_SEL 编译宏选择 (见本文件顶部):
  *   1 = 黄色扫地车, 轮距 670 mm, 左 +1 / 右 -1
  *   2 = 洗地车 X40, 轮距 456 mm, 左 -1 / 右 -1
  *   验证方法: HOST 模式发 vx>0, 看两轮是否都向前; 不向前就把对应 DIR 取反。
  ******************************************************************************
  */

/* ------------------------------ 可标定参数 ---------------------------- */

/* 车型选择: 在 Keil target 的 C/C++ Define 里设置 VEHICLE_SEL
   1 = 黄色扫地车 (sweeper, 轮距 670 mm)
   2 = 洗地车 X40 (scrubber, 轮距 456 mm) */
#ifndef VEHICLE_SEL
#error "未指定车型: 请在 Keil target 的 C/C++ Define 里设置 VEHICLE_SEL=1(黄色扫地车) 或 VEHICLE_SEL=2(洗地车X40)"
#endif

#if (VEHICLE_SEL == 1)
#define MOTION_VEHICLE_NAME     "YELLOW SWEEPER"
#define MOTION_TRACK_WIDTH_MM   670
#define MOTION_DIR_LEFT         (+1.0f)
#define MOTION_DIR_RIGHT        (-1.0f)
#elif (VEHICLE_SEL == 2)
#define MOTION_VEHICLE_NAME     "SCRUBBER X40"
#define MOTION_TRACK_WIDTH_MM   456
#define MOTION_DIR_LEFT         (-1.0f)
#define MOTION_DIR_RIGHT        (-1.0f)
#else
#error "VEHICLE_SEL 非法: 只能是 1(黄色扫地车) 或 2(洗地车X40)"
#endif

#if (MOTION_TRACK_WIDTH_MM < 200) || (MOTION_TRACK_WIDTH_MM > 2000)
#error "轮距超出合理范围 (200~2000 mm), 检查车型定义"
#endif

/* 轮半径 (m): 171 mm 轮径 -> 0.0855 */
#define MOTION_WHEEL_R_M        0.0855f

/* 单轮角速度上限 rad/s (= 2.565 m/s), 与旧底盘固件一致 */
#define MOTION_MAX_OMEGA_RAD_S  30.0f

/* ------------------------------ 缓起缓停 ------------------------------ */
/* 与旧底盘固件 fw-v8.0 / car_web 保持一致的数值 */
#define MOTION_RAMP_ENABLE      1
#define MOTION_RAMP_VX_ACC      1.0f    /* m/s^2 */
#define MOTION_RAMP_VX_DEC      2.0f    /* m/s^2 */
#define MOTION_RAMP_WZ_ACC      4.0f    /* rad/s^2 */
#define MOTION_RAMP_WZ_DEC      4.0f    /* rad/s^2 */

/* ------------------------------ 控制周期 ------------------------------ */
#define MOTION_PERIOD_MS        20u

void Motion_Init(void);

/* 每 MOTION_PERIOD_MS 调用一次。now_ms 由主循环传入 (tick * TICK_MS) */
void Motion_Tick(uint32_t now_ms);

/* 本拍生效的指令 (斜坡之后), 用于屏幕/遥测上报 */
void Motion_GetCmd(int16_t *vx_mm_s, int16_t *wz_mrad_s);

/* 某轮的目标/实际角速度 (rad/s, 已乘 MOTION_DIR_*, 正 = 车前进方向) */
float Motion_TargetOmega(uint8_t index);
float Motion_ActualOmega(uint8_t index);

/* 1 = 当前是 PUSH 模式 (减速中或已切 MIT 0 扭矩) */
uint8_t Motion_PushMode(void);

#endif
