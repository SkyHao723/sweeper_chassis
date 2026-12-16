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
  *   模式 PUSH: 减速到 0 后切 MIT 0 扭矩, 可推行    ┘-> 斜坡 -> 逆解 -> 限幅
  *                                                     -> 0x200+ID 速度帧
  *
  * 逆解 (差速):
  *   v_left  = vx - wz * (TRACK/2)
  *   v_right = vx + wz * (TRACK/2)
  *   omega   = v / R * DIR      (DIR 处理镜像安装/落地方向)
  *
  * ★ 需要按实际底盘标定的两个参数 (都在本文件顶部, 改完重新编译):
  *   MOTION_TRACK_WIDTH_MM  轮距 (旧扫地车 716, 洗地车 456, 新底盘待测)
  *   MOTION_DIR_LEFT/RIGHT  电机正转对应车前进的方向系数 (+1 / -1)
  *   验证方法: HOST 模式发 vx>0, 看两轮是否都向前; 不向前就把对应 DIR 取反。
  ******************************************************************************
  */

/* ------------------------------ 可标定参数 ---------------------------- */

/* 轮距 (mm)。可用工程 Define 覆盖, 默认旧扫地车 716 */
#ifndef MOTION_TRACK_WIDTH_MM
#define MOTION_TRACK_WIDTH_MM 716
#endif

/* 轮半径 (m): 171 mm 轮径 -> 0.0855 */
#define MOTION_WHEEL_R_M        0.0855f

/* 单轮角速度上限 rad/s (= 2.565 m/s), 与旧底盘固件一致 */
#define MOTION_MAX_OMEGA_RAD_S  30.0f

/* 电机安装方向系数: 正 ω (下发值 * DIR) 应让车向"指令前进方向"走。
   旧扫地车: 左 +1 / 右 -1 (右轮镜像安装); 洗地车是两轮都 -1。
   新底盘实测后按需修改。 */
#define MOTION_DIR_LEFT         (+1.0f)
#define MOTION_DIR_RIGHT        (-1.0f)

/* ------------------------------ 缓起缓停 ------------------------------ */
/* 与旧底盘固件 fw-v8.0 / car_web 保持一致的数值 */
#define MOTION_RAMP_ENABLE      1
#define MOTION_RAMP_VX_ACC      1.0f    /* m/s^2 */
#define MOTION_RAMP_VX_DEC      0.80f   /* m/s^2 */
#define MOTION_RAMP_WZ_ACC      4.0f    /* rad/s^2 */
#define MOTION_RAMP_WZ_DEC      1.5f    /* rad/s^2 */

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
