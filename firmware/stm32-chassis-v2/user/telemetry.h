#ifndef __TELEMETRY_H
#define __TELEMETRY_H

/**
  ******************************************************************************
  * @file    telemetry.h
  * @brief   上行遥测帧: 把电机指令 / IMU / 温湿度 打包发给上位机
  *
  * 帧格式 (32 字节, 大端 int16 与底盘速度帧一致, 方便上位机复用解析代码):
  *   [0]     0x7E  帧头
  *   [1]     flags bit0=IMU 正常, bit1=AHT20 正常, bit2..3=当前模式
 *   [2]     mode  0=HOST 1=REMOTE 2=PUSH
  *   [3..4]  vx 指令 mm/s      (int16 BE)
  *   [5..6]  wz 指令 mrad/s    (int16 BE)
  *   [7..8]  acc X mg          (int16 BE)
  *   [9..10] acc Y mg
  *   [11..12]acc Z mg
  *   [13..14]gyro X 0.1°/s     (int16 BE)
  *   [15..16]gyro Y 0.1°/s
  *   [17..18]gyro Z 0.1°/s
  *   [19..20]IMU 内部温度 0.01°C (int16 BE)
  *   [21..22]湿度 0.01%RH      (uint16 BE)
  *   [23..24]AHT20 温度 0.01°C (int16 BE)
  *   [25..26]tick ms 低 16 位  (uint16 BE)
  *   [27]    接受的host命令数 (饱和到 255)
  *   [28]    拒绝的命令数     (饱和到 255)
  *   [29]    协议版本 (TELEMETRY_VERSION)
  *   [30]    BCC = XOR([0..29])
  *   [31]    0x7D 帧尾
  ******************************************************************************
  */

#include "stm32f10x.h"

#define TELEMETRY_HEAD 0x7Eu
#define TELEMETRY_TAIL 0x7Du
#define TELEMETRY_FRAME_SIZE 32u
#define TELEMETRY_VERSION 1u

#define TELEMETRY_FLAG_IMU_OK 0x01u
#define TELEMETRY_FLAG_AHT_OK 0x02u
#define TELEMETRY_MODE_SHIFT 2u
#define TELEMETRY_MODE_MASK 0x0Cu

typedef struct
{
    uint8_t mode;
    uint8_t imu_ok;
    uint8_t aht_ok;
    int16_t vx_mm_s;
    int16_t wz_mrad_s;
    int16_t acc_mg[3];
    int16_t gyro_0d1dps[3];
    int16_t imu_temp_c100;
    uint16_t rh_100;
    int16_t aht_temp_c100;
    uint16_t tick_ms;
    uint8_t rx_count;
    uint8_t rj_count;
} Telemetry_Data;

/* 组一帧到 frame (必须 >= TELEMETRY_FRAME_SIZE 字节) */
void Telemetry_Build(const Telemetry_Data *data, uint8_t *frame);

/* 组帧并通过 USART1 发出去, 返回本帧的 BCC (方便上层打印自检) */
uint8_t Telemetry_Send(const Telemetry_Data *data);

/* 已发送帧数 */
uint16_t Telemetry_SentCount(void);

/* 最近一次发出的帧 (调试用: 没接串口时可用调试器 dump 这段 RAM 核对数据) */
const volatile uint8_t *Telemetry_LastFrame(void);

/* ==========================================================================
 * 第二类上行帧: 电机状态 (24 字节, 20Hz, 帧头 0x7C)
 * 独立于 0x7E 遥测帧, 好处是上位机老解析器不受影响, 可分别订阅。
 *
 *   [0]     0x7C 帧头
 *   [1]     flags bit0=左在线 bit1=右在线 bit2=左使能 bit3=右使能
 *                 bit4=CAN 初始化失败  bit5=PUSH(电机已释放)
 *   [2..3]  左目标 omega x100 (int16 BE, rad/s, 已含安装方向)
 *   [4..5]  右目标 omega x100
 *   [6..7]  左实际 omega x100
 *   [8..9]  右实际 omega x100
 *   [10..11]左扭矩 x100 (int16 BE, Nm)
 *   [12..13]右扭矩 x100
 *   [14]    左 ERR (0=失能 1=使能 其它=故障)
 *   [15]    右 ERR
 *   [16]    左 MOS 温度 [17] 右 MOS 温度
 *   [18]    左线圈温度   [19] 右线圈温度
 *   [20]    CAN 发送失败计数 (饱和 255)
 *   [21]    反馈帧总数 (饱和 255)
 *   [22]    BCC = XOR([0..21])
 *   [23]    0x7D 帧尾
 * ========================================================================== */

#define TELEMETRY_MOTOR_HEAD   0x7Cu
#define TELEMETRY_MOTOR_TAIL   0x7Du
#define TELEMETRY_MOTOR_SIZE   24u
#define TELEMETRY_MOTOR_VERSION 1u

#define TELEMETRY_MOTOR_FLAG_L_ONLINE  0x01u
#define TELEMETRY_MOTOR_FLAG_R_ONLINE  0x02u
#define TELEMETRY_MOTOR_FLAG_L_ENABLE  0x04u
#define TELEMETRY_MOTOR_FLAG_R_ENABLE  0x08u
#define TELEMETRY_MOTOR_FLAG_CAN_FAIL  0x10u
#define TELEMETRY_MOTOR_FLAG_PUSH      0x20u

typedef struct
{
    uint8_t l_online;
    uint8_t r_online;
    uint8_t l_enabled;
    uint8_t r_enabled;
    uint8_t can_ok;
    uint8_t push_mode;
    float   target_omega[2];    /* rad/s */
    float   actual_omega[2];    /* rad/s */
    float   torque_nm[2];
    uint8_t err[2];
    uint8_t mos_temp[2];
    uint8_t coil_temp[2];
    uint8_t tx_fail;
    uint8_t fb_count;
} Telemetry_MotorData;

/* 组电机状态帧到 frame (必须 >= TELEMETRY_MOTOR_SIZE 字节) */
void Telemetry_BuildMotor(const Telemetry_MotorData *data, uint8_t *frame);

/* 组帧并发送, 返回 BCC */
uint8_t Telemetry_SendMotor(const Telemetry_MotorData *data);

/* 最近一次发出的电机帧 (调试用) */
const volatile uint8_t *Telemetry_LastMotorFrame(void);

/* ==========================================================================
 * 第三类上行帧: 电池信息 (16 字节, 4Hz, 帧头 0x74)
 * 数据来自 USART2 PA3 上的库仑计 (10 字节原始帧, 见 hardware/coulomb.h)。
 *
 *   [0]     0x74 帧头
 *   [1]     flags bit0=库仑计在线/数据有效
 *   [2..3]  电压 mV (uint16 BE)
 *   [4..7]  电流 (int32 BE, 正=充电 负=放电, 库仑计原始值)
 *   [8..11] 剩余容量 (uint32 BE, 库仑计原始值)
 *   [12]    电量百分比 0~100
 *   [13]    保留 0
 *   [14]    BCC = XOR([0..13])
 *   [15]    0x7D 帧尾
 * ========================================================================== */

#define TELEMETRY_BATTERY_HEAD 0x74u
#define TELEMETRY_BATTERY_TAIL 0x7Du
#define TELEMETRY_BATTERY_SIZE 16u
#define TELEMETRY_BATTERY_FLAG_VALID 0x01u

typedef struct
{
    uint8_t  online;
    uint16_t voltage_mv;
    int32_t  current_ma;
    uint32_t capacity_mah;
    uint8_t  percent;
} Telemetry_BatteryData;

/* 组电池帧到 frame (必须 >= TELEMETRY_BATTERY_SIZE 字节) */
void Telemetry_BuildBattery(const Telemetry_BatteryData *data, uint8_t *frame);

/* 组帧并发送, 返回 BCC */
uint8_t Telemetry_SendBattery(const Telemetry_BatteryData *data);

/* 最近一次发出的电池帧 (调试用) */
const volatile uint8_t *Telemetry_LastBatteryFrame(void);

#endif
