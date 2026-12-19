#ifndef __CAN_DM_H
#define __CAN_DM_H

#include "stm32f10x.h"

/**
  ******************************************************************************
  * @file    can_dm.h
  * @brief   达妙 DM 轮毂电机 CAN 驱动 (从旧底盘固件 firmware/stm32-chassis 移植)
  *
  * 硬件: CAN1 @ 1 Mbps, PB9 = CAN_TX, PB8 = CAN_RX (CAN1 重映射), TJA1050 收发器。
  *       达妙 DM 的控制帧/反馈帧都是 11 位标准帧。
  *
  * 协议要点 (见 DM-H65 说明书):
  *   使能/失能/清错: 控制帧 ID 0x200+CAN_ID, 8 字节 FFx7 + 命令字
  *                   0xFC 使能 / 0xFD 失能 / 0xFB 清错
  *   速度模式控制:   控制帧 ID 0x200+CAN_ID, 4 字节 float32 小端, 单位 rad/s
  *   MIT 模式控制:   控制帧 ID = CAN_ID (注意没有 0x200 偏移), 8 字节:
  *                   p_des(16bit)|v_des(12bit)|Kp(12bit)|Kd(12bit)|t_ff(12bit)
  *   参数写:         0x7FF, [idL, idH, 0x55, RID, uint32 小端 x4]
  *   参数读:         0x7FF, [idL, idH, 0x33, RID, 0,0,0,0]
  *                   ★ 回帧走电机的 MST_ID (实测), 不是 0x7FF
  *   反馈帧:         MST_ID, 8 字节:
  *                   D0 = can_id | (ERR << 4)
  *                   D1..D2 = POS 16bit 大端
  *                   D3..D4高4位 = VEL 12bit
  *                   D4低4位..D5 = T 12bit
  *                   D6 = MOS 温度, D7 = 线圈温度
  *
  * ★ 电机编号与实物的对应 (实测, 与旧底盘固件一致, 别按丝印猜):
  *     左轮 = CAN_ID 2 / MST_ID 0x12     右轮 = CAN_ID 1 / MST_ID 0x11
  *   达妙出厂默认 1 号板是"右轮", 这里做了交换, 所以 CAN_DM_LEFT_* 是 2。
  *
 * ★ PUSH(推行)模式: 先在速度模式下按减速斜坡降到 0, 再切到 MIT 模式并
 *   持续下发 0 扭矩(Kp=Kd=0, t_ff=0), 电机不输出力矩, 可以人工推车。
 *
 * ★ 安全: 收到合法控制帧后重新计时；超过 TIMEOUT 寄存器时间没收到控制帧,
 *   驱动器自动退出使能并置 ERR=0x0D(通讯丢失)。TIMEOUT 掉电不保存, 本模块
 *   每次启动都写 200ms(4000 × 50us), 容忍 OLED 刷屏等阻塞造成的短暂丢帧。
  ******************************************************************************
  */

#define CAN_DM_MOTOR_COUNT   2u

/* 索引 0 = 左轮, 1 = 右轮 */
#define CAN_DM_LEFT_CAN_ID   2u
#define CAN_DM_LEFT_MST_ID   0x12u
#define CAN_DM_RIGHT_CAN_ID  1u
#define CAN_DM_RIGHT_MST_ID  0x11u

/* 反馈超时: 超过这么久没收到某台电机的反馈就判离线, 目标清零 */
#define CAN_DM_FB_TIMEOUT_MS 2000u

/* 反馈解码量程 (手册默认值, 实测驱动器 0x15/0x16/0x17 就是这三个数) */
#define CAN_DM_PMAX          12.566f
#define CAN_DM_VMAX          100.0f
#define CAN_DM_TMAX          40.0f
#define CAN_DM_KP_MAX        500.0f
#define CAN_DM_KD_MAX        5.0f

/* 寄存器与命令字 */
#define CAN_DM_PARAM_ID      0x7FFu
#define CAN_DM_RID_CTRL_MODE 0x0Au
#define CAN_DM_RID_TIMEOUT   0x09u
#define CAN_DM_MODE_VELOCITY 3u
#define CAN_DM_MODE_MIT      1u
#define CAN_DM_TIMEOUT_MS    200u
#define CAN_DM_TIMEOUT_COUNTS (CAN_DM_TIMEOUT_MS * 20u)
#define CAN_DM_CMD_ENABLE    0xFCu
#define CAN_DM_CMD_DISABLE   0xFDu
#define CAN_DM_CMD_CLEAR_ERR 0xFBu

/* 反馈帧 ERR 字段常用值 */
#define CAN_DM_ERR_DISABLED  0x00u
#define CAN_DM_ERR_ENABLED   0x01u
#define CAN_DM_ERR_COMM_LOSS 0x0Du

typedef struct
{
    float   pos_rad;      /* 位置 rad */
    float   vel_rad_s;    /* 实际速度 rad/s (驱动器原始方向, 未乘安装系数) */
    float   tq_nm;        /* 实际扭矩 Nm */
    uint8_t err;          /* 4 bit 错误码: 0=失能 1=使能, 其它=故障 */
    uint8_t mos_temp;     /* MOS 温度 ℃ */
    uint8_t coil_temp;    /* 线圈温度 ℃ */
} CanDm_State;

/* 初始化 CAN1 (1 Mbps)。返回 1 = 成功, 0 = 失败 (失败也允许继续跑, 只是发不出去) */
uint8_t CanDm_Init(void);

/* 每圈调用: 排空接收 FIFO, 解码反馈, 更新在线状态。now_ms 由主循环传入 */
void CanDm_Poll(uint32_t now_ms);

/* 下发速度 (rad/s, 驱动器方向)。index: 0=左 1=右 */
void CanDm_SendSpeed(uint8_t index, float rad_s);

/* 下发 MIT 控制帧 (位置 rad / 速度 rad/s / Kp / Kd / 前馈扭矩 Nm, 驱动器方向) */
void CanDm_SendMit(uint8_t index, float p_rad, float v_rad_s,
                   float kp, float kd, float t_ff_nm);

/* MIT 零扭矩: p_des=0, v_des=0, Kp=0, Kd=0, t_ff=0 */
void CanDm_SendMitZero(uint8_t index);

/* 使能 / 失能 / 清错 */
void CanDm_SendEnable(uint8_t index);
void CanDm_SendDisable(uint8_t index);
void CanDm_SendClearErr(uint8_t index);

/* 写一个 uint32 寄存器; float 寄存器请先自己转成位型 */
void CanDm_ParamWrite(uint8_t index, uint8_t rid, uint32_t value);

/* 启动序列: 写 CTRL_MODE=3 (速度模式) + TIMEOUT=200ms + 清理通讯丢失错误 + 使能 */
void CanDm_Startup(void);

/* 状态查询 */
const CanDm_State *CanDm_GetState(uint8_t index);
uint8_t  CanDm_Online(uint8_t index);         /* 1 = 反馈在 CAN_DM_FB_TIMEOUT_MS 内 */
uint8_t  CanDm_Enabled(uint8_t index);        /* 1 = 反馈里 ERR == 1 (已使能) */
uint32_t CanDm_FbAgeMs(uint8_t index, uint32_t now_ms);
uint8_t  CanDm_InitOk(void);
uint8_t  CanDm_TxFailCount(void);             /* CAN 发送失败计数 (饱和 255) */
uint8_t  CanDm_FbCount(void);                 /* 收到的反馈帧总数 (饱和 255) */

#endif
