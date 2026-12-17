#ifndef __PROTO_H
#define __PROTO_H

/**
  ******************************************************************************
  * @file    proto.h
  * @brief   上位机串口协议 (USART1 115200 8N1)
  *
 * 帧格式直接沿用旧底盘那套。所有帧都用 0x7D 结尾、BCC = 前面所有字节异或。
  *
  * 1) 速度帧 (11 字节, 上位机 20~30 Hz 发)
  *      [0]=0x7B  [1]=cmd(保留, 0)  [2]=保留
  *      [3..4]=vx  int16 大端  mm/s
  *      [5..6]=vy  int16 大端  mm/s   (差速底盘不用, 填 0)
  *      [7..8]=wz  int16 大端  mrad/s
  *      [9]=BCC = XOR([0..8])   [10]=0x7D
  *    ★ 只在 MODE_HOST 模式下接受; 推行模式下丢弃并计数(REJ)。
  *
 * 2) 功能帧 (8 字节, 偶发事件用)
  *      [0]=0x7A  [1]=func  [2..5]=p0..p3  [6]=BCC = XOR([0..5])  [7]=0x7D
  *      func=0x02 切换模式: p0 = 0 上位机控制 / 2 推行
  *                (功能帧 0x01 与手柄注入帧 0x78 已删除)
  *
  * 现成可抄的切换模式帧:
  *      上位机控制  7A 02 00 00 00 00 78 7D
 *      推行        7A 02 02 00 00 00 7A 7D
 *
 * 3) 心跳帧 (4 字节, 可选, 上位机建议 10Hz 发送)
 *      [0]=0x7F  [1]=seq(任意递增, 接收端不检查)  [2]=BCC=XOR([0..1])  [3]=0x7D
 *   合法的 0x7B 速度帧与 0x7F 心跳帧都会刷新链路活跃时间 (兼容只发速度帧的旧上位机)。
 *   超过 PROTO_HEARTBEAT_TIMEOUT_MS 没收到任一合法帧时, 立即清速度指令并停车;
 *   恢复发送合法帧后需要重新发送速度帧才会继续运动。
 *
 * 串口只做"收", 不做应答/回包; 状态从屏幕和调试打印上看(以后再加回包)。
  ******************************************************************************
  */

#include "stm32f10x.h"

#define PROTO_CMD_HEAD 0x7Bu
#define PROTO_CMD_SIZE 11u
#define PROTO_FUNC_HEAD 0x7Au
#define PROTO_FUNC_SIZE 8u
#define PROTO_HEARTBEAT_HEAD 0x7Fu
#define PROTO_HEARTBEAT_SIZE 4u
#define PROTO_HEARTBEAT_TIMEOUT_MS 500u
#define PROTO_TAIL 0x7Du

#define PROTO_FUNC_ID_SET_MODE 0x02u

void Proto_Init(void);

/* 主循环每轮调用一次, 传入当前毫秒时间; 负责心跳超时检测 */
void Proto_Tick(uint32_t now_ms);

/* 1 = 当前链路有效 (500ms 内收到过合法心跳帧或速度帧) */
uint8_t Proto_HeartbeatOk(void);

/* 逐字节喂数据 (主循环从 USART1 读一个喂一个) */
void Proto_FeedByte(uint8_t byte);

/* ---------------------------- 统计 / 查询 ---------------------------- */

/* 收到并接受的速度帧数 (只在 HOST 模式下累加) */
uint16_t Proto_HostCmdCount(void);

/* 因为不在 HOST 模式被丢弃的速度帧数 */
uint16_t Proto_HostRejectCount(void);

/* BCC/帧尾不对被丢掉的帧数 (线路噪声/波特率不对的直观指标) */
uint16_t Proto_BadFrameCount(void);

/* 收到的功能帧数 */
uint16_t Proto_FuncFrameCount(void);

/* 最近一条被接受的速度命令 (mm/s, mrad/s) */
void Proto_GetHostCmd(int16_t *vx_mm_s, int16_t *wz_mrad_s);

#endif
