#ifndef __COULOMB_H
#define __COULOMB_H

#include "stm32f10x.h"

/**
  ******************************************************************************
  * @file    coulomb.h
  * @brief   库仑计 (电池电量计) 串口协议, PA3 = USART2_RX, 125000 8N1
  *
  * 帧格式 (来自 WHEELTEC "库仑计F1协议例程", SYSTEM/usart/usart.c):
  *   10 字节, 无帧头帧尾, 大端:
  *     [0..1] voltage    uint16  (原始值, 例程直接显示, 未换算单位)
  *     [2..4] current    uint24  (原始值)
  *     [5..7] capacity   uint24  (原始值)
  *     [8]    percentage uint8   (0~100)
  *     [9]    checksum   = 前 9 字节 8 位累加和
  *   例程靠 USART IDLE 中断判定一帧结束, 这里同样用空闲中断分帧,
  *   再在主循环校验/解码, 不在中断里做长活。
  ******************************************************************************
  */

#define COULOMB_FRAME_LEN 10u
#define COULOMB_BAUD_RATE 125000u
#define COULOMB_TIMEOUT_MS 3000u /* 超过这么久没收到合法帧 = 掉线 */

typedef struct
{
    uint16_t voltage;    /* [0..1] 原始值, 单位待确认 (可能是 mV) */
    uint32_t current;    /* [2..4] 原始值, 单位待确认 (可能是 mA) */
    uint32_t capacity;   /* [5..7] 原始值, 单位待确认 (可能是 mAh) */
    uint8_t percentage;  /* [8] 0~100 */
    uint8_t valid;       /* 1 = 在线 (COULOMB_TIMEOUT_MS 内有合法帧) */
} Coulomb_Data;

void Coulomb_Init(void);
void Coulomb_Poll(void);
const Coulomb_Data *Coulomb_Get(void);
uint8_t Coulomb_Online(void);
uint16_t Coulomb_FrameCount(void);
uint16_t Coulomb_BadCount(void);
uint16_t Coulomb_DropCount(void);

#endif
