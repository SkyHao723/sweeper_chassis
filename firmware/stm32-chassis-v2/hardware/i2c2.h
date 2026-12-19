#ifndef __I2C2_H
#define __I2C2_H

/**
  ******************************************************************************
  * @file    i2c2.h
  * @brief   硬件 I2C2 (PB10=SCL, PB11=SDA, 100kHz)，预留给外接 0.96 寸 OLED
  *
  * 这块屏幕是选配：上电时先探测 0x3C 是否存在，没有屏幕就不传输任何数据。
  * 所有调用都显式传 7 位从机地址，返回 0 = 成功，非 0 = 失败。
  ******************************************************************************
  */

#include "stm32f10x.h"

/* 使能 GPIOB/I2C2 并配置 PB10/PB11；总线卡死时自动做 9 时钟恢复 (可重复调用) */
void I2c2_Init(void);

/* START + addr + 读: [0] 判断从机是否应答, 0 = 有应答 */
uint8_t I2c2_Probe(uint8_t addr7);

/* START + addr + data[0..len-1] + STOP (SSD1306 命令/显存写入) */
uint8_t I2c2_Write(uint8_t addr7, const uint8_t *data, uint8_t len);

#endif
