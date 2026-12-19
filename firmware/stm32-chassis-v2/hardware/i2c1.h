#ifndef __I2C1_H
#define __I2C1_H

/**
  ******************************************************************************
  * @file    i2c1.h
  * @brief   软件模拟 I2C1 共享底层 (PB6=SCL, PB7=SDA, 约 100kHz)
  *
  * 新板 I2C1 同时挂 ICM-42670-P (0x68/0x69) 和 AHT20 (0x38)。
  * 所有调用都显式传 7 位从机地址，返回 0 = 成功，非 0 = 失败。
  ******************************************************************************
  */

#include "stm32f10x.h"

/* 配置 PB6/PB7 开漏并尝试总线恢复；返回 1 = 总线空闲，0 = 线被拉低 */
uint8_t I2c1_Init(void);

/* START + addr + data[0..len-1] + STOP (AHT20 命令) */
uint8_t I2c1_Write(uint8_t addr7, const uint8_t *data, uint8_t len);

/* START + addr|R + data[0..len-1] + STOP (AHT20 读状态/读 7 字节) */
uint8_t I2c1_Read(uint8_t addr7, uint8_t *data, uint8_t len);

/* 写寄存器: START + addr + reg + data[0..len-1] + STOP (ICM42670 写寄存器) */
uint8_t I2c1_WriteReg(uint8_t addr7, uint8_t reg, const uint8_t *data, uint8_t len);

/* 读寄存器: START + addr + reg + 重复 START + addr|R + data[0..len-1] + STOP */
uint8_t I2c1_ReadRegs(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len);

#endif
