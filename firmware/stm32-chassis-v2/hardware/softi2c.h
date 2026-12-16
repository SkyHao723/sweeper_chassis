#ifndef __SOFTI2C_H
#define __SOFTI2C_H

/**
  ******************************************************************************
  * @file    softi2c.h
  * @brief   软件模拟 I2C 总线 (多总线, 主机模式)
  *
  * 为什么用软件 I2C:
  *   STM32F103 的 I2C2 只在 PB10/PB11 (这两个脚已保留未用),
  *   PB8/PB9 其实是 I2C1 的重映射脚 —— 硬件 I2C1 留给 IMU (PB6/PB7),
  *   所以显示/AHT20 这条总线就用软件模拟, 引脚随便挑。
  *
  * 现在一共两条软件 I2C:
  *   总线 0 (MAIN)   PB8=SCL PB9=SDA    SSD1306(0x3C) + AHT20(0x38)
  *   总线 1 (SENSOR) PA0=SCL PA1=SDA    原 INA226 液位计, 现保留未用
  *
  * 两种输出模式 (每条总线自己选):
  *   开漏 (总线 0): 配成 Out_OD, 外部必须有上拉 (屏/AHT20 模块自带 4.7k)。
  *                  写 1 = 释放总线靠上拉变高, 写 0 = 主动拉低。
  *   准双向 (总线 1): 写 1 = 切成"输入上拉"(内部 40k 把线拉高),
  *                  写 0 = 切成推挽输出低。这样即使外部没有上拉电阻
  *                  (当初自己焊的 INA226 小板经常没焊上拉) 总线也能工作,
  *                  代价是上升沿变慢, 所以这条总线的时钟故意放得很慢。
  *
  * 读 IDR 就是读实际电平, 所以读 ACK 不用切换输入模式。
  ******************************************************************************
  */

#include "stm32f10x.h"

/* 半周期延时(CPU 周期数), 72MHz 下 1 周期 = 13.89ns
   总线 0: 200  -> 半周期 2.8us, SCL ≈ 180kHz (屏和 AHT20 有 4.7k 上拉)
   总线 1: 1500 -> 半周期 21us,  SCL ≈ 24kHz (靠内部 40k 上拉, 慢一点稳) */
#define SOFTI2C_MAIN_HALF_DELAY 200u
#define SOFTI2C_SENSOR_HALF_DELAY 1500u

/* 总线编号 */
#define SOFTI2C_BUS_MAIN 0u   /* PB8/PB9: 显示屏 + AHT20 */
#define SOFTI2C_BUS_SENSOR 1u /* PA0/PA1: 原 INA226, 现未用 */
#define SOFTI2C_BUS_COUNT 2u

/* ---------------------- 总线 0 的老接口 (保持不变) ---------------------- */

/* 把 PB8/PB9 配成开漏, 并给总线一个空闲状态(两根都释放) */
void SoftI2c_Init(void);

/* 总线复位: 如果从机卡住把 SDA 拉低, 打 9 个时钟再发 STOP 把它放出来 */
void SoftI2c_BusReset(void);

void SoftI2c_Start(void);
void SoftI2c_Stop(void);

/* 写一个字节, 返回 0 = 收到 ACK, 1 = 没有 ACK */
uint8_t SoftI2c_WriteByte(uint8_t value);

/* 读一个字节; ack != 0 表示读完要回 ACK(继续读), 0 表示回 NAK(最后一个字节) */
uint8_t SoftI2c_ReadByte(uint8_t ack);

/* 写: START + addr + data[0..len-1] + STOP。返回 0 = 成功 */
uint8_t SoftI2c_WriteBytes(uint8_t address, const uint8_t *data, uint8_t len);

/* 读: START + addr|R + 读 len 字节 + STOP。返回 0 = 成功 */
uint8_t SoftI2c_ReadBytes(uint8_t address, uint8_t *data, uint8_t len);

/* ---------------------- 多总线接口 (bus = SOFTI2C_BUS_*) ---------------------- */

/* 初始化指定的总线 (可重复调用, 内部会把两根线拉高再切成空闲状态) */
void SoftI2c_InitBus(uint8_t bus);

/* 指定总线的复位时序 */
void SoftI2c_BusResetBus(uint8_t bus);

/* 只发地址看有没有 ACK (设备探测用)。返回 0 = 有器件应答 */
uint8_t SoftI2c_ProbeBus(uint8_t bus, uint8_t address);

/* 诊断用: 把 SCL/SDA 的角色对调后再探一次。返回 0 = 对调后能 ACK,
   说明实际接线跟代码里的定义反了 (SDA/SCL 接反是很常见的接线错误) */
uint8_t SoftI2c_ProbeBusSwapped(uint8_t bus, uint8_t address);

/* 指定总线的事务, 语义与上面总线 0 的版本一致 */
uint8_t SoftI2c_WriteBytesBus(uint8_t bus, uint8_t address, const uint8_t *data, uint8_t len);
uint8_t SoftI2c_ReadBytesBus(uint8_t bus, uint8_t address, uint8_t *data, uint8_t len);

/* 读 16 位寄存器 (如 INA226 这类器件): 写寄存器号 -> 重复起始 -> 读 2 字节(高字节在前)
   返回 0 = 成功; 非 0 = 失败在第几步(N), 便于排查 */
uint8_t SoftI2c_ReadReg16Bus(uint8_t bus, uint8_t address, uint8_t reg, uint16_t *out);

/* 写 16 位寄存器: START + addr + reg + hi + lo + STOP。返回 0 = 成功 */
uint8_t SoftI2c_WriteReg16Bus(uint8_t bus, uint8_t address, uint8_t reg, uint16_t value);

/* 读两条线的实际电平, bit0=SCL bit1=SDA (诊断"线上到底有没有上拉/是不是被拉死") */
uint8_t SoftI2c_LinesBus(uint8_t bus);

#endif
