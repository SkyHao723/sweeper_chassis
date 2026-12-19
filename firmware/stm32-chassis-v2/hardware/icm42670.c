#include "stm32f10x.h"
#include "board.h"
#include "i2c1.h"
#include "icm42670.h"

/**
  ******************************************************************************
  * @file    icm42670.c
  * @brief   ICM-42670-P 驱动 (硬件 I2C1, PB6/PB7, 400kHz 主机轮询, 与 AHT20 共总线)
  *
  * 关键寄存器:
  *   0x75 WHO_AM_I        固定 0x67
  *   0x1F PWR_MGMT0       bit1:0 ACCEL_MODE, bit3:2 GYRO_MODE  (3 = 低噪声)
  *   0x20 GYRO_CONFIG0    bit7:5 FS_SEL, bit3:0 ODR
  *   0x21 ACCEL_CONFIG0   bit7:5 FS_SEL, bit3:0 ODR
  *   0x09 TEMP_DATA1..2   温度 16bit 有符号, T = raw/128 + 25
  *   0x0B..0x10           ACCEL X1/X0,Y1/Y0,Z1/Z0
  *   0x11..0x16           GYRO  X1/X0,Y1/Y0,Z1/Z0
  *
  * 量程选择:
  *   ACCEL_FS 010 = ±4g   -> 8192  LSB/g
  *   GYRO_FS  001 = ±1000dps -> 32.8 LSB/(°/s)
  *   ODR 6 = 200Hz (加速度和陀螺都选这个)
  ******************************************************************************
  */

#define ICM_REG_WHO_AM_I 0x75u
#define ICM_REG_PWR_MGMT0 0x1Fu
#define ICM_REG_GYRO_CONFIG0 0x20u
#define ICM_REG_ACCEL_CONFIG0 0x21u
#define ICM_REG_TEMP_DATA1 0x09u
#define ICM_REG_ACCEL_DATA_X1 0x0Bu
#define ICM_REG_GYRO_DATA_X1 0x11u

#define ICM_ADDR_PRIMARY 0x68u
#define ICM_ADDR_ALT 0x69u

/* 配置值: 低噪声模式 / 200Hz / ±4g / ±1000dps */
#define ICM_PWR_MGMT0_LN 0x0Fu
#define ICM_ACCEL_CONFIG0_VAL 0x46u /* 010(±4g) << 5 | 6(200Hz) */
#define ICM_GYRO_CONFIG0_VAL 0x26u  /* 001(±1000dps) << 5 | 6(200Hz) */

static uint8_t s_addr;
static uint8_t s_who_am_i;

/* 写一个寄存器 */
static uint8_t Icm_WriteReg(uint8_t reg, uint8_t value)
{
    return (I2c1_WriteReg(s_addr, reg, &value, 1u) == 0u) ? 1u : 0u;
}

/* 从寄存器开始连读 len 个字节 (自动递增地址) */
static uint8_t Icm_ReadRegs(uint8_t reg, uint8_t *buffer, uint8_t len)
{
    return (I2c1_ReadRegs(s_addr, reg, buffer, len) == 0u) ? 1u : 0u;
}

/* ------------------------------ 对外接口 ------------------------------ */

uint8_t Icm42670_WhoAmI(void)
{
    return s_who_am_i;
}

uint8_t Icm42670_Address(void)
{
    return s_addr;
}

uint8_t Icm42670_Init(void)
{
    uint8_t value = 0;

    s_addr = 0;
    s_who_am_i = 0;

    I2c1_Init();

    /* 先试 0x68, 不行再试 0x69 (AD0 接高就是 0x69) */
    s_addr = ICM_ADDR_PRIMARY;
    if ((Icm_ReadRegs(ICM_REG_WHO_AM_I, &value, 1u) != 0u) && (value == ICM_WHO_AM_I_EXPECTED))
    {
        s_who_am_i = value;
    }
    else
    {
        s_addr = ICM_ADDR_ALT;
        value = 0;
        if ((Icm_ReadRegs(ICM_REG_WHO_AM_I, &value, 1u) != 0u) && (value == ICM_WHO_AM_I_EXPECTED))
        {
            s_who_am_i = value;
        }
        else
        {
            s_addr = 0;
            return 0;
        }
    }

    /* 配置量程与输出速率, 然后打开低噪声模式 */
    if (Icm_WriteReg(ICM_REG_GYRO_CONFIG0, (uint8_t)ICM_GYRO_CONFIG0_VAL) == 0u)
    {
        return 0;
    }
    if (Icm_WriteReg(ICM_REG_ACCEL_CONFIG0, (uint8_t)ICM_ACCEL_CONFIG0_VAL) == 0u)
    {
        return 0;
    }
    if (Icm_WriteReg(ICM_REG_PWR_MGMT0, (uint8_t)ICM_PWR_MGMT0_LN) == 0u)
    {
        return 0;
    }

    /* 陀螺从 standby 到稳定输出需要 ~45ms */
    Board_DwtDelayCycles(72000u * 60u);

    return 1;
}

uint8_t Icm42670_Read(Icm42670_Sample *sample)
{
    uint8_t raw[14];
    int32_t value;

    if (sample == 0)
    {
        return 0;
    }
    if (s_addr == 0u)
    {
        return 0;
    }

    /* 0x09..0x16 共 14 字节: 温度(2) + 加速度(6) + 陀螺(6) */
    if (Icm_ReadRegs(ICM_REG_TEMP_DATA1, raw, 14u) == 0u)
    {
        return 0;
    }

    /* 温度: T = raw / 128 + 25  ->  0.01°C = raw*100/128 + 2500 */
    value = (int32_t)(int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    sample->temp_c100 = (int16_t)((value * 100) / 128 + 2500);

    /* 加速度: ±4g -> 8192 LSB/g ; mg = raw * 1000 / 8192 */
    sample->acc_mg[0] = (int16_t)(((int32_t)(int16_t)(((uint16_t)raw[2] << 8) | raw[3])) * 1000 / 8192);
    sample->acc_mg[1] = (int16_t)(((int32_t)(int16_t)(((uint16_t)raw[4] << 8) | raw[5])) * 1000 / 8192);
    sample->acc_mg[2] = (int16_t)(((int32_t)(int16_t)(((uint16_t)raw[6] << 8) | raw[7])) * 1000 / 8192);

    /* 陀螺: ±1000dps -> 32.8 LSB/(°/s) ; 0.1dps = raw * 10 / 32.8 */
    sample->gyro_0d1dps[0] = (int16_t)(((int32_t)(int16_t)(((uint16_t)raw[8] << 8) | raw[9])) * 1000 / 3280);
    sample->gyro_0d1dps[1] = (int16_t)(((int32_t)(int16_t)(((uint16_t)raw[10] << 8) | raw[11])) * 1000 / 3280);
    sample->gyro_0d1dps[2] = (int16_t)(((int32_t)(int16_t)(((uint16_t)raw[12] << 8) | raw[13])) * 1000 / 3280);

    return 1;
}
