#include "stm32f10x.h"
#include "board.h"
#include "i2c1.h"

/**
  ******************************************************************************
  * @file    i2c1.c
  * @brief   硬件 I2C1 共享底层 (PB6=SCL, PB7=SDA, 400kHz)
  *
  * 引脚与时钟来自 user/board.h，ICM-42670-P 和 AHT20 共用本模块。
  * 所有等待都有超时，I2C 卡死时返回失败，不会把主循环永远卡住。
  ******************************************************************************
  */

#define I2C1_TIMEOUT 20000u

static uint8_t s_initialized;

static uint8_t I2c1_WaitFlag(uint32_t flag, FlagStatus status)
{
    uint32_t guard = 0;

    while (I2C_GetFlagStatus(I2C1, flag) != status)
    {
        guard++;
        if (guard > I2C1_TIMEOUT)
        {
            return 0;
        }
    }
    return 1;
}

static void I2c1_ClearAddr(void)
{
    (void)I2C_ReadRegister(I2C1, I2C_Register_SR1);
    (void)I2C_ReadRegister(I2C1, I2C_Register_SR2);
}

void I2c1_Init(void)
{
    GPIO_InitTypeDef gpio;
    I2C_InitTypeDef i2c;

    if (s_initialized != 0u)
    {
        return;
    }

    RCC_APB2PeriphClockCmd(BOARD_I2C1_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(BOARD_I2C1_CLK, ENABLE);

    /* PB6/PB7 = 复用开漏 (AF_OD)，F1 的 I2C 需要外部上拉 */
    gpio.GPIO_Pin = BOARD_I2C1_SCL_PIN | BOARD_I2C1_SDA_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BOARD_I2C1_PORT, &gpio);

    I2C_DeInit(I2C1);
    i2c.I2C_Mode = I2C_Mode_I2C;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1 = 0x00;
    i2c.I2C_Ack = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed = 400000;
    I2C_Init(I2C1, &i2c);
    I2C_Cmd(I2C1, ENABLE);

    s_initialized = 1u;
}

static uint8_t I2c1_WriteInternal(uint8_t addr7, uint8_t has_reg, uint8_t reg,
                                  const uint8_t *data, uint8_t len)
{
    uint8_t index;

    if (I2c1_WaitFlag(I2C_FLAG_BUSY, RESET) == 0u)
    {
        return 1u;
    }

    I2C_GenerateSTART(I2C1, ENABLE);
    if (I2c1_WaitFlag(I2C_FLAG_SB, SET) == 0u)
    {
        I2C_GenerateSTOP(I2C1, ENABLE);
        return 1u;
    }

    I2C_Send7bitAddress(I2C1, (uint8_t)(addr7 << 1), I2C_Direction_Transmitter);
    if (I2c1_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
    {
        I2C_GenerateSTOP(I2C1, ENABLE);
        return 1u;
    }
    I2c1_ClearAddr();

    if (has_reg != 0u)
    {
        if (I2c1_WaitFlag(I2C_FLAG_TXE, SET) == 0u)
        {
            I2C_GenerateSTOP(I2C1, ENABLE);
            return 1u;
        }
        I2C_SendData(I2C1, reg);
    }

    for (index = 0u; index < len; index++)
    {
        if (I2c1_WaitFlag(I2C_FLAG_TXE, SET) == 0u)
        {
            I2C_GenerateSTOP(I2C1, ENABLE);
            return 1u;
        }
        I2C_SendData(I2C1, data[index]);
    }

    if (I2c1_WaitFlag(I2C_FLAG_BTF, SET) == 0u)
    {
        I2C_GenerateSTOP(I2C1, ENABLE);
        return 1u;
    }
    I2C_GenerateSTOP(I2C1, ENABLE);

    return 0u;
}

uint8_t I2c1_Write(uint8_t addr7, const uint8_t *data, uint8_t len)
{
    I2c1_Init();
    return I2c1_WriteInternal(addr7, 0u, 0u, data, len);
}

uint8_t I2c1_WriteReg(uint8_t addr7, uint8_t reg, const uint8_t *data, uint8_t len)
{
    I2c1_Init();
    return I2c1_WriteInternal(addr7, 1u, reg, data, len);
}

static uint8_t I2c1_ReadInternal(uint8_t addr7, uint8_t has_reg, uint8_t reg,
                                 uint8_t *data, uint8_t len)
{
    uint8_t index;

    if (I2c1_WaitFlag(I2C_FLAG_BUSY, RESET) == 0u)
    {
        return 1u;
    }

    I2C_GenerateSTART(I2C1, ENABLE);
    if (I2c1_WaitFlag(I2C_FLAG_SB, SET) == 0u)
    {
        I2C_GenerateSTOP(I2C1, ENABLE);
        return 1u;
    }

    if (has_reg != 0u)
    {
        I2C_Send7bitAddress(I2C1, (uint8_t)(addr7 << 1), I2C_Direction_Transmitter);
        if (I2c1_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
        {
            I2C_GenerateSTOP(I2C1, ENABLE);
            return 1u;
        }
        I2c1_ClearAddr();

        if (I2c1_WaitFlag(I2C_FLAG_TXE, SET) == 0u)
        {
            I2C_GenerateSTOP(I2C1, ENABLE);
            return 1u;
        }
        I2C_SendData(I2C1, reg);

        if (I2c1_WaitFlag(I2C_FLAG_BTF, SET) == 0u)
        {
            I2C_GenerateSTOP(I2C1, ENABLE);
            return 1u;
        }

        /* 重复起始 + 读方向 */
        I2C_GenerateSTART(I2C1, ENABLE);
        if (I2c1_WaitFlag(I2C_FLAG_SB, SET) == 0u)
        {
            I2C_GenerateSTOP(I2C1, ENABLE);
            return 1u;
        }
    }

    I2C_Send7bitAddress(I2C1, (uint8_t)(addr7 << 1), I2C_Direction_Receiver);
    if (I2c1_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
    {
        I2C_GenerateSTOP(I2C1, ENABLE);
        return 1u;
    }

    for (index = 0u; index < len; index++)
    {
        if ((uint8_t)(index + 1u) == len)
        {
            /* 最后一个字节: 先关 ACK 再清 ADDR，读完发 STOP */
            I2C_AcknowledgeConfig(I2C1, DISABLE);
        }
        if (index == 0u)
        {
            I2c1_ClearAddr();
        }

        if (I2c1_WaitFlag(I2C_FLAG_RXNE, SET) == 0u)
        {
            I2C_AcknowledgeConfig(I2C1, ENABLE);
            I2C_GenerateSTOP(I2C1, ENABLE);
            return 1u;
        }
        data[index] = I2C_ReceiveData(I2C1);

        if ((uint8_t)(index + 1u) == len)
        {
            I2C_GenerateSTOP(I2C1, ENABLE);
        }
    }

    I2C_AcknowledgeConfig(I2C1, ENABLE);
    return 0u;
}

uint8_t I2c1_Read(uint8_t addr7, uint8_t *data, uint8_t len)
{
    I2c1_Init();
    return I2c1_ReadInternal(addr7, 0u, 0u, data, len);
}

uint8_t I2c1_ReadRegs(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len)
{
    I2c1_Init();
    return I2c1_ReadInternal(addr7, 1u, reg, data, len);
}
