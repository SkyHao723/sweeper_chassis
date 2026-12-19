#include "stm32f10x.h"
#include "board.h"
#include "i2c1.h"

/**
  ******************************************************************************
  * @file    i2c1.c
  * @brief   软件模拟 I2C1 (PB6=SCL, PB7=SDA, 约 100kHz, 开漏)
  *
  * 新板 ICM-42670-P 和 AHT20 共用 PB6/PB7，板载 4.7k 上拉。
  * 软件时序避免 STM32F1 硬件 I2C 外设卡 BUSY 后无法恢复的问题，
  * 每次开始前如果发现 SDA/SCL 被从机拉低，会先发 9 个 SCL 时钟恢复。
  ******************************************************************************
  */

#define I2C1_HALF_DELAY_CYCLES    360u              /* 72MHz 下约 5us，约 100kHz */
#define I2C1_SCL_TIMEOUT_CYCLES   (72000u * 10u)    /* 等待 SCL 释放最长 10ms */
#define I2C1_POWERUP_DELAY_CYCLES (72000u * 2u)     /* 上电后等 2ms */

#define I2C1_SCL_MASK ((uint16_t)BOARD_I2C1_SCL_PIN)
#define I2C1_SDA_MASK ((uint16_t)BOARD_I2C1_SDA_PIN)

static uint8_t s_initialized;

static void I2c1_Delay(void)
{
    Board_DwtDelayCycles(I2C1_HALF_DELAY_CYCLES);
}

static void I2c1_SetScl(uint8_t high)
{
    if (high != 0u)
    {
        BOARD_I2C1_PORT->BSRR = I2C1_SCL_MASK;
    }
    else
    {
        BOARD_I2C1_PORT->BRR = I2C1_SCL_MASK;
    }
}

static void I2c1_SetSda(uint8_t high)
{
    if (high != 0u)
    {
        BOARD_I2C1_PORT->BSRR = I2C1_SDA_MASK;
    }
    else
    {
        BOARD_I2C1_PORT->BRR = I2C1_SDA_MASK;
    }
}

static uint8_t I2c1_ReadScl(void)
{
    return (GPIO_ReadInputDataBit(BOARD_I2C1_PORT, I2C1_SCL_MASK) != Bit_RESET) ? 1u : 0u;
}

static uint8_t I2c1_ReadSda(void)
{
    return (GPIO_ReadInputDataBit(BOARD_I2C1_PORT, I2C1_SDA_MASK) != Bit_RESET) ? 1u : 0u;
}

static uint8_t I2c1_WaitSclHigh(void)
{
    uint32_t start;

    I2c1_SetScl(1u);
    start = BOARD_DWT_CYCCNT;
    while (I2c1_ReadScl() == 0u)
    {
        if ((BOARD_DWT_CYCCNT - start) > I2C1_SCL_TIMEOUT_CYCLES)
        {
            return 0u;
        }
    }
    return 1u;
}

static void I2c1_RecoverBus(void)
{
    uint8_t index;

    I2c1_SetSda(1u);
    I2c1_SetScl(1u);
    I2c1_Delay();

    /* 从机可能正卡在某个字节中间：打 9 个 SCL 让它把字节吐完 */
    for (index = 0u; index < 9u; index++)
    {
        if ((I2c1_ReadScl() != 0u) && (I2c1_ReadSda() != 0u))
        {
            break;
        }
        I2c1_SetScl(0u);
        I2c1_Delay();
        if (I2c1_WaitSclHigh() == 0u)
        {
            break;
        }
        I2c1_Delay();
    }

    /* 补一个 STOP，让所有从机回到空闲 */
    I2c1_SetSda(0u);
    I2c1_Delay();
    if (I2c1_WaitSclHigh() != 0u)
    {
        I2c1_Delay();
    }
    I2c1_SetSda(1u);
    I2c1_Delay();
}

uint8_t I2c1_Init(void)
{
    GPIO_InitTypeDef gpio;

    if (s_initialized != 0u)
    {
        return ((I2c1_ReadScl() != 0u) && (I2c1_ReadSda() != 0u)) ? 1u : 0u;
    }

    RCC_APB2PeriphClockCmd(BOARD_I2C1_GPIO_CLK, ENABLE);

    /* 先释放两根线，再切成开漏输出，避免初始化瞬间把总线拉低 */
    BOARD_I2C1_PORT->BSRR = I2C1_SCL_MASK | I2C1_SDA_MASK;
    gpio.GPIO_Pin = BOARD_I2C1_SCL_PIN | BOARD_I2C1_SDA_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BOARD_I2C1_PORT, &gpio);

    Board_DwtDelayCycles(I2C1_POWERUP_DELAY_CYCLES);
    s_initialized = 1u;

    if ((I2c1_ReadScl() == 0u) || (I2c1_ReadSda() == 0u))
    {
        I2c1_RecoverBus();
    }

    return ((I2c1_ReadScl() != 0u) && (I2c1_ReadSda() != 0u)) ? 1u : 0u;
}

static uint8_t I2c1_Prepare(void)
{
    if (s_initialized == 0u)
    {
        (void)I2c1_Init();
    }

    I2c1_SetScl(1u);
    I2c1_SetSda(1u);
    I2c1_Delay();
    if ((I2c1_ReadScl() != 0u) && (I2c1_ReadSda() != 0u))
    {
        return 1u;
    }

    I2c1_RecoverBus();
    return ((I2c1_ReadScl() != 0u) && (I2c1_ReadSda() != 0u)) ? 1u : 0u;
}

static uint8_t I2c1_Start(void)
{
    I2c1_SetSda(1u);
    if (I2c1_WaitSclHigh() == 0u)
    {
        return 0u;
    }
    if (I2c1_ReadSda() == 0u)
    {
        return 0u;
    }
    I2c1_Delay();
    I2c1_SetSda(0u);
    I2c1_Delay();
    I2c1_SetScl(0u);
    I2c1_Delay();
    return 1u;
}

static uint8_t I2c1_Stop(void)
{
    I2c1_SetSda(0u);
    I2c1_Delay();
    if (I2c1_WaitSclHigh() == 0u)
    {
        return 0u;
    }
    I2c1_Delay();
    I2c1_SetSda(1u);
    I2c1_Delay();
    return 1u;
}

static uint8_t I2c1_WriteByte(uint8_t value)
{
    uint8_t bit;
    uint8_t ack;

    for (bit = 0u; bit < 8u; bit++)
    {
        I2c1_SetSda((((value & (uint8_t)(0x80u >> bit)) != 0u)) ? 1u : 0u);
        I2c1_Delay();
        if (I2c1_WaitSclHigh() == 0u)
        {
            return 0u;
        }
        I2c1_Delay();
        I2c1_SetScl(0u);
        I2c1_Delay();
    }

    /* 第 9 个时钟：释放 SDA，读从机 ACK (0 = ACK) */
    I2c1_SetSda(1u);
    I2c1_Delay();
    if (I2c1_WaitSclHigh() == 0u)
    {
        return 0u;
    }
    I2c1_Delay();
    ack = (I2c1_ReadSda() == 0u) ? 1u : 0u;
    I2c1_SetScl(0u);
    I2c1_Delay();

    return ack;
}

static uint8_t I2c1_ReadByte(uint8_t ack, uint8_t *value)
{
    uint8_t bit;
    uint8_t data = 0u;

    I2c1_SetSda(1u);
    for (bit = 0u; bit < 8u; bit++)
    {
        if (I2c1_WaitSclHigh() == 0u)
        {
            return 0u;
        }
        I2c1_Delay();
        data = (uint8_t)((data << 1) | I2c1_ReadSda());
        I2c1_SetScl(0u);
        I2c1_Delay();
    }

    /* 第 9 个时钟：主机发 ACK (低) 或 NACK (释放) */
    I2c1_SetSda((ack != 0u) ? 0u : 1u);
    I2c1_Delay();
    if (I2c1_WaitSclHigh() == 0u)
    {
        return 0u;
    }
    I2c1_Delay();
    I2c1_SetScl(0u);
    I2c1_Delay();
    I2c1_SetSda(1u);
    I2c1_Delay();

    *value = data;
    return 1u;
}

static uint8_t I2c1_WriteInternal(uint8_t addr7, uint8_t has_reg, uint8_t reg,
                                  const uint8_t *data, uint8_t len)
{
    uint8_t index;

    if ((data == 0) && (len > 0u))
    {
        return 1u;
    }
    if (I2c1_Prepare() == 0u)
    {
        return 1u;
    }
    if (I2c1_Start() == 0u)
    {
        return 1u;
    }

    if (I2c1_WriteByte((uint8_t)(addr7 << 1)) == 0u)
    {
        (void)I2c1_Stop();
        return 1u;
    }

    if (has_reg != 0u)
    {
        if (I2c1_WriteByte(reg) == 0u)
        {
            (void)I2c1_Stop();
            return 1u;
        }
    }

    for (index = 0u; index < len; index++)
    {
        if (I2c1_WriteByte(data[index]) == 0u)
        {
            (void)I2c1_Stop();
            return 1u;
        }
    }

    if (I2c1_Stop() == 0u)
    {
        return 1u;
    }
    return 0u;
}

uint8_t I2c1_Write(uint8_t addr7, const uint8_t *data, uint8_t len)
{
    (void)I2c1_Init();
    return I2c1_WriteInternal(addr7, 0u, 0u, data, len);
}

uint8_t I2c1_WriteReg(uint8_t addr7, uint8_t reg, const uint8_t *data, uint8_t len)
{
    (void)I2c1_Init();
    return I2c1_WriteInternal(addr7, 1u, reg, data, len);
}

static uint8_t I2c1_ReadInternal(uint8_t addr7, uint8_t has_reg, uint8_t reg,
                                 uint8_t *data, uint8_t len)
{
    uint8_t index;

    if ((data == 0) && (len > 0u))
    {
        return 1u;
    }
    if (I2c1_Prepare() == 0u)
    {
        return 1u;
    }
    if (I2c1_Start() == 0u)
    {
        return 1u;
    }

    if (has_reg != 0u)
    {
        if (I2c1_WriteByte((uint8_t)(addr7 << 1)) == 0u)
        {
            (void)I2c1_Stop();
            return 1u;
        }
        if (I2c1_WriteByte(reg) == 0u)
        {
            (void)I2c1_Stop();
            return 1u;
        }
        if (I2c1_Start() == 0u)
        {
            (void)I2c1_Stop();
            return 1u;
        }
    }

    if (I2c1_WriteByte((uint8_t)((addr7 << 1) | 1u)) == 0u)
    {
        (void)I2c1_Stop();
        return 1u;
    }

    for (index = 0u; index < len; index++)
    {
        if (I2c1_ReadByte((index + 1u == len) ? 0u : 1u, &data[index]) == 0u)
        {
            (void)I2c1_Stop();
            return 1u;
        }
    }

    if (I2c1_Stop() == 0u)
    {
        return 1u;
    }
    return 0u;
}

uint8_t I2c1_Read(uint8_t addr7, uint8_t *data, uint8_t len)
{
    (void)I2c1_Init();
    return I2c1_ReadInternal(addr7, 0u, 0u, data, len);
}

uint8_t I2c1_ReadRegs(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len)
{
    (void)I2c1_Init();
    return I2c1_ReadInternal(addr7, 1u, reg, data, len);
}
