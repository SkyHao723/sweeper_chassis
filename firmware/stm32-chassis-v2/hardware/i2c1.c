#include "stm32f10x.h"
#include "board.h"
#include "i2c1.h"

/**
  ******************************************************************************
  * @file    i2c1.c
  * @brief   硬件 I2C1 共享底层 (PB6=SCL, PB7=SDA, 100kHz)
  *
  * 新板 ICM-42670-P 和 AHT20 共用 PB6/PB7，板载 4.7k 上拉。
  * 所有等待都有超时；如果外设卡在 BUSY 或总线被从机拉低，
  * 会切回 GPIO 打 9 个 SCL 时钟并补 STOP，再重新初始化硬件 I2C1。
  ******************************************************************************
  */

#define I2C1_TIMEOUT                200000u
#define I2C1_CLOCK_SPEED            100000u
#define I2C1_POWERUP_DELAY_CYCLES   (72000u * 2u)   /* 上电后等 2ms */
#define I2C1_RECOVER_DELAY_CYCLES   (72000u * 1u)   /* 总线恢复时等 1ms */
#define I2C1_BIT_DELAY_CYCLES       720u            /* 9 个脉冲约 10us 半周期 */

static uint8_t s_initialized;
static uint8_t s_bus_error;

static void I2c1_ClearErrors(void)
{
    I2C_ClearFlag(I2C1, I2C_FLAG_AF | I2C_FLAG_BERR |
                       I2C_FLAG_ARLO | I2C_FLAG_OVR);
}

static uint8_t I2c1_WaitFlag(uint32_t flag, FlagStatus status)
{
    uint32_t guard = 0u;

    while (I2C_GetFlagStatus(I2C1, flag) != status)
    {
        if ((flag == I2C_FLAG_ADDR) &&
            (I2C_GetFlagStatus(I2C1, I2C_FLAG_AF) != RESET))
        {
            return 0u;
        }
        if (I2C_GetFlagStatus(I2C1, I2C_FLAG_BERR) != RESET)
        {
            return 0u;
        }
        guard++;
        if (guard > I2C1_TIMEOUT)
        {
            return 0u;
        }
    }
    return 1u;
}

static void I2c1_ClearAddr(void)
{
    (void)I2C_ReadRegister(I2C1, I2C_Register_SR1);
    (void)I2C_ReadRegister(I2C1, I2C_Register_SR2);
}

static void I2c1_ConfigPins(GPIOMode_TypeDef mode)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin = BOARD_I2C1_SCL_PIN | BOARD_I2C1_SDA_PIN;
    gpio.GPIO_Mode = mode;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BOARD_I2C1_PORT, &gpio);
}

static void I2c1_HardwareInit(void)
{
    I2C_InitTypeDef i2c;

    I2C_DeInit(I2C1);
    i2c.I2C_Mode = I2C_Mode_I2C;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1 = 0x00u;
    i2c.I2C_Ack = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed = I2C1_CLOCK_SPEED;
    I2C_Init(I2C1, &i2c);
    I2C_Cmd(I2C1, ENABLE);
    I2c1_ClearErrors();
}

/* 外设已停用：用 GPIO 把从机从半截字节里放出来，然后重建 I2C1 */
static void I2c1_BusRecover(void)
{
    uint8_t index;

    I2C_Cmd(I2C1, DISABLE);
    I2C_DeInit(I2C1);
    RCC_APB2PeriphClockCmd(BOARD_I2C1_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(BOARD_I2C1_CLK, ENABLE);

    BOARD_I2C1_PORT->BSRR = BOARD_I2C1_SCL_PIN | BOARD_I2C1_SDA_PIN;
    I2c1_ConfigPins(GPIO_Mode_Out_OD);
    Board_DwtDelayCycles(I2C1_RECOVER_DELAY_CYCLES);

    if (GPIO_ReadInputDataBit(BOARD_I2C1_PORT, BOARD_I2C1_SDA_PIN) == Bit_RESET)
    {
        for (index = 0u; index < 9u; index++)
        {
            GPIO_ResetBits(BOARD_I2C1_PORT, BOARD_I2C1_SCL_PIN);
            Board_DwtDelayCycles(I2C1_BIT_DELAY_CYCLES);
            GPIO_SetBits(BOARD_I2C1_PORT, BOARD_I2C1_SCL_PIN);
            Board_DwtDelayCycles(I2C1_BIT_DELAY_CYCLES);
        }

        /* STOP: SCL 高时先把 SDA 拉低，再释放 SDA */
        GPIO_ResetBits(BOARD_I2C1_PORT, BOARD_I2C1_SDA_PIN);
        Board_DwtDelayCycles(I2C1_BIT_DELAY_CYCLES);
        GPIO_SetBits(BOARD_I2C1_PORT, BOARD_I2C1_SCL_PIN);
        Board_DwtDelayCycles(I2C1_BIT_DELAY_CYCLES);
        GPIO_SetBits(BOARD_I2C1_PORT, BOARD_I2C1_SDA_PIN);
        Board_DwtDelayCycles(I2C1_BIT_DELAY_CYCLES);
    }

    BOARD_I2C1_PORT->BSRR = BOARD_I2C1_SCL_PIN | BOARD_I2C1_SDA_PIN;
    I2c1_ConfigPins(GPIO_Mode_AF_OD);
    I2c1_HardwareInit();
    s_bus_error = 0u;
}

void I2c1_Init(void)
{
    if (s_initialized != 0u)
    {
        if ((s_bus_error != 0u) ||
            (I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY) != RESET))
        {
            I2c1_BusRecover();
        }
        return;
    }

    RCC_APB2PeriphClockCmd(BOARD_I2C1_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(BOARD_I2C1_CLK, ENABLE);

    /* 先释放两根线，再切成开漏输出，避免初始化瞬间把总线拉低 */
    BOARD_I2C1_PORT->BSRR = BOARD_I2C1_SCL_PIN | BOARD_I2C1_SDA_PIN;
    I2c1_ConfigPins(GPIO_Mode_Out_OD);
    Board_DwtDelayCycles(I2C1_POWERUP_DELAY_CYCLES);

    s_initialized = 1u;
    if ((GPIO_ReadInputDataBit(BOARD_I2C1_PORT, BOARD_I2C1_SCL_PIN) == Bit_RESET) ||
        (GPIO_ReadInputDataBit(BOARD_I2C1_PORT, BOARD_I2C1_SDA_PIN) == Bit_RESET))
    {
        I2c1_BusRecover();
    }
    else
    {
        I2c1_ConfigPins(GPIO_Mode_AF_OD);
        I2c1_HardwareInit();
        s_bus_error = 0u;
    }
}

static void I2c1_Prepare(void)
{
    I2c1_Init();
    I2c1_ClearErrors();
}

static void I2c1_Cleanup(void)
{
    I2C_GenerateSTOP(I2C1, ENABLE);
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    I2c1_ClearErrors();
    if (I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY) != RESET)
    {
        s_bus_error = 1u;
    }
}

static uint8_t I2c1_Start(void)
{
    I2C_GenerateSTART(I2C1, ENABLE);
    if (I2c1_WaitFlag(I2C_FLAG_SB, SET) == 0u)
    {
        I2c1_Cleanup();
        return 0u;
    }
    return 1u;
}

static uint8_t I2c1_Stop(void)
{
    I2C_GenerateSTOP(I2C1, ENABLE);
    if (I2c1_WaitFlag(I2C_FLAG_BUSY, RESET) == 0u)
    {
        s_bus_error = 1u;
        return 0u;
    }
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

    I2c1_Prepare();
    if (I2c1_Start() == 0u)
    {
        return 1u;
    }

    I2C_Send7bitAddress(I2C1, (uint8_t)(addr7 << 1), I2C_Direction_Transmitter);
    if (I2c1_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
    {
        I2c1_Cleanup();
        return 1u;
    }
    I2c1_ClearAddr();

    if (has_reg != 0u)
    {
        if (I2c1_WaitFlag(I2C_FLAG_TXE, SET) == 0u)
        {
            I2c1_Cleanup();
            return 1u;
        }
        I2C_SendData(I2C1, reg);
    }

    for (index = 0u; index < len; index++)
    {
        if (I2c1_WaitFlag(I2C_FLAG_TXE, SET) == 0u)
        {
            I2c1_Cleanup();
            return 1u;
        }
        I2C_SendData(I2C1, data[index]);
    }

    if (I2c1_WaitFlag(I2C_FLAG_BTF, SET) == 0u)
    {
        I2c1_Cleanup();
        return 1u;
    }
    if (I2c1_Stop() == 0u)
    {
        return 1u;
    }

    return 0u;
}

uint8_t I2c1_Write(uint8_t addr7, const uint8_t *data, uint8_t len)
{
    return I2c1_WriteInternal(addr7, 0u, 0u, data, len);
}

uint8_t I2c1_WriteReg(uint8_t addr7, uint8_t reg, const uint8_t *data, uint8_t len)
{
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
    if (len == 0u)
    {
        return 0u;
    }

    I2c1_Prepare();
    if (I2c1_Start() == 0u)
    {
        return 1u;
    }

    if (has_reg != 0u)
    {
        I2C_Send7bitAddress(I2C1, (uint8_t)(addr7 << 1), I2C_Direction_Transmitter);
        if (I2c1_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
        {
            I2c1_Cleanup();
            return 1u;
        }
        I2c1_ClearAddr();

        if (I2c1_WaitFlag(I2C_FLAG_TXE, SET) == 0u)
        {
            I2c1_Cleanup();
            return 1u;
        }
        I2C_SendData(I2C1, reg);

        if (I2c1_WaitFlag(I2C_FLAG_BTF, SET) == 0u)
        {
            I2c1_Cleanup();
            return 1u;
        }

        /* 重复起始 + 读方向 */
        if (I2c1_Start() == 0u)
        {
            return 1u;
        }
    }

    I2C_Send7bitAddress(I2C1, (uint8_t)(addr7 << 1), I2C_Direction_Receiver);
    if (I2c1_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
    {
        I2c1_Cleanup();
        return 1u;
    }

    for (index = 0u; index < len; index++)
    {
        if ((uint8_t)(index + 1u) == len)
        {
            /* 最后一个字节: 先关 ACK，再读并 STOP */
            I2C_AcknowledgeConfig(I2C1, DISABLE);
        }
        if (index == 0u)
        {
            I2c1_ClearAddr();
        }

        if (I2c1_WaitFlag(I2C_FLAG_RXNE, SET) == 0u)
        {
            I2C_AcknowledgeConfig(I2C1, ENABLE);
            I2c1_Cleanup();
            return 1u;
        }
        data[index] = I2C_ReceiveData(I2C1);
    }

    if (I2c1_Stop() == 0u)
    {
        I2C_AcknowledgeConfig(I2C1, ENABLE);
        return 1u;
    }
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    return 0u;
}

uint8_t I2c1_Read(uint8_t addr7, uint8_t *data, uint8_t len)
{
    return I2c1_ReadInternal(addr7, 0u, 0u, data, len);
}

uint8_t I2c1_ReadRegs(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len)
{
    return I2c1_ReadInternal(addr7, 1u, reg, data, len);
}
