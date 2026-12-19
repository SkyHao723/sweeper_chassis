#include "stm32f10x.h"
#include "board.h"
#include "i2c2.h"

/**
  ******************************************************************************
  * @file    i2c2.c
  * @brief   硬件 I2C2 底层 (PB10=SCL, PB11=SDA, 100kHz)
  *
  * I2C2 是预留给外接 0.96 寸 OLED 的总线，可能没接屏幕。
  * 没接屏幕时总线可能悬空或 BUSY，所有等待都有超时，并且每次 I2c2_Init()
  * 都会检查/恢复总线，保证探测失败后不会卡住主循环。
  ******************************************************************************
  */

/* 选配屏幕可能完全没接，等待必须尽快超时，避免拖慢上电和主循环 */
#define I2C2_TIMEOUT                10000u
#define I2C2_CLOCK_SPEED            100000u
#define I2C2_POWERUP_DELAY_CYCLES   (72000u * 2u)   /* 上电后等 2ms */
#define I2C2_RECOVER_DELAY_CYCLES   (72000u * 1u)   /* 总线恢复时等 1ms */
#define I2C2_BIT_DELAY_CYCLES       720u            /* 9 个脉冲约 10us 半周期 */

static uint8_t s_initialized;
static uint8_t s_bus_error;

static void I2c2_ClearErrors(void)
{
    I2C_ClearFlag(I2C2, I2C_FLAG_AF | I2C_FLAG_BERR |
                       I2C_FLAG_ARLO | I2C_FLAG_OVR);
}

static uint8_t I2c2_WaitFlag(uint32_t flag, FlagStatus status)
{
    uint32_t guard = 0u;

    while (I2C_GetFlagStatus(I2C2, flag) != status)
    {
        if ((flag == I2C_FLAG_ADDR) &&
            (I2C_GetFlagStatus(I2C2, I2C_FLAG_AF) != RESET))
        {
            return 0u;
        }
        if (I2C_GetFlagStatus(I2C2, I2C_FLAG_BERR) != RESET)
        {
            return 0u;
        }
        guard++;
        if (guard > I2C2_TIMEOUT)
        {
            return 0u;
        }
    }
    return 1u;
}

static void I2c2_ClearAddr(void)
{
    (void)I2C_ReadRegister(I2C2, I2C_Register_SR1);
    (void)I2C_ReadRegister(I2C2, I2C_Register_SR2);
}

static void I2c2_ConfigPins(GPIOMode_TypeDef mode)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin = BOARD_I2C2_SCL_PIN | BOARD_I2C2_SDA_PIN;
    gpio.GPIO_Mode = mode;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BOARD_I2C2_PORT, &gpio);
}

static void I2c2_HardwareInit(void)
{
    I2C_InitTypeDef i2c;

    I2C_DeInit(I2C2);
    i2c.I2C_Mode = I2C_Mode_I2C;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1 = 0x00u;
    i2c.I2C_Ack = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed = I2C2_CLOCK_SPEED;
    I2C_Init(I2C2, &i2c);
    I2C_Cmd(I2C2, ENABLE);
    I2c2_ClearErrors();
}

/* 外设已停用：用 GPIO 把从机从半截字节里放出来，然后重建 I2C2 */
static void I2c2_BusRecover(void)
{
    uint8_t index;

    I2C_Cmd(I2C2, DISABLE);
    I2C_DeInit(I2C2);
    RCC_APB2PeriphClockCmd(BOARD_I2C2_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(BOARD_I2C2_CLK, ENABLE);

    BOARD_I2C2_PORT->BSRR = BOARD_I2C2_SCL_PIN | BOARD_I2C2_SDA_PIN;
    I2c2_ConfigPins(GPIO_Mode_Out_OD);
    Board_DwtDelayCycles(I2C2_RECOVER_DELAY_CYCLES);

    if (GPIO_ReadInputDataBit(BOARD_I2C2_PORT, BOARD_I2C2_SDA_PIN) == Bit_RESET)
    {
        for (index = 0u; index < 9u; index++)
        {
            GPIO_ResetBits(BOARD_I2C2_PORT, BOARD_I2C2_SCL_PIN);
            Board_DwtDelayCycles(I2C2_BIT_DELAY_CYCLES);
            GPIO_SetBits(BOARD_I2C2_PORT, BOARD_I2C2_SCL_PIN);
            Board_DwtDelayCycles(I2C2_BIT_DELAY_CYCLES);
        }

        /* STOP: SCL 高时先把 SDA 拉低，再释放 SDA */
        GPIO_ResetBits(BOARD_I2C2_PORT, BOARD_I2C2_SDA_PIN);
        Board_DwtDelayCycles(I2C2_BIT_DELAY_CYCLES);
        GPIO_SetBits(BOARD_I2C2_PORT, BOARD_I2C2_SCL_PIN);
        Board_DwtDelayCycles(I2C2_BIT_DELAY_CYCLES);
        GPIO_SetBits(BOARD_I2C2_PORT, BOARD_I2C2_SDA_PIN);
        Board_DwtDelayCycles(I2C2_BIT_DELAY_CYCLES);
    }

    BOARD_I2C2_PORT->BSRR = BOARD_I2C2_SCL_PIN | BOARD_I2C2_SDA_PIN;
    I2c2_ConfigPins(GPIO_Mode_AF_OD);
    I2c2_HardwareInit();
    s_bus_error = 0u;
}

void I2c2_Init(void)
{
    if (s_initialized != 0u)
    {
        if ((s_bus_error != 0u) ||
            (I2C_GetFlagStatus(I2C2, I2C_FLAG_BUSY) != RESET))
        {
            I2c2_BusRecover();
        }
        return;
    }

    RCC_APB2PeriphClockCmd(BOARD_I2C2_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(BOARD_I2C2_CLK, ENABLE);

    /* 先释放两根线，再切成开漏输出，避免初始化瞬间把总线拉低 */
    BOARD_I2C2_PORT->BSRR = BOARD_I2C2_SCL_PIN | BOARD_I2C2_SDA_PIN;
    I2c2_ConfigPins(GPIO_Mode_Out_OD);
    Board_DwtDelayCycles(I2C2_POWERUP_DELAY_CYCLES);

    s_initialized = 1u;
    if ((GPIO_ReadInputDataBit(BOARD_I2C2_PORT, BOARD_I2C2_SCL_PIN) == Bit_RESET) ||
        (GPIO_ReadInputDataBit(BOARD_I2C2_PORT, BOARD_I2C2_SDA_PIN) == Bit_RESET))
    {
        I2c2_BusRecover();
    }
    else
    {
        I2c2_ConfigPins(GPIO_Mode_AF_OD);
        I2c2_HardwareInit();
        s_bus_error = 0u;
    }
}

static void I2c2_Cleanup(void)
{
    I2C_GenerateSTOP(I2C2, ENABLE);
    I2C_AcknowledgeConfig(I2C2, ENABLE);
    I2c2_ClearErrors();
    if (I2C_GetFlagStatus(I2C2, I2C_FLAG_BUSY) != RESET)
    {
        s_bus_error = 1u;
    }
}

static uint8_t I2c2_Start(void)
{
    I2C_GenerateSTART(I2C2, ENABLE);
    if (I2c2_WaitFlag(I2C_FLAG_SB, SET) == 0u)
    {
        I2c2_Cleanup();
        return 0u;
    }
    return 1u;
}

static uint8_t I2c2_Stop(void)
{
    I2C_GenerateSTOP(I2C2, ENABLE);
    if (I2c2_WaitFlag(I2C_FLAG_BUSY, RESET) == 0u)
    {
        s_bus_error = 1u;
        return 0u;
    }
    return 1u;
}

uint8_t I2c2_Probe(uint8_t addr7)
{
    I2C_AcknowledgeConfig(I2C2, ENABLE);
    I2c2_ClearErrors();
    if (I2c2_Start() == 0u)
    {
        return 1u;
    }

    I2C_Send7bitAddress(I2C2, (uint8_t)(addr7 << 1), I2C_Direction_Transmitter);
    if (I2c2_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
    {
        I2c2_Cleanup();
        return 1u;
    }
    I2c2_ClearAddr();
    if (I2c2_Stop() == 0u)
    {
        return 1u;
    }
    return 0u;
}

uint8_t I2c2_Write(uint8_t addr7, const uint8_t *data, uint8_t len)
{
    uint8_t index;

    if ((data == 0) && (len > 0u))
    {
        return 1u;
    }

    I2C_AcknowledgeConfig(I2C2, ENABLE);
    I2c2_ClearErrors();
    if (I2c2_Start() == 0u)
    {
        return 1u;
    }

    I2C_Send7bitAddress(I2C2, (uint8_t)(addr7 << 1), I2C_Direction_Transmitter);
    if (I2c2_WaitFlag(I2C_FLAG_ADDR, SET) == 0u)
    {
        I2c2_Cleanup();
        return 1u;
    }
    I2c2_ClearAddr();

    for (index = 0u; index < len; index++)
    {
        if (I2c2_WaitFlag(I2C_FLAG_TXE, SET) == 0u)
        {
            I2c2_Cleanup();
            return 1u;
        }
        I2C_SendData(I2C2, data[index]);
    }

    if (I2c2_WaitFlag(I2C_FLAG_BTF, SET) == 0u)
    {
        I2c2_Cleanup();
        return 1u;
    }
    if (I2c2_Stop() == 0u)
    {
        return 1u;
    }
    return 0u;
}
