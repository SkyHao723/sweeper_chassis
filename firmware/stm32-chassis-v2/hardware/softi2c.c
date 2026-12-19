#include "stm32f10x.h"
#include "board.h"
#include "softi2c.h"

/**
  ******************************************************************************
  * @file    softi2c.c
  * @brief   软件模拟 I2C (主机模式) —— 支持多条总线
  *
  * 总线表:
  *   0  MAIN    PB10=SCL PB11=SDA 开漏,   180kHz   SSD1306 (外接 I2C2 小屏)
  *   1  SENSOR  PA0=SCL PA1=SDA   准双向, 24kHz    原 INA226 液位计, 旧板遗留未用
  *
  * 所有底层函数都收一个 const Si2c_Config*, 没有"当前总线"这种全局状态,
  * 两条总线可以随便交替访问, 不会因为忘记切回来而写错屏。
  ******************************************************************************
  */

typedef struct
{
    GPIO_TypeDef *port;
    uint8_t       scl_pin;    /* 引脚号 0~15 */
    uint8_t       sda_pin;
    uint32_t      clk;
    uint32_t      half_delay; /* 半周期延时, 单位 CPU 周期 */
    uint8_t       hybrid;     /* 1 = 准双向(内部上拉), 0 = 开漏 */
} Si2c_Config;

static const Si2c_Config s_bus[SOFTI2C_BUS_COUNT] = {
    /* 0 MAIN: PB10/PB11, 开漏, 屏幕模块外部 4.7k 上拉 */
    {BOARD_SCREEN_I2C_PORT, 10u, 11u, BOARD_SCREEN_I2C_CLK, SOFTI2C_MAIN_HALF_DELAY, 0u},
    /* 1 SENSOR: PA0/PA1, 准双向, 靠内部 40k 上拉也能跑 */
    {GPIOA, 0u, 1u, RCC_APB2Periph_GPIOA, SOFTI2C_SENSOR_HALF_DELAY, 1u},
};

static const Si2c_Config *Bus_Get(uint8_t bus)
{
    if (bus >= (uint8_t)SOFTI2C_BUS_COUNT)
    {
        bus = SOFTI2C_BUS_MAIN;
    }
    return &s_bus[bus];
}

static uint16_t Pin_Mask(uint8_t pin)
{
    return (uint16_t)(1u << pin);
}

/* 把一个引脚切成"释放(输入上拉)"或"输出低"。只在准双向模式下用。
   STM32F1 的 CRL/CRH 每个引脚占 4 bit: 0x8 = 输入上拉/下拉, 0x2 = 输出推挽 2MHz */
static void Si2c_PinMode(const Si2c_Config *bus, uint8_t pin, uint8_t output_low)
{
    volatile uint32_t *reg;
    uint32_t shift;
    uint32_t value;

    if (pin < 8u)
    {
        reg = &bus->port->CRL;
    }
    else
    {
        reg = &bus->port->CRH;
    }
    shift = (uint32_t)(pin & 7u) * 4u;
    value = (output_low != 0u) ? 0x2u : 0x8u;

    *reg = (*reg & ~(0xFu << shift)) | (value << shift);
}

/* ------------------------------ 底层时序 ------------------------------ */

static void Si2c_Delay(const Si2c_Config *bus)
{
    Board_DwtDelayCycles(bus->half_delay);
}

static void Si2c_Set(const Si2c_Config *bus, uint8_t pin, uint8_t high)
{
    uint16_t mask = Pin_Mask(pin);

    if (bus->hybrid == 0u)
    {
        /* 开漏: 写 1 释放(靠外部上拉), 写 0 拉低 */
        if (high != 0u)
        {
            bus->port->BSRR = (uint32_t)mask;
        }
        else
        {
            bus->port->BRR = (uint32_t)mask;
        }
    }
    else
    {
        if (high != 0u)
        {
            /* 先切成输入上拉(此时 ODR 还是 1, 内部 40k 开始把线拉起),
               全程没有推挽强驱动高, 不会和从机的 ACK 顶牛 */
            Si2c_PinMode(bus, pin, 0u);
            bus->port->BSRR = (uint32_t)mask;
        }
        else
        {
            /* 先把 ODR 清 0 (还在输入模式, 只是变成弱下拉), 再切成推挽输出低 */
            bus->port->BRR = (uint32_t)mask;
            Si2c_PinMode(bus, pin, 1u);
        }
    }
    Si2c_Delay(bus);
}

static void Si2c_Scl(const Si2c_Config *bus, uint8_t high)
{
    Si2c_Set(bus, bus->scl_pin, high);
}

static void Si2c_Sda(const Si2c_Config *bus, uint8_t high)
{
    Si2c_Set(bus, bus->sda_pin, high);
}

static uint8_t Si2c_SdaRead(const Si2c_Config *bus)
{
    return (GPIO_ReadInputDataBit(bus->port, Pin_Mask(bus->sda_pin)) != Bit_RESET) ? 1u : 0u;
}

static void Si2c_InitBusConfig(const Si2c_Config *bus)
{
    GPIO_InitTypeDef gpio;
    uint16_t mask = (uint16_t)(Pin_Mask(bus->scl_pin) | Pin_Mask(bus->sda_pin));

    RCC_APB2PeriphClockCmd(bus->clk, ENABLE);

    /* 先当普通推挽输出把两根都拉高(给总线一个确定的空闲状态), 再切成工作模式 */
    bus->port->BSRR = (uint32_t)mask;
    gpio.GPIO_Pin = mask;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(bus->port, &gpio);
    Board_DwtDelayCycles(72000u * 2u); /* 等 2ms, 让挂在总线上的器件上电稳定 */

    if (bus->hybrid == 0u)
    {
        gpio.GPIO_Mode = GPIO_Mode_Out_OD;
        GPIO_Init(bus->port, &gpio);
        bus->port->BSRR = (uint32_t)mask;
    }
    else
    {
        /* 准双向上电后处于"已释放"状态: 输入上拉 + ODR=1 */
        bus->port->BSRR = (uint32_t)mask;
        Si2c_PinMode(bus, bus->scl_pin, 0u);
        Si2c_PinMode(bus, bus->sda_pin, 0u);
    }

    Si2c_Scl(bus, 1);
    Si2c_Sda(bus, 1);
}

static void Si2c_BusResetConfig(const Si2c_Config *bus)
{
    uint8_t i;

    /* 从机如果正卡在"输出低"的状态, 给它补 9 个时钟让它把字节吐完 */
    Si2c_Sda(bus, 1);
    for (i = 0; i < 9u; i++)
    {
        Si2c_Scl(bus, 1);
        Si2c_Scl(bus, 0);
    }
    Si2c_Sda(bus, 0);
    Si2c_Scl(bus, 1);
    Si2c_Sda(bus, 1);
}

static void Si2c_StartConfig(const Si2c_Config *bus)
{
    Si2c_Sda(bus, 1);
    Si2c_Scl(bus, 1);
    Si2c_Sda(bus, 0);
    Si2c_Scl(bus, 0);
}

static void Si2c_StopConfig(const Si2c_Config *bus)
{
    Si2c_Sda(bus, 0);
    Si2c_Scl(bus, 1);
    Si2c_Sda(bus, 1);
}

static uint8_t Si2c_WriteByteConfig(const Si2c_Config *bus, uint8_t value)
{
    uint8_t bit;
    uint8_t mask;

    for (bit = 0u; bit < 8u; bit++)
    {
        mask = (uint8_t)(0x80u >> bit);
        Si2c_Sda(bus, ((value & mask) != 0u) ? 1u : 0u);
        Si2c_Scl(bus, 1);
        Si2c_Scl(bus, 0);
    }

    /* 第 9 个时钟: 释放 SDA, 读从机的应答 (低 = ACK) */
    Si2c_Sda(bus, 1);
    Si2c_Scl(bus, 1);
    bit = Si2c_SdaRead(bus);
    Si2c_Scl(bus, 0);

    return (bit != 0u) ? 1u : 0u;
}

static uint8_t Si2c_ReadByteConfig(const Si2c_Config *bus, uint8_t ack)
{
    uint8_t bit;
    uint8_t value = 0u;

    Si2c_Sda(bus, 1); /* 释放 SDA, 让从机驱动 */
    for (bit = 0u; bit < 8u; bit++)
    {
        Si2c_Scl(bus, 1);
        value = (uint8_t)(value << 1);
        if (Si2c_SdaRead(bus) != 0u)
        {
            value = (uint8_t)(value | 0x01u);
        }
        Si2c_Scl(bus, 0);
    }

    /* 第 9 个时钟: 主机回 ACK(0) 或 NAK(1) */
    Si2c_Sda(bus, (ack != 0u) ? 0u : 1u);
    Si2c_Scl(bus, 1);
    Si2c_Scl(bus, 0);
    Si2c_Sda(bus, 1);

    return value;
}

/* ------------------------------ 总线 0 老接口 ------------------------------ */

void SoftI2c_Init(void)
{
    SoftI2c_InitBus(SOFTI2C_BUS_MAIN);
}

void SoftI2c_BusReset(void)
{
    SoftI2c_BusResetBus(SOFTI2C_BUS_MAIN);
}

void SoftI2c_Start(void)
{
    Si2c_StartConfig(Bus_Get(SOFTI2C_BUS_MAIN));
}

void SoftI2c_Stop(void)
{
    Si2c_StopConfig(Bus_Get(SOFTI2C_BUS_MAIN));
}

uint8_t SoftI2c_WriteByte(uint8_t value)
{
    return Si2c_WriteByteConfig(Bus_Get(SOFTI2C_BUS_MAIN), value);
}

uint8_t SoftI2c_ReadByte(uint8_t ack)
{
    return Si2c_ReadByteConfig(Bus_Get(SOFTI2C_BUS_MAIN), ack);
}

uint8_t SoftI2c_WriteBytes(uint8_t address, const uint8_t *data, uint8_t len)
{
    return SoftI2c_WriteBytesBus(SOFTI2C_BUS_MAIN, address, data, len);
}

uint8_t SoftI2c_ReadBytes(uint8_t address, uint8_t *data, uint8_t len)
{
    return SoftI2c_ReadBytesBus(SOFTI2C_BUS_MAIN, address, data, len);
}

/* ------------------------------ 多总线接口 ------------------------------ */

void SoftI2c_InitBus(uint8_t bus)
{
    Si2c_InitBusConfig(Bus_Get(bus));
}

void SoftI2c_BusResetBus(uint8_t bus)
{
    Si2c_BusResetConfig(Bus_Get(bus));
}

uint8_t SoftI2c_ProbeBus(uint8_t bus, uint8_t address)
{
    const Si2c_Config *cfg = Bus_Get(bus);
    uint8_t nack;

    Si2c_StartConfig(cfg);
    nack = Si2c_WriteByteConfig(cfg, address);
    Si2c_StopConfig(cfg);

    return nack;
}

uint8_t SoftI2c_ProbeBusSwapped(uint8_t bus, uint8_t address)
{
    const Si2c_Config *orig = Bus_Get(bus);
    Si2c_Config swapped = *orig;
    uint8_t tmp;
    uint8_t nack;

    /* 只是把"谁当 SCL"临时换一下, 用来检查用户是不是把 SDA/SCL 接反了 */
    tmp = swapped.scl_pin;
    swapped.scl_pin = swapped.sda_pin;
    swapped.sda_pin = tmp;

    swapped.port->BSRR = (uint32_t)(Pin_Mask(swapped.scl_pin) | Pin_Mask(swapped.sda_pin));
    Si2c_PinMode(&swapped, swapped.scl_pin, 0u);
    Si2c_PinMode(&swapped, swapped.sda_pin, 0u);

    Si2c_StartConfig(&swapped);
    nack = Si2c_WriteByteConfig(&swapped, address);
    Si2c_StopConfig(&swapped);

    return nack;
}

uint8_t SoftI2c_WriteBytesBus(uint8_t bus, uint8_t address, const uint8_t *data, uint8_t len)
{
    const Si2c_Config *cfg = Bus_Get(bus);
    uint8_t i;
    uint8_t result = 0u;

    Si2c_StartConfig(cfg);
    result = Si2c_WriteByteConfig(cfg, address);
    for (i = 0u; (i < len) && (result == 0u); i++)
    {
        result = Si2c_WriteByteConfig(cfg, data[i]);
    }
    Si2c_StopConfig(cfg);

    return result;
}

uint8_t SoftI2c_ReadBytesBus(uint8_t bus, uint8_t address, uint8_t *data, uint8_t len)
{
    const Si2c_Config *cfg = Bus_Get(bus);
    uint8_t i;
    uint8_t nack;

    Si2c_StartConfig(cfg);
    /* ★ 读操作必须把地址字节的最低位置 1 (R/W=1), 否则从机还以为主机在写,
         它只会回 ACK 不驱动 SDA, 读回来全是 0xFF (这个 bug 真踩过) */
    nack = Si2c_WriteByteConfig(cfg, (uint8_t)(address | 0x01u));
    if (nack != 0u)
    {
        Si2c_StopConfig(cfg);
        return nack;
    }

    for (i = 0u; i < len; i++)
    {
        /* 最后一个字节回 NAK, 让从机知道不用再发了 */
        data[i] = Si2c_ReadByteConfig(cfg, ((i + 1u) < len) ? 1u : 0u);
    }
    Si2c_StopConfig(cfg);

    return 0u;
}

uint8_t SoftI2c_ReadReg16Bus(uint8_t bus, uint8_t address, uint8_t reg, uint16_t *out)
{
    const Si2c_Config *cfg = Bus_Get(bus);
    uint8_t hi;
    uint8_t lo;

    if (out == 0)
    {
        return 1u;
    }

    Si2c_StartConfig(cfg);
    if (Si2c_WriteByteConfig(cfg, address) != 0u) /* 写地址 */
    {
        Si2c_StopConfig(cfg);
        return 2u;
    }
    if (Si2c_WriteByteConfig(cfg, reg) != 0u) /* 写寄存器号 */
    {
        Si2c_StopConfig(cfg);
        return 3u;
    }

    /* 重复起始, 这次地址最低位 = 1 (读) */
    Si2c_StartConfig(cfg);
    if (Si2c_WriteByteConfig(cfg, (uint8_t)(address | 0x01u)) != 0u)
    {
        Si2c_StopConfig(cfg);
        return 4u;
    }

    hi = Si2c_ReadByteConfig(cfg, 1u); /* 还有 1 个字节, 回 ACK */
    lo = Si2c_ReadByteConfig(cfg, 0u); /* 最后一个字节, 回 NAK */
    Si2c_StopConfig(cfg);

    *out = (uint16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
    return 0u;
}

uint8_t SoftI2c_WriteReg16Bus(uint8_t bus, uint8_t address, uint8_t reg, uint16_t value)
{
    uint8_t buffer[3];

    buffer[0] = reg;
    buffer[1] = (uint8_t)(value >> 8);
    buffer[2] = (uint8_t)(value & 0xFFu);

    return SoftI2c_WriteBytesBus(bus, address, buffer, 3u);
}

uint8_t SoftI2c_LinesBus(uint8_t bus)
{
    const Si2c_Config *cfg = Bus_Get(bus);
    uint8_t value = 0u;

    if (GPIO_ReadInputDataBit(cfg->port, Pin_Mask(cfg->scl_pin)) != Bit_RESET)
    {
        value |= 0x01u;
    }
    if (GPIO_ReadInputDataBit(cfg->port, Pin_Mask(cfg->sda_pin)) != Bit_RESET)
    {
        value |= 0x02u;
    }
    return value;
}
