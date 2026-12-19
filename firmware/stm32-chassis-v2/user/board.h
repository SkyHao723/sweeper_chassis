#ifndef __BOARD_H
#define __BOARD_H

/**
  ******************************************************************************
  * @file    board.h
  * @brief   底盘主控 V2 板级定义 (STM32F105RBT6 新板)
  *
  * 新板引脚分配 (2026-12-19)
  * ---------------------------------------------------------------------------
  * 功能            引脚        说明
  * 晶振            PD0/PD1     假定 8MHz HSE，SystemInit() PLL 到 72MHz
  * SWD 调试        PA13/PA14   SWDIO/SWCLK，不能占用
  * 调试串口        PA9/PA10    USART1_TX/RX -> CH343P -> USB
  * USB 主机        PA11/PA12   USB_DM/DP (OTG FS)，PA8=USB_EN 接手柄接收器
  * CAN1            PB9/PB8     CAN1_TX/RX (需 AFIO CAN1 重映射)，控制轮子
 * I2C1            PB6/PB7     SCL/SDA，ICM-42670-P + AHT20 (硬件 I2C1)
 * 屏幕 (I2C2)     PB10/PB11   SCL/SDA，外接可选 0.96 寸 OLED (硬件 I2C2，上电检测)
  * UART5/RS485     PC12/PD2    UART5_TX/RX，PB3=RS485_EN
  * RGB 灯          PB5         XL-5050 (WS2812 单线协议)
  * 按键            PA15        上拉输入，按下为低 (复用 JTDI，需关 JTAG)
  * ---------------------------------------------------------------------------
  * 外接排针（本工程只配置板载必需引脚，外接功能按需再加）:
  *   USART2 PA2/PA3 (现有库仑计只用 PA3 RX)
  *   UART4 PC10/PC11, CAN2 PB12/PB13, SPI1 PA4~PA7
  * 未用: PA0 PA1 PB0 PB1 PB2 PB4 PB14 PB15 PC13~PC15
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ------------------------------ 引脚 ------------------------------ */
/* RGB 灯 (WS2812 单线, 5V 供电, 3.3V 电平需确认灯珠 VIH) 的引脚
   定义在 ws2812.h 里, 因为时序代码要直接操作 BSRR/BRR */

/* 按键 SW1 */
#define BOARD_KEY_PORT GPIOA
#define BOARD_KEY_PIN GPIO_Pin_15
#define BOARD_KEY_CLK RCC_APB2Periph_GPIOA

/* 板载 USB 主机 (OTG FS + 电源使能) */
#define BOARD_USB_PORT GPIOA
#define BOARD_USB_CLK RCC_APB2Periph_GPIOA
#define BOARD_USB_DM_PIN GPIO_Pin_11
#define BOARD_USB_DP_PIN GPIO_Pin_12
#define BOARD_USB_EN_PIN GPIO_Pin_8

/* CAN1: PB9=TX, PB8=RX (GPIO_Remap1_CAN1) */
#define BOARD_CAN1_PORT GPIOB
#define BOARD_CAN1_CLK RCC_APB2Periph_GPIOB
#define BOARD_CAN1_TX_PIN GPIO_Pin_9
#define BOARD_CAN1_RX_PIN GPIO_Pin_8

/* 硬件 I2C1: PB6=SCL, PB7=SDA (IMU + AHT20) */
#define BOARD_I2C1_PORT GPIOB
#define BOARD_I2C1_GPIO_CLK RCC_APB2Periph_GPIOB
#define BOARD_I2C1_CLK RCC_APB1Periph_I2C1
#define BOARD_I2C1_SCL_PIN GPIO_Pin_6
#define BOARD_I2C1_SDA_PIN GPIO_Pin_7

/* 硬件 I2C2 屏幕: PB10=SCL, PB11=SDA (外接可选小屏) */
#define BOARD_I2C2_PORT GPIOB
#define BOARD_I2C2_GPIO_CLK RCC_APB2Periph_GPIOB
#define BOARD_I2C2_CLK RCC_APB1Periph_I2C2
#define BOARD_I2C2_SCL_PIN GPIO_Pin_10
#define BOARD_I2C2_SDA_PIN GPIO_Pin_11

/* 旧软件 I2C 文件的引脚别名 (工程不再用软件 I2C 驱动屏幕) */
#define BOARD_SCREEN_I2C_PORT BOARD_I2C2_PORT
#define BOARD_SCREEN_I2C_CLK BOARD_I2C2_GPIO_CLK
#define BOARD_SCREEN_I2C_SCL_PIN BOARD_I2C2_SCL_PIN
#define BOARD_SCREEN_I2C_SDA_PIN BOARD_I2C2_SDA_PIN

/* RS485/UART5: PC12=TX, PD2=RX, PB3=EN */
#define BOARD_RS485_EN_PORT GPIOB
#define BOARD_RS485_EN_PIN GPIO_Pin_3
#define BOARD_RS485_TX_PORT GPIOC
#define BOARD_RS485_TX_PIN GPIO_Pin_12
#define BOARD_RS485_RX_PORT GPIOD
#define BOARD_RS485_RX_PIN GPIO_Pin_2
#define BOARD_RS485_GPIO_CLK (RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOD)

/* 调试串口 USART1 */
#define BOARD_UART USART1
#define BOARD_UART_CLK RCC_APB2Periph_USART1
#define BOARD_UART_GPIO_CLK RCC_APB2Periph_GPIOA

/* ------------------------------ 接口 ------------------------------ */

/* DWT 周期计数器: 工程里的 core_cm3.h 是精简版, 没有 DWT/CoreDebug 定义,
   这里直接给出寄存器地址 (Cortex-M3 内核自带的调试单元) */
#define BOARD_DEMCR (*(volatile uint32_t *)0xE000EDFCUL)
#define BOARD_DWT_CTRL (*(volatile uint32_t *)0xE0001000UL)
#define BOARD_DWT_CYCCNT (*(volatile uint32_t *)0xE0001004UL)
#define BOARD_DEMCR_TRCENA (1UL << 24)
#define BOARD_DWT_CTRL_CYCCNTENA (1UL << 0)

/* DWT 周期计数器 (WS2812 / I2C 总线恢复用来自旋微秒级延时) */
void Board_DwtInit(void);
void Board_DwtDelayCycles(uint32_t cycles);

/* 关掉 JTAG, 只保留 SWD (PA15/PB3/PB4 才能当普通 IO 用) */
void Board_SwdOnly(void);

/* 未使用的引脚统一配成模拟输入, 降低功耗与干扰 */
void Board_ParkUnusedPins(void);

/* 板载 USB 主机引脚初始化 (PA11/PA12 OTG FS + PA8 电源使能，默认关闭) */
void Board_UsbHostPinsInit(void);

/* 板载 RS485/UART5 引脚初始化 (PC12=TX, PD2=RX, PB3=EN 默认关闭) */
void Board_Rs485PinsInit(void);

/* 调试串口 USART1 115200 8N1 */
void Board_UartInit(uint32_t baudrate);
void Board_UartPutChar(char ch);
void Board_UartSend(const char *text);
/* 发送任意二进制数据 (遥测帧用; 不做任何转义) */
void Board_UartSendBytes(const uint8_t *data, uint16_t length);
void Board_UartSendU32(uint32_t value);
void Board_UartSendHex8(uint8_t value);

/* 非阻塞读一个字节: 1 = 读到 (放进 *out), 0 = 当前没有数据
   字节由 USART1 接收中断搬进 256 字节环形缓冲, 主循环慢慢取不丢数据 */
uint8_t Board_UartReadByte(uint8_t *out);

/* 环形缓冲里还有多少字节没取走 */
uint16_t Board_UartRxPending(void);

/* 累计接收溢出次数（正常应一直为 0） */
uint16_t Board_UartRxOverrun(void);

/* 板载按键: 1 = 按下, 0 = 松开 */
void Board_KeyInit(void);
uint8_t Board_KeyDown(void);

#endif
