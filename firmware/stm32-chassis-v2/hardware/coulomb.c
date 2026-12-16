#include "coulomb.h"
#include "board.h"

/**
  ******************************************************************************
  * @file    coulomb.c
  * @brief   库仑计: USART2 (PA3 = RX) 125000 8N1, 中断收字节 + IDLE 分帧
  *
  * 为什么用 IDLE 分帧:
  *   协议 10 字节没有帧头, 只靠 checksum 在字节流里滑窗找帧会被随机数据
  *   骗过 (约 1/256), 所以按例程做法: 帧与帧之间线路空闲 (IDLE) 时
  *   把收到的 10 字节当作一帧。中断里只做搬运, 校验和解码放主循环。
  *
  * 引脚: PA3 = USART2_RX (默认映射, 不需要 remap)。
  *       注意 USART2_TX 是 PA2, 该脚保留为安全低电平, 所以这里只开 RX,
  *       绝不配置 PA2 或打开 USART2 发送。
  * 时钟: USART2 在 APB1 = 36MHz, 36e6/(16*125000) = 18 整除, 波特率误差 0。
  ******************************************************************************
  */

/* ------------------------------ 中断侧 ------------------------------ */
static volatile uint8_t s_rx_buf[COULOMB_FRAME_LEN]; /* 正在攒的一帧 */
static volatile uint8_t s_rx_len;
static volatile uint8_t s_rx_overflow; /* 本帧内超过 10 字节, 该帧作废 */

static volatile uint8_t s_irq_frame[COULOMB_FRAME_LEN]; /* 攒好待主循环取 */
static volatile uint8_t s_irq_ready;

static volatile uint16_t s_irq_overflow;  /* 一帧内超过 10 字节 */
static volatile uint16_t s_irq_bad_len;   /* IDLE 时不是正好 10 字节 */
static volatile uint16_t s_irq_drop;      /* 主循环还没取走, 新帧已来 */

/* IDLE 中断: 一帧结束 */
static void Coulomb_OnIdle(void)
{
    uint8_t i;

    if ((s_rx_len == COULOMB_FRAME_LEN) && (s_rx_overflow == 0u))
    {
        if (s_irq_ready != 0u)
        {
            s_irq_drop++;
        }
        else
        {
            for (i = 0u; i < COULOMB_FRAME_LEN; i++)
            {
                s_irq_frame[i] = s_rx_buf[i];
            }
            s_irq_ready = 1u;
        }
    }
    else if (s_rx_len != 0u)
    {
        s_irq_bad_len++;
    }
    s_rx_len = 0u;
    s_rx_overflow = 0u;
}

/* USART2 接收中断 (startup 里的弱定义被这里覆盖) */
void USART2_IRQHandler(void)
{
    /* 先一次读出 SR: RXNE 和 IDLE 可能同时置位, 后续读 DR 会把两个都清掉 */
    uint16_t sr = USART2->SR;

    if ((sr & USART_SR_RXNE) != 0u)
    {
        uint8_t value = (uint8_t)USART2->DR;

        if (s_rx_len < COULOMB_FRAME_LEN)
        {
            s_rx_buf[s_rx_len] = value;
            s_rx_len++;
        }
        else
        {
            s_rx_overflow = 1u;
            s_irq_overflow++;
        }
    }

    /* 空闲中断: F1 上清 IDLE 要"先读 SR 再读 DR" */
    if ((sr & USART_SR_IDLE) != 0u)
    {
        (void)USART2->SR;
        (void)USART2->DR;
        Coulomb_OnIdle();
    }

    /* 溢出错误: 读一次 DR 清 ORE */
    if ((sr & USART_SR_ORE) != 0u)
    {
        if ((sr & USART_SR_RXNE) == 0u)
        {
            (void)USART2->SR;
            (void)USART2->DR;
        }
        s_irq_overflow++;
    }
}

/* ------------------------------ 主循环侧 ------------------------------ */
#define COULOMB_CYCLES_PER_MS 72000u /* 72MHz DWT */

static Coulomb_Data s_data;
static uint32_t s_last_cycles;

static uint16_t s_frames;
static uint16_t s_bad;
static uint16_t s_irq_overflow_seen;
static uint16_t s_irq_bad_len_seen;
static uint16_t s_irq_drop_seen;

static uint8_t Coulomb_Checksum(const uint8_t *frame)
{
    uint8_t sum = 0u;
    uint8_t i;

    for (i = 0u; i < (COULOMB_FRAME_LEN - 1u); i++)
    {
        sum = (uint8_t)(sum + frame[i]);
    }
    return sum;
}

static void Coulomb_Accept(const uint8_t *frame)
{
    s_data.voltage = (uint16_t)(((uint16_t)frame[0] << 8) | (uint16_t)frame[1]);
    s_data.current = ((uint32_t)frame[2] << 16) | ((uint32_t)frame[3] << 8) |
                     (uint32_t)frame[4];
    s_data.capacity = ((uint32_t)frame[5] << 16) | ((uint32_t)frame[6] << 8) |
                      (uint32_t)frame[7];
    s_data.percentage = frame[8];
    s_data.valid = 1u;
    s_last_cycles = BOARD_DWT_CYCCNT;
    s_frames++;
}

void Coulomb_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    s_rx_len = 0u;
    s_rx_overflow = 0u;
    s_irq_ready = 0u;
    s_irq_overflow = 0u;
    s_irq_bad_len = 0u;
    s_irq_drop = 0u;
    s_data.voltage = 0u;
    s_data.current = 0u;
    s_data.capacity = 0u;
    s_data.percentage = 0u;
    s_data.valid = 0u;
    s_last_cycles = 0u;
    s_frames = 0u;
    s_bad = 0u;
    s_irq_overflow_seen = 0u;
    s_irq_bad_len_seen = 0u;
    s_irq_drop_seen = 0u;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* 清掉可能残留的 IDLE/RXNE/ORE, 避免一使能中断就进一次 */
    (void)USART2->SR;
    (void)USART2->DR;

    /* PA3 = USART2_RX, 上拉输入 (没接线/掉线时保持高电平) */
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* 只开接收: PA2 保留为安全低电平, 不配成 USART2_TX */
    usart.USART_BaudRate = COULOMB_BAUD_RATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx;
    USART_Init(USART2, &usart);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART2, USART_IT_IDLE, ENABLE);

    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 2;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART2, ENABLE);
}

void Coulomb_Poll(void)
{
    uint8_t frame[COULOMB_FRAME_LEN];
    uint8_t have_frame = 0u;
    uint8_t i;

    /* 取走中断攒好的整帧 (只关很短一下, 保证拷完再清标志) */
    __disable_irq();
    if (s_irq_ready != 0u)
    {
        for (i = 0u; i < COULOMB_FRAME_LEN; i++)
        {
            frame[i] = s_irq_frame[i];
        }
        s_irq_ready = 0u;
        have_frame = 1u;
    }
    __enable_irq();

    if (have_frame != 0u)
    {
        if (Coulomb_Checksum(frame) == frame[COULOMB_FRAME_LEN - 1u])
        {
            Coulomb_Accept(frame);
        }
        else
        {
            s_bad++;
        }
    }

    /* 把中断侧诊断计数同步过来 */
    __disable_irq();
    s_irq_overflow_seen = (uint16_t)(s_irq_overflow_seen + s_irq_overflow);
    s_irq_overflow = 0u;
    s_irq_bad_len_seen = (uint16_t)(s_irq_bad_len_seen + s_irq_bad_len);
    s_irq_bad_len = 0u;
    s_irq_drop_seen = (uint16_t)(s_irq_drop_seen + s_irq_drop);
    s_irq_drop = 0u;
    __enable_irq();

    /* 超时没帧 = 掉线, 保留最后一次数据但 valid 清 0 */
    if (s_data.valid != 0u)
    {
        uint32_t age_ms = (BOARD_DWT_CYCCNT - s_last_cycles) / COULOMB_CYCLES_PER_MS;
        if (age_ms > COULOMB_TIMEOUT_MS)
        {
            s_data.valid = 0u;
        }
    }
}

const Coulomb_Data *Coulomb_Get(void)
{
    return &s_data;
}

uint8_t Coulomb_Online(void)
{
    return s_data.valid;
}

uint16_t Coulomb_FrameCount(void)
{
    return s_frames;
}

uint16_t Coulomb_BadCount(void)
{
    return (uint16_t)(s_bad + s_irq_bad_len_seen);
}

uint16_t Coulomb_DropCount(void)
{
    return (uint16_t)(s_irq_overflow_seen + s_irq_drop_seen);
}
