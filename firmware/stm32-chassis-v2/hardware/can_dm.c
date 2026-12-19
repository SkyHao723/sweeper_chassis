#include "stm32f10x.h"
#include "board.h"
#include "can_dm.h"
#include "Delay.h"

/**
  ******************************************************************************
  * @file    can_dm.c
  * @brief   达妙 DM 电机 CAN 驱动: 初始化 / 收发 / 反馈解码 / 在线判定
  *
  * 从旧底盘固件 (firmware/stm32-chassis/user/main.c) 原样搬过来的逻辑:
  *   CAN1_Init / CAN1_SendFrame / DM_SendSpecial / DM_SendSpeed
  *   DM_ParamWrite / DM_DecodeFeedback / CAN1_Poll
  * 只把"状态变量 + 时间基准"改成显式传参/结构体, 便于 v2 里复用。
  ******************************************************************************
  */

/* 索引 0 = 左, 1 = 右 */
static const uint8_t s_can_id[CAN_DM_MOTOR_COUNT] = {CAN_DM_LEFT_CAN_ID, CAN_DM_RIGHT_CAN_ID};
static const uint8_t s_mst_id[CAN_DM_MOTOR_COUNT] = {CAN_DM_LEFT_MST_ID, CAN_DM_RIGHT_MST_ID};

static CanDm_State s_state[CAN_DM_MOTOR_COUNT];
static uint8_t     s_fb_seen[CAN_DM_MOTOR_COUNT];
static uint32_t    s_last_fb_ms[CAN_DM_MOTOR_COUNT];
static uint8_t     s_online[CAN_DM_MOTOR_COUNT];
static uint8_t     s_can_init_ok;
static uint8_t     s_tx_fail;
static uint8_t     s_fb_count;

/* ------------------------------ 底层收发 ------------------------------ */

static void Can_TxFail(void)
{
    if (s_tx_fail != 0xFFu)
    {
        s_tx_fail++;
    }
}

/* 发一帧标准帧。发送是阻塞的, 但有上限:
 * 1 Mbps 下一帧约 110 us; 即使对端不在线 (NART) 也会很快失败。
 * 8000 次轮询是"远大于正常耗时、又不会让主循环卡死"的折中。 */
static void Can_SendFrame(uint16_t id, const uint8_t *data, uint8_t dlc)
{
    CanTxMsg tx;
    uint8_t mailbox;
    uint8_t status;
    uint16_t timeout;
    uint8_t i;

    tx.StdId = id;
    tx.ExtId = 0;
    tx.IDE = CAN_Id_Standard;           /* 达妙是标准帧, 不是扩展帧 */
    tx.RTR = CAN_RTR_Data;
    tx.DLC = dlc;
    for (i = 0; i < 8u; i++)
    {
        tx.Data[i] = (i < dlc) ? data[i] : 0u;
    }

    mailbox = CAN_Transmit(CAN1, &tx);
    if (mailbox == CAN_TxStatus_NoMailBox)
    {
        Can_TxFail();
        return;
    }

    timeout = 8000u;
    do
    {
        status = CAN_TransmitStatus(CAN1, mailbox);
    } while ((status == CAN_TxStatus_Pending) && (--timeout != 0u));

    if (status != CAN_TxStatus_Ok)
    {
        Can_TxFail();
    }
}

static void Dm_SendSpecial(uint8_t index, uint8_t cmd)
{
    uint8_t d[8];
    uint8_t i;

    for (i = 0; i < 7u; i++)
    {
        d[i] = 0xFFu;
    }
    d[7] = cmd;
    Can_SendFrame((uint16_t)(0x200u + s_can_id[index]), d, 8u);
}

static float UintToFloat(uint32_t x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    return ((float)x * span / (float)((1UL << bits) - 1UL)) + x_min;
}

static uint16_t FloatToUint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;

    if (x < x_min)
    {
        x = x_min;
    }
    else if (x > x_max)
    {
        x = x_max;
    }
    return (uint16_t)((x - offset) * (float)((1UL << bits) - 1UL) / span);
}

static void Dm_DecodeFeedback(uint8_t index, const CanRxMsg *rx)
{
    uint32_t pos_i;
    uint32_t vel_i;
    uint32_t tq_i;

    if (rx->DLC < 8u)
    {
        return;                         /* 长度不对, 宁可丢帧也不猜 */
    }

    s_state[index].err = (uint8_t)((rx->Data[0] >> 4) & 0x0Fu);

    pos_i = ((uint32_t)rx->Data[1] << 8) | (uint32_t)rx->Data[2];
    vel_i = ((uint32_t)rx->Data[3] << 4) | ((uint32_t)rx->Data[4] >> 4);
    tq_i = (((uint32_t)rx->Data[4] & 0x0Fu) << 8) | (uint32_t)rx->Data[5];

    s_state[index].pos_rad = UintToFloat(pos_i, -CAN_DM_PMAX, CAN_DM_PMAX, 16u);
    s_state[index].vel_rad_s = UintToFloat(vel_i, -CAN_DM_VMAX, CAN_DM_VMAX, 12u);
    s_state[index].tq_nm = UintToFloat(tq_i, -CAN_DM_TMAX, CAN_DM_TMAX, 12u);

    s_state[index].mos_temp = rx->Data[6];
    s_state[index].coil_temp = rx->Data[7];

    /* 时间戳由 CanDm_Poll 在调用前写入, 这里只置"见过反馈"标志 */
    s_fb_seen[index] = 1u;
    if (s_fb_count != 0xFFu)
    {
        s_fb_count++;
    }
}

/* ------------------------------ 对外接口 ------------------------------ */

uint8_t CanDm_Init(void)
{
    GPIO_InitTypeDef gpio;
    CAN_InitTypeDef can;
    CAN_FilterInitTypeDef filter;

    RCC_APB2PeriphClockCmd(BOARD_CAN1_CLK | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

    /* 新板 CAN1 重映射到 PB9=TX / PB8=RX (旧板是 PA12/PA11) */
    GPIO_PinRemapConfig(GPIO_Remap1_CAN1, ENABLE);
    /* 重映射只允许关 JTAG、保留 SWD；同时确保 PA15 仍可作为按键输入 */
    Board_SwdOnly();

    gpio.GPIO_Pin = BOARD_CAN1_TX_PIN;          /* PB9 = CAN1_TX */
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BOARD_CAN1_PORT, &gpio);

    gpio.GPIO_Pin = BOARD_CAN1_RX_PIN;          /* PB8 = CAN1_RX */
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(BOARD_CAN1_PORT, &gpio);

    CAN_DeInit(CAN1);
    CAN_StructInit(&can);
    can.CAN_TTCM = DISABLE;
    can.CAN_ABOM = ENABLE;                      /* 总线关闭后自动恢复 */
    can.CAN_AWUM = ENABLE;
    /* ★ NART = ENABLE (不自动重传):
       某台电机掉线/没上电时, 发往它的帧永远等不到 ACK。自动重传会把
       3 个发送邮箱全占满, 结果另一台还在线的电机也收不到命令。
       关掉自动重传, 一帧发一次, 失败就计数, 控制循环不会被拖住。 */
    can.CAN_NART = ENABLE;
    can.CAN_RFLM = DISABLE;                     /* FIFO 覆盖旧帧, 永远读最新 */
    can.CAN_TXFP = DISABLE;
    can.CAN_Mode = CAN_Mode_Normal;
    can.CAN_SJW = CAN_SJW_1tq;
    can.CAN_BS1 = CAN_BS1_6tq;                  /* 36MHz/4=9MHz, 9/(1+6+2)=1Mbps */
    can.CAN_BS2 = CAN_BS2_2tq;                  /* 采样点 77.8% */
    can.CAN_Prescaler = 4;
    if (CAN_Init(CAN1, &can) != CAN_InitStatus_Success)
    {
        s_can_init_ok = 0u;
        return 0u;                              /* 有界失败: 不重试, 不卡启动 */
    }

    /* 接收全通, 软件里只认 0x11/0x12。总线上只有两台电机, 没必要为两个
       ID 配硬件过滤; 全通还能顺带看到参数回帧, 便于排查。 */
    filter.CAN_FilterNumber = 0;
    filter.CAN_FilterMode = CAN_FilterMode_IdMask;
    filter.CAN_FilterScale = CAN_FilterScale_32bit;
    filter.CAN_FilterIdHigh = 0;
    filter.CAN_FilterIdLow = 0;
    filter.CAN_FilterMaskIdHigh = 0;
    filter.CAN_FilterMaskIdLow = 0;
    filter.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;
    filter.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&filter);

    s_can_init_ok = 1u;
    return 1u;
}

void CanDm_SendSpeed(uint8_t index, float rad_s)
{
    union
    {
        float   f;
        uint8_t b[4];
    } u;
    uint8_t d[4];

    if (index >= CAN_DM_MOTOR_COUNT)
    {
        return;
    }

    u.f = rad_s;                                /* 速度模式: float32 小端 rad/s */
    d[0] = u.b[0];
    d[1] = u.b[1];
    d[2] = u.b[2];
    d[3] = u.b[3];
    Can_SendFrame((uint16_t)(0x200u + s_can_id[index]), d, 4u);
}

void CanDm_SendMit(uint8_t index, float p_rad, float v_rad_s,
                   float kp, float kd, float t_ff_nm)
{
    uint16_t pos_i;
    uint16_t vel_i;
    uint16_t kp_i;
    uint16_t kd_i;
    uint16_t tq_i;
    uint8_t d[8];

    if (index >= CAN_DM_MOTOR_COUNT)
    {
        return;
    }

    pos_i = FloatToUint(p_rad, -CAN_DM_PMAX, CAN_DM_PMAX, 16u);
    vel_i = FloatToUint(v_rad_s, -CAN_DM_VMAX, CAN_DM_VMAX, 12u);
    kp_i = FloatToUint(kp, 0.0f, CAN_DM_KP_MAX, 12u);
    kd_i = FloatToUint(kd, 0.0f, CAN_DM_KD_MAX, 12u);
    tq_i = FloatToUint(t_ff_nm, -CAN_DM_TMAX, CAN_DM_TMAX, 12u);

    d[0] = (uint8_t)(pos_i >> 8);
    d[1] = (uint8_t)(pos_i & 0xFFu);
    d[2] = (uint8_t)(vel_i >> 4);
    d[3] = (uint8_t)(((vel_i & 0x0Fu) << 4) | (kp_i >> 8));
    d[4] = (uint8_t)(kp_i & 0xFFu);
    d[5] = (uint8_t)(kd_i >> 4);
    d[6] = (uint8_t)(((kd_i & 0x0Fu) << 4) | (tq_i >> 8));
    d[7] = (uint8_t)(tq_i & 0xFFu);

    /* MIT 模式的帧 ID 是电机 CAN ID 本身, 不是 0x200+ID */
    Can_SendFrame(s_can_id[index], d, 8u);
}

void CanDm_SendMitZero(uint8_t index)
{
    CanDm_SendMit(index, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

void CanDm_SendEnable(uint8_t index)
{
    if (index < CAN_DM_MOTOR_COUNT)
    {
        Dm_SendSpecial(index, CAN_DM_CMD_ENABLE);
    }
}

void CanDm_SendDisable(uint8_t index)
{
    if (index < CAN_DM_MOTOR_COUNT)
    {
        Dm_SendSpecial(index, CAN_DM_CMD_DISABLE);
    }
}

void CanDm_SendClearErr(uint8_t index)
{
    if (index < CAN_DM_MOTOR_COUNT)
    {
        Dm_SendSpecial(index, CAN_DM_CMD_CLEAR_ERR);
    }
}

void CanDm_ParamWrite(uint8_t index, uint8_t rid, uint32_t value)
{
    uint8_t d[8];
    uint16_t can_id;

    if (index >= CAN_DM_MOTOR_COUNT)
    {
        return;
    }
    can_id = s_can_id[index];

    d[0] = (uint8_t)(can_id & 0xFFu);
    d[1] = (uint8_t)(can_id >> 8);
    d[2] = 0x55u;                               /* 写参数命令 */
    d[3] = rid;
    d[4] = (uint8_t)(value & 0xFFu);
    d[5] = (uint8_t)((value >> 8) & 0xFFu);
    d[6] = (uint8_t)((value >> 16) & 0xFFu);
    d[7] = (uint8_t)((value >> 24) & 0xFFu);
    Can_SendFrame(CAN_DM_PARAM_ID, d, 8u);
}

void CanDm_Poll(uint32_t now_ms)
{
    CanRxMsg rx;
    uint32_t id;
    uint8_t index;

    while (CAN_MessagePending(CAN1, CAN_FIFO0) != 0u)
    {
        CAN_Receive(CAN1, CAN_FIFO0, &rx);
        id = (rx.IDE == CAN_Id_Extended) ? (uint32_t)rx.ExtId : (uint32_t)rx.StdId;

        if (rx.IDE != CAN_Id_Standard)
        {
            continue;                           /* 只认标准帧 */
        }

        for (index = 0; index < CAN_DM_MOTOR_COUNT; index++)
        {
            if (id == (uint32_t)s_mst_id[index])
            {
                Dm_DecodeFeedback(index, &rx);
                s_last_fb_ms[index] = now_ms;
                break;
            }
        }
        /* 其它 ID (例如 0x7FF/参数回帧) 这里不用, 直接忽略 */
    }

    /* 在线判定: 反馈超过 CAN_DM_FB_TIMEOUT_MS 没来就判离线 */
    for (index = 0; index < CAN_DM_MOTOR_COUNT; index++)
    {
        if (s_fb_seen[index] == 0u)
        {
            s_online[index] = 0u;
        }
        else if ((uint32_t)(now_ms - s_last_fb_ms[index]) > CAN_DM_FB_TIMEOUT_MS)
        {
            s_online[index] = 0u;
        }
        else
        {
            s_online[index] = 1u;
        }
    }
}

void CanDm_Startup(void)
{
    uint8_t index;
    uint8_t attempt;

    /* 写控制模式 = 速度模式 + CAN 通讯超时 = 200ms (掉电不保存, 每次上电都要写)。
       TIMEOUT 单位 50us, 200ms = 4000。控制帧 20ms 一帧, 200ms 允许连续丢约 10 帧,
       给软件 I2C 刷 OLED 留出余量; 超过后驱动器自动退出使能并置 ERR=0x0D。 */
    for (attempt = 0; attempt < 3u; attempt++)
    {
        for (index = 0; index < CAN_DM_MOTOR_COUNT; index++)
        {
            CanDm_ParamWrite(index, CAN_DM_RID_CTRL_MODE, CAN_DM_MODE_VELOCITY);
            Delay_ms(2);
            CanDm_ParamWrite(index, CAN_DM_RID_TIMEOUT, CAN_DM_TIMEOUT_COUNTS);
            Delay_ms(2);
        }
        Delay_ms(30);
    }

    /* 驱动器之前因 CAN 超时进入通讯丢失保护(ERR=0x0D)时, 必须先清除该错误
       才能重新使能; 过温/过流等其它故障不在这里自动清, 避免掩盖硬件问题。 */
    for (index = 0; index < CAN_DM_MOTOR_COUNT; index++)
    {
        if (s_state[index].err == CAN_DM_ERR_COMM_LOSS)
        {
            CanDm_SendClearErr(index);
        }
    }
    Delay_ms(10);

    /* 先发两帧 0 速度再使能: 避免复位/重新使能那一刻带旧速度冲出去 */
    for (index = 0; index < CAN_DM_MOTOR_COUNT; index++)
    {
        CanDm_SendSpeed(index, 0.0f);
    }
    Delay_ms(5);

    for (attempt = 0; attempt < 3u; attempt++)
    {
        for (index = 0; index < CAN_DM_MOTOR_COUNT; index++)
        {
            CanDm_SendEnable(index);
        }
        Delay_ms(30);
    }
}

const CanDm_State *CanDm_GetState(uint8_t index)
{
    if (index >= CAN_DM_MOTOR_COUNT)
    {
        index = 0u;
    }
    return &s_state[index];
}

uint8_t CanDm_Online(uint8_t index)
{
    return (index < CAN_DM_MOTOR_COUNT) ? s_online[index] : 0u;
}

uint8_t CanDm_Enabled(uint8_t index)
{
    if (index >= CAN_DM_MOTOR_COUNT)
    {
        return 0u;
    }
    return (s_state[index].err == CAN_DM_ERR_ENABLED) ? 1u : 0u;
}

uint32_t CanDm_FbAgeMs(uint8_t index, uint32_t now_ms)
{
    if ((index >= CAN_DM_MOTOR_COUNT) || (s_fb_seen[index] == 0u))
    {
        return 0xFFFFFFFFu;
    }
    return (uint32_t)(now_ms - s_last_fb_ms[index]);
}

uint8_t CanDm_InitOk(void)
{
    return s_can_init_ok;
}

uint8_t CanDm_TxFailCount(void)
{
    return s_tx_fail;
}

uint8_t CanDm_FbCount(void)
{
    return s_fb_count;
}
