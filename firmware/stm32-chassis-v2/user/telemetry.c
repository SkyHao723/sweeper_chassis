#include "stm32f10x.h"
#include "board.h"
#include "telemetry.h"

/**
  ******************************************************************************
  * @file    telemetry.c
  * @brief   上行遥测帧组帧与发送 (32 字节, 20Hz)
  ******************************************************************************
  */

static uint16_t s_sent;

/* 最近一次发出的帧留一份在 RAM 里。
   用途: 板子没插 USB(没有串口)时, 可以用调试器直接 dump 这段内存核对传感器数据,
   见 tools/v2_monitor.py --ram。volatile 保证编译器不会把它优化掉。 */
static volatile uint8_t s_last_frame[TELEMETRY_FRAME_SIZE];

static void PutU16(uint8_t *frame, uint8_t offset, uint16_t value)
{
    frame[offset] = (uint8_t)(value >> 8);
    frame[offset + 1u] = (uint8_t)(value & 0xFFu);
}

static void PutU32(uint8_t *frame, uint8_t offset, uint32_t value)
{
    frame[offset] = (uint8_t)(value >> 24);
    frame[offset + 1u] = (uint8_t)((value >> 16) & 0xFFu);
    frame[offset + 2u] = (uint8_t)((value >> 8) & 0xFFu);
    frame[offset + 3u] = (uint8_t)(value & 0xFFu);
}

static uint8_t Xor(const uint8_t *data, uint8_t length)
{
    uint8_t value = 0;
    uint8_t index;

    for (index = 0; index < length; index++)
    {
        value ^= data[index];
    }
    return value;
}

void Telemetry_Build(const Telemetry_Data *data, uint8_t *frame)
{
    uint8_t flags;
    uint8_t index;

    if ((data == 0) || (frame == 0))
    {
        return;
    }

    for (index = 0; index < TELEMETRY_FRAME_SIZE; index++)
    {
        frame[index] = 0;
    }

    flags = 0;
    if (data->imu_ok != 0u)
    {
        flags |= TELEMETRY_FLAG_IMU_OK;
    }
    if (data->aht_ok != 0u)
    {
        flags |= TELEMETRY_FLAG_AHT_OK;
    }
    flags |= (uint8_t)((data->mode << TELEMETRY_MODE_SHIFT) & TELEMETRY_MODE_MASK);

    frame[0] = TELEMETRY_HEAD;
    frame[1] = flags;
    frame[2] = data->mode;
    PutU16(frame, 3, (uint16_t)data->vx_mm_s);
    PutU16(frame, 5, (uint16_t)data->wz_mrad_s);
    PutU16(frame, 7, (uint16_t)data->acc_mg[0]);
    PutU16(frame, 9, (uint16_t)data->acc_mg[1]);
    PutU16(frame, 11, (uint16_t)data->acc_mg[2]);
    PutU16(frame, 13, (uint16_t)data->gyro_0d1dps[0]);
    PutU16(frame, 15, (uint16_t)data->gyro_0d1dps[1]);
    PutU16(frame, 17, (uint16_t)data->gyro_0d1dps[2]);
    PutU16(frame, 19, (uint16_t)data->imu_temp_c100);
    PutU16(frame, 21, data->rh_100);
    PutU16(frame, 23, (uint16_t)data->aht_temp_c100);
    PutU16(frame, 25, data->tick_ms);
    frame[27] = data->rx_count;
    frame[28] = data->rj_count;
    frame[29] = TELEMETRY_VERSION;
    frame[30] = Xor(frame, 30u);
    frame[31] = TELEMETRY_TAIL;
}

uint8_t Telemetry_Send(const Telemetry_Data *data)
{
    uint8_t frame[TELEMETRY_FRAME_SIZE];
    uint8_t index;

    Telemetry_Build(data, frame);
    for (index = 0; index < TELEMETRY_FRAME_SIZE; index++)
    {
        s_last_frame[index] = frame[index];
    }
    Board_UartSendBytes(frame, (uint16_t)TELEMETRY_FRAME_SIZE);
    s_sent = (uint16_t)(s_sent + 1u);

    return frame[30];
}

const volatile uint8_t *Telemetry_LastFrame(void)
{
    return s_last_frame;
}

uint16_t Telemetry_SentCount(void)
{
    return s_sent;
}

/* ============================ 电机状态帧 (0x7C) ============================ */

static volatile uint8_t s_last_motor_frame[TELEMETRY_MOTOR_SIZE];

static void PutI16(uint8_t *frame, uint8_t offset, int16_t value)
{
    PutU16(frame, offset, (uint16_t)value);
}

static int16_t Scale100(float value)
{
    float scaled = value * 100.0f;

    if (scaled > 32767.0f)
    {
        scaled = 32767.0f;
    }
    if (scaled < -32768.0f)
    {
        scaled = -32768.0f;
    }
    return (int16_t)scaled;
}

void Telemetry_BuildMotor(const Telemetry_MotorData *data, uint8_t *frame)
{
    uint8_t flags = 0;
    uint8_t index;

    if ((data == 0) || (frame == 0))
    {
        return;
    }

    for (index = 0; index < TELEMETRY_MOTOR_SIZE; index++)
    {
        frame[index] = 0;
    }

    if (data->l_online != 0u)
    {
        flags |= TELEMETRY_MOTOR_FLAG_L_ONLINE;
    }
    if (data->r_online != 0u)
    {
        flags |= TELEMETRY_MOTOR_FLAG_R_ONLINE;
    }
    if (data->l_enabled != 0u)
    {
        flags |= TELEMETRY_MOTOR_FLAG_L_ENABLE;
    }
    if (data->r_enabled != 0u)
    {
        flags |= TELEMETRY_MOTOR_FLAG_R_ENABLE;
    }
    if (data->can_ok == 0u)
    {
        flags |= TELEMETRY_MOTOR_FLAG_CAN_FAIL;
    }
    if (data->push_mode != 0u)
    {
        flags |= TELEMETRY_MOTOR_FLAG_PUSH;
    }

    frame[0] = TELEMETRY_MOTOR_HEAD;
    frame[1] = flags;
    PutI16(frame, 2, Scale100(data->target_omega[0]));
    PutI16(frame, 4, Scale100(data->target_omega[1]));
    PutI16(frame, 6, Scale100(data->actual_omega[0]));
    PutI16(frame, 8, Scale100(data->actual_omega[1]));
    PutI16(frame, 10, Scale100(data->torque_nm[0]));
    PutI16(frame, 12, Scale100(data->torque_nm[1]));
    frame[14] = data->err[0];
    frame[15] = data->err[1];
    frame[16] = data->mos_temp[0];
    frame[17] = data->mos_temp[1];
    frame[18] = data->coil_temp[0];
    frame[19] = data->coil_temp[1];
    frame[20] = data->tx_fail;
    frame[21] = data->fb_count;
    frame[22] = Xor(frame, 22u);
    frame[23] = TELEMETRY_MOTOR_TAIL;
}

uint8_t Telemetry_SendMotor(const Telemetry_MotorData *data)
{
    uint8_t frame[TELEMETRY_MOTOR_SIZE];
    uint8_t index;

    Telemetry_BuildMotor(data, frame);
    for (index = 0; index < TELEMETRY_MOTOR_SIZE; index++)
    {
        s_last_motor_frame[index] = frame[index];
    }
    Board_UartSendBytes(frame, (uint16_t)TELEMETRY_MOTOR_SIZE);

    return frame[22];
}

const volatile uint8_t *Telemetry_LastMotorFrame(void)
{
    return s_last_motor_frame;
}

/* ============================ 电池帧 (0x74) ============================ */

static volatile uint8_t s_last_battery_frame[TELEMETRY_BATTERY_SIZE];

void Telemetry_BuildBattery(const Telemetry_BatteryData *data, uint8_t *frame)
{
    uint8_t index;
    uint8_t online;

    if ((data == 0) || (frame == 0))
    {
        return;
    }

    for (index = 0; index < TELEMETRY_BATTERY_SIZE; index++)
    {
        frame[index] = 0;
    }

    online = (data->online != 0u) ? 1u : 0u;
    frame[0] = TELEMETRY_BATTERY_HEAD;
    frame[1] = (online != 0u) ? TELEMETRY_BATTERY_FLAG_VALID : 0u;
    if (online != 0u)
    {
        PutU16(frame, 2, data->voltage_mv);
        PutU32(frame, 4, (uint32_t)data->current_ma);
        PutU32(frame, 8, data->capacity_mah);
        frame[12] = data->percent;
    }
    frame[13] = 0;
    frame[14] = Xor(frame, 14u);
    frame[15] = TELEMETRY_BATTERY_TAIL;
}

uint8_t Telemetry_SendBattery(const Telemetry_BatteryData *data)
{
    uint8_t frame[TELEMETRY_BATTERY_SIZE];
    uint8_t index;

    Telemetry_BuildBattery(data, frame);
    for (index = 0; index < TELEMETRY_BATTERY_SIZE; index++)
    {
        s_last_battery_frame[index] = frame[index];
    }
    Board_UartSendBytes(frame, (uint16_t)TELEMETRY_BATTERY_SIZE);

    return frame[14];
}

const volatile uint8_t *Telemetry_LastBatteryFrame(void)
{
    return s_last_battery_frame;
}
