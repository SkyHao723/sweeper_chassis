#include "stm32f10x.h"
#include "board.h"
#include "Delay.h"
#include "ws2812.h"
#include "ssd1306.h"
#include "mode.h"
#include "proto.h"
#include "icm42670.h"
#include "aht20.h"
#include "i2c1.h"
#include "telemetry.h"
#include "coulomb.h"
#include "can_dm.h"
#include "motion.h"
#include "usb_gamepad.h"

/**
  ******************************************************************************
  * @file    main.c
  * @brief   底盘主控 V2 (STM32F105RBT6 新板) —— 电机 CAN 控制 + 点灯 + 模式 + IMU + 温湿度 + 库仑计 + 上行遥测
  *
  * 屏幕 8 行:
  *   0~1 模式：主机 HOST    ← 16px 中英混排(汉字字模见 ssd1306.c)
  *   2  MOT LOK E1 RLOK E1  ← 左/右电机: 在线? 已使能?
  *   3  TGT L12.3 R-11.9    ← 目标角速度 rad/s (斜坡后, 含安装方向)
  *   4  ACT L12.1 R-11.8    ← 实际角速度 rad/s
  *   5  ERR 1/1 31/30C      ← 左/右 ERR 码, MOS 温度 ℃
  *   6  IMU 0x67 AHT OK     ← IMU 探测到的地址(0=没找到) / AHT20 状态
  *   7  RX 12 RJ 0 RUN 5    ← 上位机速度帧数 / 被丢帧数 / 运行秒数
  *
  * 三种模式 (见 mode.h):
  *   HOST 上位机控制  灯=蓝   接受上位机速度命令
  *   REMOTE 遥控      灯=绿   具体操控方式待实现
  *   PUSH 推行        灯=橙   减速到 0 后切 MIT 0 扭矩, 人工推车
  *
  * 电机链路 (见 can_dm.h / motion.h):
  *   达妙 DM 轮毂电机 x2, CAN1 1 Mbps (PB9=TX, PB8=RX, CAN1 重映射), 速度模式
  *   左轮 CAN_ID 2 / MST 0x12, 右轮 CAN_ID 1 / MST 0x11
  *   指令源 -> 缓起缓停 -> 差速逆解 -> 0x200+ID 速度帧, 20 ms 一拍
  *
  * 切换方式:
  *   1) 按板载按键 PA15: 按 HOST -> PUSH -> REMOTE -> HOST 循环切换
  *   2) 上位机发功能帧: 7A 02 <mode> 00 00 00 <bcc> 7D
  *      上位机控制 7A 02 00 00 00 00 78 7D
  *      遥控       7A 02 01 00 00 00 79 7D
  *      推行       7A 02 02 00 00 00 7A 7D
 *   3) 上位机心跳: 7F <seq> <bcc> 7D, 500ms 收不到心跳直接停车
  *
  * 上行 (都走 USART1):
  *   0x7E 32 字节遥测: 模式/速度指令/加速度/角速度/IMU 温度/湿度/AHT20 温度/统计 (telemetry.h)
  *   0x7C 24 字节电机: 目标/实际 omega, 扭矩, ERR, MOS/线圈温度, CAN 统计 (telemetry.h)
  *   0x74 16 字节电池: 电压/电流/容量/电量, 来自库仑计, 4Hz (telemetry.h)
  *
  * 传感器:
  *   ICM-42670-P  硬件 I2C1 (PB6=SCL, PB7=SDA, 100kHz)  加速度 ±4g / 陀螺 ±1000dps @200Hz
  *   AHT20        硬件 I2C1 (PB6=SCL, PB7=SDA, 100kHz)  与 IMU 共总线, 500ms 采一次
 *   SSD1306      硬件 I2C2 (PB10=SCL, PB11=SDA) 外接可选小屏
 *
  * 库仑计:
  *   USART2 PA3 RX, 125000 8N1, 10 字节原始帧 (coulomb.h)
  *   新板 PA2 是 USART2_TX 外接排针, 本工程不使用发送
  ******************************************************************************
  */

/* 每种模式的灯色 (R,G,B)。0~255 会再按 WS2812_BRIGHTNESS_PERCENT 缩放 */
static const uint8_t mode_led_color[MODE_COUNT][3] = {
    {0, 0, 255},   /* HOST 蓝 */
    {0, 255, 0},   /* REMOTE 绿 */
    {255, 120, 0}, /* PUSH 橙 */
};

/* 主循环节拍 (ms)。所有周期都用它换算 */
#define TICK_MS 10u

/* 传感器 / 遥测周期 (以 tick 为单位) */
#define IMU_PERIOD_TICKS 5u    /* 50ms -> 20Hz */
#define TELEMETRY_TICKS 5u     /* 50ms -> 20Hz */
#define BATTERY_TICKS 25u      /* 250ms -> 4Hz */
#define AHT_TRIGGER_TICKS 50u  /* 500ms 采一次温湿度 */
#define SCREEN_TICKS 20u       /* 200ms 刷一次屏幕 */
#define MOTION_TICKS 2u        /* 20ms -> 运动控制一拍 (与旧底盘固件一致) */

/* ---------------------------- 字符串拼装 ---------------------------- */

static void Line_AppendText(char *line, uint8_t *pos, const char *text)
{
    while ((*text != '\0') && (*pos < 21u))
    {
        line[*pos] = *text;
        (*pos)++;
        text++;
    }
    line[*pos] = '\0';
}

static void Line_AppendU32(char *line, uint8_t *pos, uint32_t value)
{
    char digits[11];
    uint8_t count = 0;

    if (value == 0u)
    {
        digits[count] = '0';
        count++;
    }
    while ((value > 0u) && (count < 10u))
    {
        digits[count] = (char)('0' + (value % 10u));
        value = value / 10u;
        count++;
    }
    while ((count > 0u) && (*pos < 21u))
    {
        count--;
        line[*pos] = digits[count];
        (*pos)++;
    }
    line[*pos] = '\0';
}

/* 有符号定点数: value=1234, decimals=2 -> "12.34"; value=-5, decimals=2 -> "-0.05" */
static void Line_AppendFixed(char *line, uint8_t *pos, int32_t value, uint8_t decimals)
{
    uint32_t magnitude;
    uint32_t scale = 1u;
    uint32_t int_part;
    uint32_t frac_part;
    uint8_t index;

    if (value < 0)
    {
        if (*pos < 21u)
        {
            line[*pos] = '-';
            (*pos)++;
        }
        magnitude = (uint32_t)(-value);
    }
    else
    {
        magnitude = (uint32_t)value;
    }

    for (index = 0; index < decimals; index++)
    {
        scale *= 10u;
    }

    int_part = magnitude / scale;
    frac_part = magnitude % scale;

    Line_AppendU32(line, pos, int_part);

    if (decimals > 0u)
    {
        if (*pos < 21u)
        {
            line[*pos] = '.';
            (*pos)++;
        }
        while ((decimals > 0u) && (*pos < 21u))
        {
            scale /= 10u;
            line[*pos] = (char)('0' + ((frac_part / scale) % 10u));
            (*pos)++;
            decimals--;
        }
    }
    line[*pos] = '\0';
}

static void Line_AppendHex8(char *line, uint8_t *pos, uint8_t value)
{
    static const char hex_chars[16] = {'0', '1', '2', '3', '4', '5', '6', '7',
                                       '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};

    if (*pos < 20u)
    {
        line[*pos] = '0';
        (*pos)++;
        line[*pos] = 'x';
        (*pos)++;
        line[*pos] = hex_chars[(value >> 4) & 0x0Fu];
        (*pos)++;
        line[*pos] = hex_chars[value & 0x0Fu];
        (*pos)++;
    }
    line[*pos] = '\0';
}

static void Line_Reset(char *line, uint8_t *pos)
{
    *pos = 0;
    line[0] = '\0';
}

/* ---------------------------- 显示 / 灯 ---------------------------- */

/* 把当前模式刷到灯和屏幕上 (模式或统计变化时调用) */
static const char *Mode_ScreenText(uint8_t mode)
{
    switch (mode)
    {
        case MODE_HOST: return "模式：主机 HOST";
        case MODE_REMOTE: return "模式：遥控 REMOTE";
        case MODE_PUSH: return "模式：推行 PUSH";
        default: return "模式：?";
    }
}

static void Show_Mode(uint8_t oled_ok, uint8_t mode)
{
    /* 灯 */
    Ws2812_SetAll(mode_led_color[mode][0], mode_led_color[mode][1],
                  mode_led_color[mode][2]);
    Ws2812_Show();

    if (oled_ok == 0u)
    {
        return;
    }

    /* 第 1 行(第 0~1 页): 模式：主机 HOST */
    Ssd1306_ShowLine16(0u, Mode_ScreenText(mode));
}

/* 第 7 行: 命令统计 + 运行秒数 */
static void Show_Counters(uint8_t oled_ok, uint32_t run_seconds)
{
    char line[22];
    uint8_t pos;

    if (oled_ok == 0u)
    {
        return;
    }

    Line_Reset(line, &pos);
    Line_AppendText(line, &pos, "RX ");
    Line_AppendU32(line, &pos, Proto_HostCmdCount());
    Line_AppendText(line, &pos, " RJ ");
    Line_AppendU32(line, &pos, Proto_HostRejectCount());
    Line_AppendText(line, &pos, " RUN ");
    Line_AppendU32(line, &pos, run_seconds);
    Ssd1306_ShowLine(7, line);
}

/* 第 2..5 行: 电机状态 / 目标 / 实际 / ERR+温度 */
static void Show_Motors(uint8_t oled_ok)
{
    char line[22];
    uint8_t pos;

    if (oled_ok == 0u)
    {
        return;
    }

    /* 第 2 行: MOT LOK E1 ROK E1  (OK=反馈在线, E1=已使能) */
    Line_Reset(line, &pos);
    Line_AppendText(line, &pos, "MOT L");
    Line_AppendText(line, &pos, (CanDm_Online(0u) != 0u) ? "OK" : "--");
    Line_AppendText(line, &pos, (CanDm_Enabled(0u) != 0u) ? " E1" : " E0");
    Line_AppendText(line, &pos, " R");
    Line_AppendText(line, &pos, (CanDm_Online(1u) != 0u) ? "OK" : "--");
    Line_AppendText(line, &pos, (CanDm_Enabled(1u) != 0u) ? " E1" : " E0");
    Ssd1306_ShowLine(2, line);

    /* 第 3 行: TGT L12.3 R-11.9  (目标 rad/s, 一位小数) */
    Line_Reset(line, &pos);
    Line_AppendText(line, &pos, "TGT L");
    Line_AppendFixed(line, &pos, (int32_t)(Motion_TargetOmega(0u) * 10.0f), 1u);
    Line_AppendText(line, &pos, " R");
    Line_AppendFixed(line, &pos, (int32_t)(Motion_TargetOmega(1u) * 10.0f), 1u);
    Ssd1306_ShowLine(3, line);

    /* 第 4 行: ACT L12.1 R-11.8  (实际 rad/s) */
    Line_Reset(line, &pos);
    Line_AppendText(line, &pos, "ACT L");
    Line_AppendFixed(line, &pos, (int32_t)(Motion_ActualOmega(0u) * 10.0f), 1u);
    Line_AppendText(line, &pos, " R");
    Line_AppendFixed(line, &pos, (int32_t)(Motion_ActualOmega(1u) * 10.0f), 1u);
    Ssd1306_ShowLine(4, line);

    /* 第 5 行: ERR 1/1 31/30C  (左/右 ERR 码, MOS 温度) */
    Line_Reset(line, &pos);
    Line_AppendText(line, &pos, "ERR ");
    Line_AppendU32(line, &pos, CanDm_GetState(0u)->err);
    Line_AppendText(line, &pos, "/");
    Line_AppendU32(line, &pos, CanDm_GetState(1u)->err);
    Line_AppendText(line, &pos, " ");
    Line_AppendU32(line, &pos, CanDm_GetState(0u)->mos_temp);
    Line_AppendText(line, &pos, "/");
    Line_AppendU32(line, &pos, CanDm_GetState(1u)->mos_temp);
    Line_AppendText(line, &pos, "C");
    Ssd1306_ShowLine(5, line);
}

/* 第 6 行: 传感器状态 (详细数值看网页/遥测帧) */
static void Show_SensorStatus(uint8_t oled_ok, uint8_t imu_ok, uint8_t aht_ok,
                              int16_t aht_temp_c100)
{
    char line[22];
    uint8_t pos;

    if (oled_ok == 0u)
    {
        return;
    }

    Line_Reset(line, &pos);
    Line_AppendText(line, &pos, "IMU");
    Line_AppendHex8(line, &pos, Icm42670_Address());
    if (imu_ok == 0u)
    {
        Line_AppendText(line, &pos, "(x)");
    }
    Line_AppendText(line, &pos, " AHT ");
    Line_AppendText(line, &pos, (aht_ok != 0u) ? "OK" : "ERR");
    if (aht_ok != 0u)
    {
        Line_AppendText(line, &pos, " T");
        Line_AppendFixed(line, &pos, (int32_t)(aht_temp_c100 / 10), 1u);
    }
    Ssd1306_ShowLine(6, line);
}

static void Show_BoardInfo(uint8_t oled_ok)
{
    Board_UartSend("\r\n\r\n");
    Board_UartSend("======================================\r\n");
    Board_UartSend(" TB01 chassis controller V2\r\n");
    Board_UartSend(" modes: HOST / PUSH / REMOTE\r\n");
    Board_UartSend("======================================\r\n");
    Board_UartSend("SYSCLK = ");
    Board_UartSendU32((uint32_t)(SystemCoreClock / 1000000));
    Board_UartSend(" MHz\r\n");
    Board_UartSend("OLED   = ");
    if (oled_ok != 0u)
    {
        Board_UartSend("OK (SSD1306 @0x3C, hardware I2C2 PB10/PB11)\r\n");
    }
    else
    {
        Board_UartSend("NO ACK (check wiring / pull-up / address)\r\n");
    }
    Board_UartSend("LED    = WS2812 on PB5, brightness ");
    Board_UartSendU32(WS2812_BRIGHTNESS_PERCENT);
    Board_UartSend(" %\r\n");
    Board_UartSend("KEY    = PA15: HOST -> PUSH -> REMOTE -> HOST\r\n");
    Board_UartSend("UART   = speed 7B 11B / mode 7A 02 <mode> / hb 7F 4B\r\n");
    Board_UartSend("WATCHDOG = no heartbeat > 500 ms -> immediate stop\r\n");
    Board_UartSend("UPLINK = tel 32B + motor 24B @20Hz + batt 16B @4Hz\r\n");
    Board_UartSend("CAN    = 1Mbps PB9=TX PB8=RX (remap), DM speed mode\r\n");
    Board_UartSend("MOTOR  = left ID2/MST0x12, right ID1/MST0x11\r\n");
    Board_UartSend("IMU    = ICM-42670-P on hardware I2C1 (PB6/PB7)\r\n");
    Board_UartSend("AHT20  = on hardware I2C1 (PB6/PB7), 500ms sample\r\n");
    Board_UartSend("USB    = host PA11/PA12, EN PA8; RS485 UART5 PC12/PD2 PB3 EN\r\n");
    Board_UartSend("BATT   = coulomb meter on USART2 PA3 RX, 125000 8N1, 10B frame\r\n");
    Board_UartSend("\r\n");

}

/* 模式切换时打一行日志 */
static void Log_ModeChange(uint8_t old_mode, uint8_t new_mode, uint8_t source)
{
    Board_UartSend("[mode] ");
    Board_UartSend(Mode_Name(old_mode));
    Board_UartSend(" -> ");
    Board_UartSend(Mode_Name(new_mode));
    Board_UartSend(" by ");
    Board_UartSend(Mode_SourceName(source));
    Board_UartSend("\r\n");
}

/* 库仑计: 每秒打一行原始值 (单位以库仑计协议为准, 例程未换算) */
static void Log_Coulomb(void)
{
    const Coulomb_Data *data = Coulomb_Get();

    Board_UartSend("[batt] V=");
    Board_UartSendU32(data->voltage);
    Board_UartSend(" I=");
    Board_UartSendU32(data->current);
    Board_UartSend(" C=");
    Board_UartSendU32(data->capacity);
    Board_UartSend(" P=");
    Board_UartSendU32(data->percentage);
    Board_UartSend(" f=");
    Board_UartSendU32(Coulomb_FrameCount());
    Board_UartSend(" b=");
    Board_UartSendU32(Coulomb_BadCount());
    Board_UartSend(" d=");
    Board_UartSendU32(Coulomb_DropCount());
    Board_UartSend((Coulomb_Online() != 0u) ? " ON\r\n" : " OFF\r\n");
}

/* ------------------------------- 主程序 ------------------------------- */

int main(void)
{
    uint8_t oled_ok;
    uint8_t imu_ok;
    uint8_t aht_ok;
    uint8_t imu_last_ok;
    uint8_t aht_last_ok;
    uint8_t byte;
    uint8_t old_mode;

    uint32_t tick = 0;
    uint32_t run_count = 0;
    uint32_t last_motor_reinit_ms = 0;
    uint32_t last_sensor_retry_ms = 0;
    int16_t boot_vx;
    int16_t boot_wz;

    /* 按键消抖 */
    uint8_t key_raw = 0;
    uint8_t key_state = 0;
    uint8_t key_stable_cnt = 0;
    uint8_t sub_tick = 0;

    /* 传感器数据 */
    Icm42670_Sample imu;
    Icm42670_Sample imu_last;
    int16_t aht_temp_c100 = 0;
    uint16_t rh_100 = 0;
    Telemetry_Data telemetry;
    uint16_t rx_count;
    uint16_t rj_count;
    uint8_t can_ok;
    uint8_t motor_disabled;
    uint8_t motor_comm_loss;
    uint32_t now_ms;
    Telemetry_MotorData motor;
    Telemetry_BatteryData battery;

    Board_DwtInit();
    Board_SwdOnly();       /* 先关 JTAG, PA15 才能当普通 IO */
    Board_KeyInit();
    Board_ParkUnusedPins();/* 未用脚设为模拟输入 */
    Board_UsbHostPinsInit();/* PA11/PA12 USB + PA8 USB_EN */
    Board_Rs485PinsInit(); /* UART5 PC12/PD2 + PB3 RS485_EN */
    Board_UartInit(115200);
    Coulomb_Init();        /* USART2 PA3: 库仑计 125000 8N1 */

    Ws2812_Init();
    /* OLED 走 PB10/PB11 硬件 I2C2 (选配，检测不到就跳过); AHT20 与 IMU 走 PB6/PB7 硬件 I2C1 */
    (void)I2c1_Init();
    oled_ok = Ssd1306_Init();
    aht_ok = Aht20_Init();
    imu_ok = Icm42670_Init();

    /* 电机 CAN: 初始化 -> 写速度模式 + 使能 -> 运动控制状态清零 */
    can_ok = CanDm_Init();
    if (can_ok != 0u)
    {
        CanDm_Startup();
    }
    Motion_Init();

    imu_last_ok = 0;
    aht_last_ok = aht_ok;
    for (byte = 0; byte < 3u; byte++)
    {
        imu.acc_mg[byte] = 0;
        imu.gyro_0d1dps[byte] = 0;
        imu_last.acc_mg[byte] = 0;
        imu_last.gyro_0d1dps[byte] = 0;
    }
    imu.temp_c100 = 0;
    imu_last.temp_c100 = 0;

    Mode_Init();
    Proto_Init();

    Show_BoardInfo(oled_ok);
    Gamepad_Init();

    /* 传感器自检结果打到串口 */
    Board_UartSend("[imu] addr=");
    Board_UartSendHex8(Icm42670_Address());
    Board_UartSend(" whoami=");
    Board_UartSendHex8(Icm42670_WhoAmI());
    Board_UartSend((imu_ok != 0u) ? " OK\r\n" : " FAIL\r\n");
    Board_UartSend("[aht20] ");
    Board_UartSend((aht_ok != 0u) ? "OK\r\n" : "FAIL\r\n");

    /* 电机 / CAN 自检结果 */
    Board_UartSend("[can] init=");
    Board_UartSend((can_ok != 0u) ? "OK" : "FAIL");
    Board_UartSend(" ctrl_mode=VELOCITY(3) timeout=200ms enable sent, fb=");
    Board_UartSendU32(CanDm_FbCount());
    Board_UartSend(" tx_fail=");
    Board_UartSendU32(CanDm_TxFailCount());
    Board_UartSend("\r\n");
    Board_UartSend("[motor] left=ID ");
    Board_UartSendU32(CAN_DM_LEFT_CAN_ID);
    Board_UartSend(" / MST 0x12, right=ID ");
    Board_UartSendU32(CAN_DM_RIGHT_CAN_ID);
    Board_UartSend(" / MST 0x11, ramp VX 1.0/2.0 WZ 4.0/4.0\r\n");
    Board_UartSend("[vehicle] ");
    Board_UartSend(MOTION_VEHICLE_NAME);
    Board_UartSend(" track=");
    Board_UartSendU32(MOTION_TRACK_WIDTH_MM);
    Board_UartSend(" mm\r\n");

    /* 上电默认模式: 灯色 + 屏幕 + 一行日志 */
    old_mode = Mode_Get();
    Show_Mode(oled_ok, old_mode);
    Show_Motors(oled_ok);
    Show_SensorStatus(oled_ok, imu_last_ok, aht_last_ok, aht_temp_c100);
    Show_Counters(oled_ok, 0u);
    Board_UartSend("[mode] power on = ");
    Board_UartSend(Mode_Name(old_mode));
    Board_UartSend("\r\n");

    for (;;)
    {
        Delay_ms(1U);
        Gamepad_Task();
        if (++sub_tick < TICK_MS)
        {
            continue;
        }
        sub_tick = 0u;
        tick++;
        now_ms = tick * TICK_MS;

        /* ---- 心跳超时检查 (在收本拍字节之前先看上一帧心跳是否过期) ---- */
        Proto_Tick(now_ms);

        /* ---- 收上位机串口数据 (每次最多 128 字节, 不阻塞)
               字节由 USART1 中断搬进 256B 环形缓冲, 这里排空;
               10ms 一轮最多可以排 128 字节 = 12.8 kB/s, 比 115200 的 11.5 kB/s 略大,
               所以连续高速发也不会溢出（真溢出了看 Board_UartRxOverrun()）。 ---- */
        for (byte = 0; byte < 128u; byte++)
        {
            uint8_t value;
            if (Board_UartReadByte(&value) == 0u)
            {
                break;
            }
            Proto_FeedByte(value);
        }

        /* ---- 库仑计: 解析 USART2 收到的 10B 帧 (PA3) ---- */
        Coulomb_Poll();

        /* ---- 电机: 收反馈 + 每 20ms 跑一拍运动控制 (斜坡/逆解/下发) ---- */
        CanDm_Poll(now_ms);
        if ((tick % MOTION_TICKS) == 0u)
        {
            Motion_Tick(now_ms);
        }

        /* ---- 电机补初始化:
               1) 上电前 10 秒: 驱动器可能比 STM32 晚就绪, 启动时写入的速度模式/使能帧会被静默丢掉。
                  至少一台电机有反馈且仍有电机失能(ERR=0)时, 每秒补发一次模式+使能;
               2) 任意时刻: 驱动器因 CAN 超时进入通讯丢失保护(ERR=0x0D)时, 车辆停稳后补发清错+使能,
                  让系统在 STM32 不复位的情况下恢复。
               都只在车辆停止状态执行, 避免运动中突然重新使能。 ---- */
        motor_disabled = (uint8_t)((CanDm_GetState(0u)->err == CAN_DM_ERR_DISABLED) ||
                                   (CanDm_GetState(1u)->err == CAN_DM_ERR_DISABLED));
        motor_comm_loss = (uint8_t)((CanDm_GetState(0u)->err == CAN_DM_ERR_COMM_LOSS) ||
                                    (CanDm_GetState(1u)->err == CAN_DM_ERR_COMM_LOSS));
        if ((Mode_Get() != MODE_PUSH) &&
            (Motion_PushMode() == 0u) &&
            ((CanDm_Online(0u) != 0u) || (CanDm_Online(1u) != 0u)) &&
            (((now_ms < 10000u) && (motor_disabled != 0u)) || (motor_comm_loss != 0u)) &&
            ((now_ms - last_motor_reinit_ms) >= 1000u))
        {
            Motion_GetCmd(&boot_vx, &boot_wz);
            if ((boot_vx == 0) && (boot_wz == 0))
            {
                last_motor_reinit_ms = now_ms;
                Board_UartSend("[motor] boot re-init\r\n");
                CanDm_Startup();
            }
        }

        /* ---- 传感器上电未就绪/掉线时，每 5 秒重新探测一次 ---- */
        if ((now_ms - last_sensor_retry_ms) >= 5000u)
        {
            last_sensor_retry_ms = now_ms;
            if (imu_last_ok == 0u)
            {
                (void)Icm42670_Init();
            }
            if (Aht20_IsOk() == 0u)
            {
                (void)Aht20_Init();
            }
        }

        /* ---- 按键: 连续 3 次采样(30ms)一致才认边沿, 按下时切模式 ---- */
        if (Board_KeyDown() != 0u)
        {
            if (key_raw == 0u)
            {
                key_raw = 1u;
                key_stable_cnt = 0;
            }
            else if (key_stable_cnt < 3u)
            {
                key_stable_cnt++;
            }
        }
        else
        {
            if (key_raw != 0u)
            {
                key_raw = 0u;
                key_stable_cnt = 0;
            }
            else if (key_stable_cnt < 3u)
            {
                key_stable_cnt++;
            }
        }

        if ((key_stable_cnt >= 3u) && (key_raw != key_state))
        {
            key_state = key_raw;
            if (key_state != 0u)
            {
                old_mode = Mode_Get();
                Mode_Next(MODE_SRC_KEY);
            }
        }

        /* ---- 模式变了: 刷灯 + 刷屏 + 日志 (按键和上位机命令都会走这里) ---- */
        if (Mode_TakeChanged() != 0u)
        {
            Show_Mode(oled_ok, Mode_Get());
            Log_ModeChange(old_mode, Mode_Get(), Mode_ChangedSource());
            old_mode = Mode_Get();
        }

        /* ---- IMU: 20Hz 读一帧 ---- */
        if ((tick % IMU_PERIOD_TICKS) == 0u)
        {
            if (Icm42670_Read(&imu) != 0u)
            {
                for (byte = 0; byte < 3u; byte++)
                {
                    imu_last.acc_mg[byte] = imu.acc_mg[byte];
                    imu_last.gyro_0d1dps[byte] = imu.gyro_0d1dps[byte];
                }
                imu_last.temp_c100 = imu.temp_c100;
                imu_last_ok = 1u;
            }
            else
            {
                imu_last_ok = 0u;
            }
        }

        /* ---- AHT20: 每 500ms 触发一次, 每拍都问一次结果(不阻塞) ---- */
        if ((tick % AHT_TRIGGER_TICKS) == 0u)
        {
            (void)Aht20_Trigger();
        }
        if (Aht20_Poll(&aht_temp_c100, &rh_100) != 0u)
        {
            aht_last_ok = 1u;
        }
        else
        {
            aht_last_ok = Aht20_IsOk();
        }

        /* ---- 上行遥测: 20Hz ---- */
        if ((tick % TELEMETRY_TICKS) == 0u)
        {
            rx_count = Proto_HostCmdCount();
            rj_count = Proto_HostRejectCount();

            telemetry.mode = Mode_Get();
            telemetry.imu_ok = imu_last_ok;
            telemetry.aht_ok = Aht20_HasSample();

            /* 速度指令: 上报"斜坡之后、真正下发"的指令 (HOST/PUSH/REMOTE 由 motion 统一处理) */
            Motion_GetCmd(&telemetry.vx_mm_s, &telemetry.wz_mrad_s);

            for (byte = 0; byte < 3u; byte++)
            {
                telemetry.acc_mg[byte] = imu_last.acc_mg[byte];
                telemetry.gyro_0d1dps[byte] = imu_last.gyro_0d1dps[byte];
            }
            telemetry.imu_temp_c100 = imu_last.temp_c100;
            telemetry.rh_100 = rh_100;
            telemetry.aht_temp_c100 = aht_temp_c100;
            telemetry.tick_ms = (uint16_t)((tick * TICK_MS) & 0xFFFFu);
            telemetry.rx_count = (uint8_t)((rx_count > 255u) ? 255u : rx_count);
            telemetry.rj_count = (uint8_t)((rj_count > 255u) ? 255u : rj_count);

            (void)Telemetry_Send(&telemetry);

            /* 电机状态帧 0x7C (24 字节) */
            motor.l_online = CanDm_Online(0u);
            motor.r_online = CanDm_Online(1u);
            motor.l_enabled = CanDm_Enabled(0u);
            motor.r_enabled = CanDm_Enabled(1u);
            motor.can_ok = can_ok;
            motor.push_mode = Motion_PushMode();
            for (byte = 0; byte < 2u; byte++)
            {
                motor.target_omega[byte] = Motion_TargetOmega(byte);
                motor.actual_omega[byte] = Motion_ActualOmega(byte);
                motor.torque_nm[byte] = (byte == 0u) ? CanDm_GetState(0u)->tq_nm
                                                     : CanDm_GetState(1u)->tq_nm;
                motor.err[byte] = CanDm_GetState(byte)->err;
                motor.mos_temp[byte] = CanDm_GetState(byte)->mos_temp;
                motor.coil_temp[byte] = CanDm_GetState(byte)->coil_temp;
            }
            motor.tx_fail = CanDm_TxFailCount();
            motor.fb_count = CanDm_FbCount();
            (void)Telemetry_SendMotor(&motor);
        }

        /* ---- 电池帧 0x74 (16 字节, 4Hz) ---- */
        if ((tick % BATTERY_TICKS) == 0u)
        {
            const Coulomb_Data *batt = Coulomb_Get();

            battery.online = Coulomb_Online();
            battery.voltage_mv = batt->voltage;
            battery.current_ma = (int32_t)batt->current;
            battery.capacity_mah = batt->capacity;
            battery.percent = batt->percentage;
            (void)Telemetry_SendBattery(&battery);
        }

        /* ---- 屏幕: 200ms 刷一次电机与传感器状态 ---- */
        if ((tick % SCREEN_TICKS) == 0u)
        {
            Show_Motors(oled_ok);
            Show_SensorStatus(oled_ok, imu_last_ok, aht_last_ok, aht_temp_c100);
        }

        /* ---- 1s 刷一次计数和运行时间 ---- */
        if ((tick % 100u) == 0u)
        {
            run_count++;
            Show_Counters(oled_ok, run_count);
            Log_Coulomb();
        }
    }
}
