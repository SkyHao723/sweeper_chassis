# 底盘主控 V2（新板，STM32F103C8T6）

新底盘主控板固件：点灯、读按键、跑**三种工作模式**，**读 IMU（ICM-42670-P）与温湿度（AHT20）**，
并且**接遥控手柄（CH554G 转发的 15 字节 HID 报告）**，把数据打进 32 字节上行遥测帧发给上位机。

> 旧底盘（洗地车 / 扫地车）的固件仍在 [`../stm32-chassis/`](../stm32-chassis/)，稳定版归档在
> [`../releases/fw-v8.0-20261110/`](../releases/fw-v8.0-20261110/MANIFEST.md)，**两者互不影响**。

---

## 1. 这一版做了什么

| 外设 | 引脚 | 实现 | 现象 |
|------|------|------|------|
| OLED（SSD1306 128×64） | PB8=SCL, PB9=SDA | **软件 I2C**（开漏，见 §3.1） | 屏上 8 行：板子信息 + 模式 + 加速度/角速度 + 温湿度 + 计数 |
| RGB 灯（XL-5050） | PB5 | WS2812 单线时序，DWT 周期计数器打拍，**软件调光 30 %** | **颜色 = 当前模式**：蓝=上位机控制 / 绿=遥控 / 橙=推行 |
| 板载按键 SW1 | PA15 | 上拉输入（需先关 JTAG，见 §3.2） | **每按一下切模式**：HOST → RC → PUSH → HOST |
| 调试串口 | PA9=TX, PA10=RX | USART1 115200 8N1 → CH343P → USB | 上电横幅 + 模式日志 + **20 Hz 32 字节遥测帧**（§1.2） |
| IMU（ICM-42670-P） | PB6=SCL, PB7=SDA | **硬件 I2C1** 400 kHz，±4g / ±1000dps / 200 Hz | 屏幕第 4/5 行显示加速度(g)与角速度(°/s) |
| 温湿度（AHT20） | PB8/PB9（与 OLED 共总线） | 软件 I2C，**非阻塞两步采样**（触发 → 80 ms 后取） | 屏幕第 6 行显示温度(°C)与湿度(%RH) |
| 遥控手柄 | PB11=RX（USART3），PB10=TX 不用 | 115200 8N1，收 CH554G 转发的 **15 字节 HID 原始报告**，20 Hz 回发 19 字节 `0x79` 帧（§1.3） | 屏幕第 3 行 `RC X/Y/h`；`MODE_RC` 下左摇杆直接控速 |
| 电机 CAN | PA12=TX, PA11=RX | **CAN 1 Mbps 标准帧**，达妙 DM-H65 速度模式（`0x200+ID` + float32 rad/s），20 Hz 下发 + 20 Hz 回发 24 字节 `0x7C` 帧（§1.4） | 屏幕第 2~5 行 `MOT/TGT/ACT/ERR`；`MODE_PUSH` 下电机失能可推行 |
| MOS 输出 | PA2=INA, PA4=INB → TC4427A → 两路低边 MOS | 推挽输出，高=导通；上位机功能帧 `func=0x01` / 手柄 X·Y·B 键 / 网页三处控制，1 s 无帧自动全关，20 Hz 回发 5 字节 `0x75` 帧（§1.5） | 上电打 `[mos] PA2=INA PA4=INB ...`；动作/超时打 `[mos] ...` 行；状态看 `0x75` 帧或网页卡片 |

上电后屏幕应该是（第 1 行随模式变，第 2~5 行是电机状态，第 6 行是传感器，第 7/8 行是计数）：

```
TB01 CHASSIS V2
CLK  72M MODE HOST
MOT LOK E0   RLOK E0
TGT  L 0.00  R 0.00
ACT  L 0.00  R 0.00
ERR 1/1 31/30C
IMU0x68 AHT OK T19.7
RX 0 RJ 0 RUN 12
```

串口（115200）同时打印：

```
======================================
 TB01 chassis controller V2
 modes: HOST / RC / PUSH
======================================
SYSCLK = 72 MHz
OLED   = OK (SSD1306 @0x3C, soft I2C PB8/PB9)
LED    = WS2812 on PB5, brightness 30 %
KEY    = PA15: press to switch mode
UART   = speed 7B 11B / mode 7A 02 <mode> / inject 78
UPLINK = tel 32B + motor 24B + rc 19B, all @20Hz
CAN    = 1Mbps PA12=TX PA11=RX, DM speed mode
MOTOR  = left ID2/MST0x12, right ID1/MST0x11
IMU    = ICM-42670-P on hardware I2C1 (PB6/PB7)
AHT20  = on soft I2C (PB8/PB9), 500ms sample
RC     = USART3 PB11 RX, 115200, 15B HID @500Hz

[imu] addr=0x68 whoami=0x67 OK
[aht20] OK
[can] init=OK ctrl_mode=VELOCITY(3) enable sent, fb=0 tx_fail=0
[motor] left=ID 2 / MST 0x12, right=ID 1 / MST 0x11, ramp VX 1.0/0.8 m/s^2
[mode] power on = HOST
```

### 1.1 三种工作模式

| 模式 | 编号 | 灯色 | 上位机速度帧（`0x7B`） | 屏幕第 5 行 |
|------|------|------|------------------------|-------------|
| **HOST** 上位机控制 | 0 | 蓝 | **接受**（`RX` 计数 +1） | `UART CMD OK` |
| **RC** 遥控 | 1 | 绿 | 忽略，记到 `RJ` | `REMOTE ONLY` |
| **PUSH** 推行 | 2 | 橙 | 忽略，记到 `RJ`（电机释放，人工推车） | `MOTOR FREE` |

两种切换方式，效果一样（都会刷灯 + 刷屏 + 打一行 `[mode] A -> B by key/uart`）：

1. **按板载按键 PA15**：每按一下切下一个（30 ms 消抖）。
2. **上位机发功能帧**（8 字节，`BCC = XOR(前 6 字节)`，尾 `0x7D`）：

```
上位机控制  7A 02 00 00 00 00 78 7D
遥控        7A 02 01 00 00 00 79 7D
推行        7A 02 02 00 00 00 7A 7D
```

同一个帧头还有一个 `func=0x01`，是旧底盘那套"辅助按钮"帧，V2 里接的是两路 MOS 输出
（PA2/PA4 → TC4427A），用法见 §1.5。

用电脑试（串口走 CH343P，先装上 CH343 驱动，设备管理器看是哪个 COM）：

```powershell
python tools/v2_mode.py COM15 host            # 切上位机控制
python tools/v2_mode.py COM15 rc --listen 3   # 切遥控, 并监听 3 秒串口打印
python tools/v2_mode.py COM15 cycle           # HOST -> RC -> PUSH -> HOST 各切一次
python tools/v2_mode.py COM15 rc --speed 200  # 切遥控后再发一条 200mm/s 速度帧
                                              # （应被拒绝: 屏幕 RX 不变, RJ +1）
```

**亮度**：`hardware/ws2812.h` 里的 `WS2812_BRIGHTNESS_PERCENT`（默认 **30**，0~100），
直接等比缩小 RGB 数值。觉得还亮就改 20、觉得暗就改 50，改完重新编译烧录即可。

**看这两行就知道板子基本是好的**：

- `CLK 72` —— 8 MHz 晶振起振了（显示 `CLK 8` 说明 HSE 没起来、退回内部 HSI，
  查 X1、18 pF、C7、BOOT0 下拉电阻）。
- `IMU 0x68` / `AHT OK` —— 两条 I2C 总线上都有应答（`IMU` 显示 `0x00` 或 `AHT ERR` 见 §4）。

### 1.2 上行遥测帧（32 字节，20 Hz）

> 现在板上行有五路：**32 字节遥测帧 `0x7E`**（本节）、**24 字节电机状态帧 `0x7C`**（§1.4）、**19 字节遥控帧 `0x79`**（§1.3）、
> **20 字节液位帧 `0x76`**（INA226 两路 4-20 mA）、**5 字节 MOS 帧 `0x75`**（§1.5），
> 都是 20 Hz（`0x75` 也是 20 Hz），同一个 115200 串口（合计约 2 kB/s，占比约 17%）。老解析器只看 `0x7E`/`0x7B`，不受影响。

每 50 ms 从 USART1 发一帧。**大端 int16，和旧底盘的速度帧一致**，上位机可以复用解析代码。

```
[0]     0x7E  帧头
[1]     flags bit0=IMU 有效, bit1=AHT20 有有效样本, bit2..3=模式
[2]     mode  0=HOST 1=RC 2=PUSH
[3..4]  vx 指令 mm/s        (int16 BE)
[5..6]  wz 指令 mrad/s      (int16 BE)
[7..8]  acc X mg            (int16 BE)   ← 0.001 g
[9..10] acc Y mg
[11..12]acc Z mg
[13..14]gyro X 0.1°/s       (int16 BE)
[15..16]gyro Y 0.1°/s
[17..18]gyro Z 0.1°/s
[19..20]IMU 内部温度 0.01°C (int16 BE)
[21..22]湿度 0.01 %RH       (uint16 BE)
[23..24]AHT20 温度 0.01°C   (int16 BE)
[25..26]tick ms 低 16 位    (uint16 BE)
[27]    接受的 host 速度帧数（饱和 255）
[28]    因模式不对被丢的帧数（饱和 255）
[29]    协议版本 1
[30]    BCC = XOR([0..29])
[31]    0x7D 帧尾
```

两种读法：

```powershell
# 1) 板子 USB 插在电脑上: 实时解读 (每秒 20 行)
python tools/v2_monitor.py --port COM15
python tools/v2_monitor.py --port COM15 --seconds 5

# 2) 没插 USB(只有 DAPLink): 直接用调试器把 RAM 里"最后发出的一帧"读出来
python tools/v2_monitor.py --ram
```

`--ram` 读的是 `telemetry.c` 里的 `s_last_frame` 快照（地址从 `.map` 里查），适合板上没引 USB 时排除问题：

```
mode=HOST imu=OK aht=OK acc[g]=( 0.025  0.021  1.024) gyro[dps]=(  0.30  -0.50   0.10)
T_imu=19.63C RH=30.27% T_aht=19.75C v_cmd=(   0,    0) tick= 5800 rx=0   rj=0
```

**怎么判断数据是真的**：板子静止放在桌上 → `acc` 的 Z 轴 ≈ 1.000 g（重力）、X/Y ≈ 0，
`gyro` 三轴 ≈ 0；把板子翻转 Z 变 -1；用手捂一下 AHT20 湿度和温度会往上走。

### 1.3 遥控手柄链路（CH554G 转发 15 字节）

**分工**：Xbox 360 兼容接收器（VID `045E` / PID `028E`）插在板上那颗 **CH554G** 的 USB-A 口上，
CH554G 当 USB 主机，把 HID 输入报告**原样**从串口吐出来；STM32 用 **USART3（PB11 = RX）** 收。

CH554G 侧只要做到这三条（本固件按这个约定写）：

| 项 | 值 |
|----|----|
| 接口 | UART，**115200 8N1**，无流控，CH554 `P3.1`(TXD0) → STM32 `PB11`；`P3.0`(RXD0) ← `PB10`（本固件不发） |
| 发送频率 | **固定 8 ms 一帧（125 Hz）**，重发最近一帧；不是"来一包转一包"——手柄不动时接收器不再来新包，那样 STM32 会 300 ms 判离线 |
| 内容 | HID 输入报告 15 字节，**原样**，不加帧头帧尾/校验 |

> **CH554G 侧固件已经写好了**：`firmware/ch554-gamepad/`（Keil C51 工程 + 现成 hex，
> 编译 0 Error / 0 Warning）。连接、编译、烧录（WCHISPStudio，USB 或 UART0 下载）见
> `firmware/ch554-gamepad/README.md`。

**15 字节原始帧布局**（从接收器抓包逐字节对出来的）：

| 偏移 | 含义 |
|------|------|
| `[0]` | `0x00` 固定 |
| `[1..2]` | X  int16 小端，左摇杆 X，中位 **32768** |
| `[3..4]` | Y  int16 小端，左摇杆 Y，中位 **32767**，**向上变大** |
| `[5..6]` | Rx int16 小端，右摇杆 X，中位 32768 |
| `[7..8]` | Ry int16 小端，右摇杆 Y，中位 32767 |
| `[9..10]` | Z  int16 小端，`32768 + (LT-RT)*128` |
| `[11]` | 按钮低 8 位：A=0x01 B=0x02 X=0x04 Y=0x08 LB=0x10 RB=0x20 Back=0x40 Start=0x80 |
| `[12]` | bit0=LS、bit1=RS、**bit2..5=十字键**（0 中 1 上 2 右上 3 右 4 右下 5 下 6 左下 7 左 8 左上） |
| `[13..14]` | `0x00` 固定 |

**映射到运动**（`rc.c`，只在 `MODE_RC` 模式下生效）：左摇杆 Y → 线速度 vx（上限 **600 mm/s**），
左摇杆 X → 角速度 wz（上限 **800 mrad/s**，右推 = 右转 = wz 为负），死区 **10%**，30 ms 内没有新帧 → 清零。

**上行遥控帧 19 字节（20 Hz，紧跟在遥测帧后面发）**：把收到的原始 15 字节原样回给上位机，方便在上位机侧
看到"底盘到底收到什么"，也方便没有接收器时比对。

| 偏移 | 含义 |
|------|------|
| `[0]` | `0x79` 帧头 |
| `[1]` | flags：bit0=手柄在线、bit1=这一帧内容和上一帧不同 |
| `[2..16]` | 手柄原始 15 字节 |
| `[17]` | BCC = XOR([0..16]) |
| `[18]` | `0x7D` 帧尾 |

**调试注入帧 18 字节（下行，只给工具用）**：板上还没接 CH554G/接收器时，可以从调试串口把 15 字节
塞进**同一条**解析 + 映射路径（`Rc_InjectFrame()`），验证屏幕、遥测里的 vx/wz 是否按预期变化。

| 偏移 | 含义 |
|------|------|
| `[0]` | `0x78` 帧头 |
| `[1..15]` | 手柄原始 15 字节 |
| `[16]` | BCC = XOR([0..15]) |
| `[17]` | `0x7D` 帧尾 |

用 `tools/v2_gamepad.py` 注入和解读：

```powershell
# 中位一帧（屏幕上第 3 行会变成 RC X0 Y0 h0）
python tools/v2_gamepad.py COM18 center

# 左摇杆推到右上角 + 按 A + 十字键上
python tools/v2_gamepad.py COM18 send --lx 1000 --ly 1000 --a --hat 1

# 切到遥控模式, 摇杆扫一圈(每 20ms 一帧), 同时解析上行 0x79/0x7E 帧
python tools/v2_gamepad.py COM18 play --mode rc --seconds 6 --listen
```

屏幕第 3 行就是遥控状态：`RC X<n> Y<n> h<n>`（左摇杆千分制 + 十字键），最右边 `b0xNN` 是按钮字节；
离线时显示 `RC -- (no pad)`。

**没有 CH554G / 接收器时怎么验证**：`tools/v2_rcinject.py` 直接用 DAPLink 把一帧 15 字节塞进 `rc.c` 的
环形缓冲（`s_ring` + `s_ring_head`，地址从 `.map` 里查），主循环照常 `Rc_Poll()` 解码，然后复位 → 等 150 ms →
`halt` 读回状态。**注意必须在同一次 openocd 会话里做完**：在线判定 300 ms 就超时，两次调用之间光启动就 1 s。

```powershell
python tools/v2_rcinject.py 1   # 切 RC 模式跑完整用例
python tools/v2_rcinject.py 0   # 保持 HOST 模式
```

实测结果（2026-11-10，chassis-v2 固件）：

| 注入帧 | `s_state` | `s_vx/s_wz` | 遥测 `v_cmd` |
|--------|-----------|-------------|--------------|
| 左摇杆推满向前 | `y=65535` | `+600 mm/s` | 与之一致 |
| 左摇杆推满向右 | `x=65535` | `wz=-798 mrad/s` | 与之一致 |
| 中位 | `x=32768 y=32767` | `0 / 0` | `(0,0)` |
| 按 A + 十字键右 | `btn=0x01 hat=3` | — | — |
| LT 按到底 | `z=65408`（=32768+255×128） | — | — |

即：帧同步、15 字节布局、摇杆映射、按钮/十字键/扳机解码、`0x79` 上行与遥测里的 `v_cmd` 全部跑通；
只差 CH554G 那颗 MCU 把字节真的送进来。

### 1.4 电机控制（CAN 1 Mbps，达妙 DM-H65 速度模式）

硬件：PA12=CAN_TX、PA11=CAN_RX，1 Mbps 标准帧，需 120 Ω 终端（板上/线束上各一个）。
协议细节与**旧底盘（`firmware/stm32-chassis/`，fw-v8.0 现役）完全一致**，上位机不用改：

| 方向 | 帧 ID | 内容 |
|------|-------|------|
| 下发速度 | `0x200 + CAN_ID` | DLC=4，`float32` 小端，单位 **rad/s** |
| 使能 / 失能 / 清错 | `0x200 + CAN_ID` | `FF FF FF FF FF FF FF FC` / `…FD` / `…FB` |
| 写参数（模式等） | `0x7FF` | `[ID_L, ID_H, 0x55, RID, uint32 小端]`，`RID 0x0A = CTRL_MODE`(3=速度) |
| 反馈 | `MST_ID` | `D0=id|(ERR<<4)`；`D1..2` 位置 16 bit；`D3~D4 高 4` 速度 12 bit；`D4 低 4~D5` 扭矩 12 bit；`D6` MOS 温度；`D7` 线圈温度；位置/速度/扭矩都按 `PMAX 12.566 / VMAX 100 / TMAX 40` 双极性展开 |

本固件按车型分成两个 Keil target，几何参数和电机方向由 `VEHICLE_SEL` 统一选择
（都在 `user/motion.h`，**不需要再手改源码里的轮距/方向宏**）：

| 车型 | Keil target | `VEHICLE_SEL` | 轮距 | 电机方向（左 / 右） | 产物 |
|------|-------------|---------------|------|---------------------|------|
| **黄色扫地车** | `sweeper` | 1 | **670 mm** | `+1` / `-1` | `Objects/sweeper/sweeper.hex` |
| **洗地车 X40** | `scrubber` | 2 | **456 mm** | `-1` / `-1` | `Objects/scrubber/scrubber.hex` |

不定义 `VEHICLE_SEL` 或值非法时编译直接报错，避免烧错车型。

| 宏 | 默认 | 含义 |
|----|------|------|
| `VEHICLE_SEL` | target Define | `1` = 黄色扫地车（670 mm），`2` = 洗地车 X40（456 mm） |
| `MOTION_WHEEL_R_M` | 0.0855 | 轮半径 m（满电 171 mm 直径的新胎实测） |
| `MOTION_TRACK_WIDTH_MM` | 由 `VEHICLE_SEL` 推导 | 轮距 mm |
| `MOTION_DIR_LEFT` / `MOTION_DIR_RIGHT` | 由 `VEHICLE_SEL` 推导 | 电机正转 ↔ 车前进的符号 |
| `MOTION_MAX_OMEGA_RAD_S` | 30.0 | 单轮 ω 硬限幅（30 rad/s ≈ 2.56 m/s） |
| `MOTION_RAMP_VX_ACC/DEC` | 1.0 / 2.0 | 线速度斜坡 m/s² |
| `MOTION_RAMP_WZ_ACC/DEC` | 4.0 / 4.0 | 角速度斜坡 rad/s² |
| `MOTION_PERIOD_MS` | 20 | 控制周期（= 50 Hz 下发） |

控制链：模式选指令源（HOST=`0x7B` 速度帧 / RC=手柄左摇杆 / PUSH=0）→ 斜坡 `Ramp_Step` →
逆解 `v_left = vx - wz*L/2`、`v_right = vx + wz*L/2` → `/R` → `ClampF(±30)` → `×DIR` → CAN 下发。
**急停/停车入口**：任一电机反馈掉线（`CAN_DM_FB_TIMEOUT_MS 2000`）或 PUSH 模式 → 斜坡清零；
HOST 模式下 `500 ms` 内没收到合法 `0x7F` 心跳 → 清空速度命令并停车；
`0x7B` 速度帧不会刷新心跳，必须单独持续发送 `0x7F` 心跳。
驱动器侧同时写 `TIMEOUT=200 ms`（寄存器 `0x09`，单位 50µs，值 `4000`）：STM32 断电或
CAN 线断开导致连续 200 ms 无控制帧时，驱动器自动退出使能并置 `ERR=0x0D`；STM32 运行中
检测到 `ERR=0x0D` 且车辆停止时会清该错误并重新使能。该寄存器掉电不保存，固件每次启动都会重写。

两种特殊行为：

- **进 PUSH**：先发 0 速度再给两台发"失能"（`…FD`）。达妙失能 = 三相 50 % 占空比 = 不制动 → 车可自由推行。
- **出 PUSH**：重新写 `CTRL_MODE=3` + 使能，并清斜坡（避免刚才推车的速度被当成指令）。

电机状态帧 `0x7C`（24 字节，20 Hz，与 32 字节遥测帧并列）：

| 字节 | 内容 |
|------|------|
| `[0]` | `0x7C` 帧头 |
| `[1]` | flags：bit0 左在线 / bit1 右在线 / bit2 左使能 / bit3 右使能 / bit4 CAN 初始化失败 / bit5 PUSH 模式 |
| `[2..3]` `[4..5]` | 左/右**目标** ω `int16` 大端，×100（rad/s） |
| `[6..7]` `[8..9]` | 左/右**实际** ω，×100 |
| `[10..11]` `[12..13]` | 左/右扭矩，×100（Nm） |
| `[14]` `[15]` | 左/右 ERR（1=使能正常） |
| `[16]` `[17]` | 左/右 MOS 温度 ℃ |
| `[18]` `[19]` | 左/右线圈温度 ℃ |
| `[20]` | CAN 发送失败累计（8 bit 回绕） |
| `[21]` | 反馈帧累计（8 bit 回绕） |
| `[22]` | BCC = XOR([0..21]) |
| `[23]` | `0x7D` 帧尾 |

```powershell
# 串口实时看三种上行帧（电机行每秒 1 行）
python tools/v2_monitor.py --port COM18 --seconds 10
# 网页面板（含电机卡片）
python tools/v2_web.py --port COM18 --web-port 8010
```

排查要点：

- 屏幕第 2 行 `MOT LOK/RLOK`（离线）→ CAN 线/终端电阻/驱动器没上电；`E0` 表示未使能（`ERR` 不是 1）。
- `tx_fail` 一直涨 → 总线上没人应答（ID 错、波特率不对、CANH/CANL 接反）。
- 车往反方向走 → 改 `MOTION_DIR_LEFT/RIGHT`；转向角度不对 → 查 `MOTION_TRACK_WIDTH_MM`。

### 1.5 MOS 两路输出（PA2=INA / PA4=INB → TC4427A → 两个低边 MOS）

```
             ┌── OUTA ── Q1 栅极 ── 负载 A (通电)
PA2 ─┬─ INA ─┤
     │       └── OUTB ── Q2 栅极 ── 负载 B (通电)
PA4 ─┴─ INB ─┤   TC4427A = 双路同相驱动 (TC4426A 是反相, 别买错)
```

推挽输出、输入高 = 输出高 = MOS 导通 = 负载通电（`mos.c` 的 `MOS_ACTIVE_HIGH` 可整体反相）。
上电先输出低、再切成输出，保证复位后负载是断电的。

**三种控制入口**（都落到 `hardware/mos.c` 的同一个状态机）：

| 入口 | 用法 |
|---|---|
| 上位机功能帧 `0x7A func=0x01` | `p0` = 掩码（bit0=A, bit1=B，3/0xFF=两路）；`p1` = 0 关 / 1 开 / 2 翻转 / 3..255 点动（×10 ms 后自动关） |
| 手柄（只在 RC 模式） | X 键翻 A、Y 键翻 B、B 键两路全关 |
| 网页 | `tools/v2_web.py` 的「MOS 输出」卡片（开/关/翻转/点动） |

现成可抄的帧：

```
开 A        7A 01 01 01 00 00 7B 7D
关 A        7A 01 01 00 00 00 7A 7D
翻转 A      7A 01 01 02 00 00 78 7D
两路全开    7A 01 03 01 00 00 79 7D
两路全关    7A 01 03 00 00 00 78 7D
A 点动 2 s  7A 01 01 C8 00 00 B2 7D
```

**死人开关**：输出开着时，上位机必须持续发合法帧，超过 `MOS_LINK_TIMEOUT_MS`（1000 ms）
没有就自动把两路全关（`0x75` 帧里的 `timeouts` 会 +1，屏幕/串口打一行 `[mos] link lost > 1000 ms, both off`）。
网页端是这么做的：页面显示有输出开着时每 400 ms 续一次租约，服务端在租约内每 100 ms 发一帧
**空功能帧 `7A 01 00 00 00 00 7B 7D`**（`mask=0` 不改任何状态，只喂狗），所以关掉网页/断网
1~1.5 s 后负载自动断电。

上行多了一路 **5 字节 `0x75` 帧**（20 Hz，与 `0x7E`/`0x7C`/`0x79`/`0x76` 并列）：

| 字节 | 含义 |
|---|---|
| `[0]` | `0x75` 帧头 |
| `[1]` | 输出状态 bit0=A(PA2) bit1=B(PA4)，1=通电 |
| `[2]` | 因链路超时自动关断的累计次数（饱和 255） |
| `[3]` | `BCC = XOR([0..2])` |
| `[4]` | `0x7D` 帧尾 |

离线自检（不用板子）：`python tools/v2_mos_selftest.py` —— 用假串口验证帧内容、喂狗节奏、租约过期和 HTTP 接口。


---

## 2. 编译与烧录

```powershell
# 编译（Keil MDK；UV4 是 GUI，必须 Start-Process -Wait 等它结束）
$uv   = 'D:\Keil\UV4\UV4.exe'
$proj = 'D:\github\TB01-CAN-USART\firmware\stm32-chassis-v2\stm32-chassis-v2.uvprojx'
foreach ($t in @('sweeper','scrubber')) {
    $log = "D:\github\TB01-CAN-USART\firmware\stm32-chassis-v2\build_$t.log"
    $p = Start-Process -FilePath $uv -ArgumentList @('-b','-r',$proj,'-t',$t,'-o',$log) -Wait -PassThru
    "$t exit=$($p.ExitCode)"; Get-Content $log -Tail 5
}
# 要求: exit=0 且 "0 Error(s), 0 Warning(s)"
```

产物：

- 黄色扫地车：`Objects/sweeper/sweeper.hex`（`VEHICLE_SEL=1`，轮距 670 mm）
- 洗地车 X40：`Objects/scrubber/scrubber.hex`（`VEHICLE_SEL=2`，轮距 456 mm）

**推荐用脚本烧（会自己回读校验，并处理 NRST 没接的问题）**：

```powershell
python tools/flash_hex.py firmware/stm32-chassis-v2/Objects/sweeper/sweeper.hex
# 或洗地车:
python tools/flash_hex.py firmware/stm32-chassis-v2/Objects/scrubber/scrubber.hex
```

它会做三件事：`program ... verify` → 独立 `dump_image` 回读比 MD5 → 写 AIRCR 软复位启动。
注意 openocd 的 `program {x.bin}` **不认 bin 里的地址**（会从 0x00000000 开始写，报
`no flash bank found for address 0x00000000`），所以只能喂 hex 让它自己解析地址。

手动烧（等价命令）：

```powershell
D:\program\xpack-openocd-0.12.0-7\bin\openocd.exe `
  -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg `
  -c "adapter speed 500" `
  -c "program {D:/github/TB01-CAN-USART/firmware/stm32-chassis-v2/Objects/sweeper/sweeper.hex} verify" `
  -c "init" -c "mww 0xE000ED0C 0x05FA0004" -c "shutdown"
```

- `adapter speed 1000` 偶尔报 `Error: CMSIS-DAP command CMD_INFO failed` → 用 **500**。
- 板子的 NRST 没接调试器时，`program ... verify reset exit` 里的 reset 会失败 →
  拆成 `program ... verify` + 写 AIRCR（上面那条 `mww`）走软件复位。
- 用 ST-Link + STM32CubeProgrammer 且 NRST 没接时，`-c port=SWD mode=normal` 会报
  `DEV_TARGET_RESET_ERR`，改用 `mode=hotplug`。

---

## 3. 设计上必须知道的几个点

### 3.1 为什么显示用软件 I2C

STM32F103 的 **I2C2 只在 PB10/PB11**，而这块板把 PB10/PB11 给了 CH554G（USB-A 主机口协处理）。
原理图上标的 `PB8/PB9 = I2C2` 其实不成立 —— PB8/PB9 是 **I2C1 的重映射脚**。

所以分工是：

- **IMU（ICM-42670-P）** 走 PB6/PB7 的**硬件 I2C1**（400 kHz，`I2C_Init` + StdPeriph 轮询）
- **OLED + AHT20** 走 PB8/PB9 的**软件 I2C**（`hardware/softi2c.c`，两条设备共总线）

总线地址：OLED `0x3C`（写 `0x78`）、AHT20 `0x38`（写 `0x70`），不冲突；IMU `0x68`
（`AD0` 接高则是 `0x69`，固件两个地址都会试）。

### 3.1.1 软件 I2C 读数据必须把地址最低位置 1

`SoftI2c_ReadBytes()` 里发的是 `address | 0x01`（R/W=1）。**这个坑真踩过**：一开始写成 `address`，
从机照常回 ACK（所以"通信正常"），但它以为主机在写，一直不驱动 SDA —— 读回来**全是 `0xFF`**。
AHT20 的 BUSY 位正好是 bit7，于是一直"忙"、温度湿度恒为 0，看起来像传感器坏了/没焊。
判断特征：**读出来的字节全是 0xFF**。

### 3.1.2 串口接收必须用中断 + 环形缓冲

`USART1` 收上位机命令**不能靠主循环轮询**。主循环是 `Delay_ms(10)` 一拍，而 115200 下
**每 87 µs 就来一个字节**，`USART1->DR` 只能存 1 个 —— 10 ms 里最多收到 1 个字节，其余全部溢出。

这个 bug 真踩过：上位机发 100 条命令，`s_host_cmds` 只涨几十、`s_bad_frames` 慢慢变多、
**一帧都拼不出来**，看起来像"线没通"。（当时同时还有另一半问题：CH343P 的 RXD 没接到 PA9，
所以 MCU→PC 一个字节也收不到，见 §4。）

现在的做法（`user/board.c`）：

- `USART1_IRQHandler()` 里读 `USART_ReceiveData` 压进 `s_rx_buf[256]` 环形缓冲，顺带处理 `ORE`
- `Board_UartInit()` 末尾开 `USART_IT_RXNE` + NVIC
- `Board_UartReadByte()` 只是从环里取，不再碰寄存器
- 主循环每拍最多取 **128 字节**（12.8 kB/s > 115200 的 11.5 kB/s，所以连续高速发也不丢）
- `Board_UartRxOverrun()` 可以直接读出丢字节次数，正常应恒为 0

验证工具：`python tools/v2_linkcheck.py --port COM18`（发 100 帧速度帧 + 100 帧切模式帧，
再从 RAM 读计数器判断收到多少、`g_mode` 有没有变）。

### 3.2 PA15 是 JTDI，用之前必须先关 JTAG

`PA15`（按键 SW1）、`PB3`、`PB4` 复位后默认被 JTAG 占用。用 SWD 调试时初始化里要调：

```c
RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);  /* 只关 JTAG，保留 SWD */
```

`Board_SwdOnly()` 就是做这件事，`main()` 里必须在 `Board_KeyInit()` **之前**调用。

### 3.3 RGB 灯是 5V 供电、3.3V 数据

WS2812 的 VIH 约 `0.7 × VDD`。若灯珠由 5V（USB VBUS）供电，VIH ≈ 3.5 V，而 STM32 输出高只有
3.3 V —— **临界**，可能点不亮或颜色乱。三条对策（硬件侧，任选）：

1. **灯珠改由 3.3 V 供电** → 3.3 V 数据就够（最简单）；
2. 数据线加一级 74HCT 缓冲（HCT 输入阈值 2.0 V，可吃 3.3 V）；
3. 数据线串 330 Ω 只能抑制振铃，**不能解决电平不足**。

软件侧补偿不了，所以"灯不亮"先查这个，再查时序/焊点。

### 3.4 5V 来自 USB VBUS

板上只画了 +3.3V 网络。TJA1050（CAN 收发器，4.5~5.5 V）、WS2812、CH554G 都需要 5V，
而 5V 来自 USB VBUS ⇒ **不插 USB 时 CAN 和灯都不工作**。整机要么保证一直有 USB，
要么另加 5V DCDC，别指望 3.3V 供这三样。

### 3.5 PB2 = BOOT1

PB2 引到了 CN6 排针。复位瞬间 PB2 被拉高会从**内置 SRAM** 启动（表现为"程序不跑"）。
外接模块时别用 PB2 做"上电即高"的输出，或在 PB2 上加 10k 下拉。

### 3.6 CAN 必须关自动重传（`CAN_NART`）

达妙驱动器掉电/掉线时，如果没有关自动重传，CAN 外设会把失败的邮箱**一直重发**，把 3 个发送邮箱占满，
结果是**在线的那台电机也收不到速度帧**（表现为"一台正常、另一台连带不动"）。
所以 `CAN_DM_Init()` 里固定 `CAN_InitStructure.CAN_NART = ENABLE`（只发一次，失败累计到 `tx_fail`），
再配 `CAN_ABOM = ENABLE`（总线关闭自动恢复）。这一点与旧固件 fw-v8.0 完全一致。

---

## 4. 排错（屏 / 灯 / 按键不工作）

按"物理 → 时钟 → 总线 → 代码"的顺序查，别一上来改代码：

| 现象 | 先查什么 |
|------|----------|
| 串口**完全没输出** | USB 线是不是只能充电；CH343P 驱动；SWD 能否读到芯片（`Device ID 0x410`）；BOOT0 是否被拉高 |
| `CLK 8 MHZ` | 8 MHz 晶振没起振：X1 焊接、18 pF、BOOT0 下拉、`SYSCLK_FREQ_72MHz` 是否生效 |
| `OLED NO ACK` | SDA/SCL 接反；模块有没有上拉（多数 0.96" 模块自带 4.7k）；屏是否 3.3 V；地址是 0x3C 还是 0x3D；PB8/PB9 被别的代码占用 |
| 屏亮但全黑/花屏 | 初始化序列（对比度 `0x81 0x7F`、复用率 `0xA8 0x3F`、最后必须 `0xAF` 开显示） |
| 灯不亮 | §3.3 电平问题（最常见）；PB5 是否接到灯珠 DIN；灯珠方向（DIN/DOUT 反了不亮） |
| 灯亮但颜色不对 | WS2812 是 **G→R→B** 顺序，不是 RGB；`Ws2812_SetPixel(i, r, g, b)` 内部已换成 G,R,B。**正常情况灯色 = 模式**（蓝/绿/橙），出现红/白/灭说明跑的是旧固件 |
| 灯**太亮/太暗** | 调 `hardware/ws2812.h` 的 `WS2812_BRIGHTNESS_PERCENT`（默认 30，0~100），这是软件调光、等比缩小 RGB 数值 |
| 按键没反应 / 模式不切 | 是否调了 `Board_SwdOnly()`；PA15 是否被调试器占用；按下是否真把脚拉到 GND（万用表量）；消抖是 30 ms（3×10 ms 采样），按太短会漏 |
| 上位机发命令没反应 | COM 口选错（要选 CH343P 那个）；波特率必须 115200；帧必须 8 字节且 BCC 对；最快判据是屏幕第 7 行 `RX` / `RJ` 有没有变化。**发了很多帧 `RX` 几乎不涨** → 十有八九是串口接收没走中断（§3.1.2） |
| **MCU→PC 一个字节也收不到**（`RX` 模块在涨、PC 端 0 帧） | 板子上 **CH343P 的 RXD ← PA9** 这半根线的问题（焊错脚/漏焊/中间断）。判定方法：`python tools/v2_uart_txprobe.py --port COM18`；以及"把 PA10 设成浮空输入、PC 连发 0x00，读 `GPIOA_IDR` 看它是否被拉低"来确认 TXD 那半根是通的 |
| `RJ` 一直猛涨 | `RJ` 记的是"因模式不对被丢掉的速度帧"，若在 HOST 模式下还涨说明波特率不对或帧被截断（正常应为 0） |
| 屏幕第 2 行 `IMU 0x00` | IMU 没应答：PB6/PB7 是否接对；模块有没有上拉（多数自带 4.7k）；地址是 `0x68` 还是 `0x69`（固件都会试）；`WHO_AM_I` 必须是 `0x67`（不对说明是别的型号） |
| 屏幕第 2 行 `AHT ERR` | AHT20 没应答：确认挂在 PB8/PB9 这条总线上；地址 `0x38`；上电要等 40 ms 才能通信（固件已等 45 ms） |
| 温湿度一直是 0 / 一直 `AHT ERR` | **先看是不是读回全 `0xFF`**（§3.1.1）——那是 R/W 位没置 1 的典型症状，不是传感器坏 |
| IMU 数值不动 / 全是 0 | 是不是没等陀螺稳定（固件初始化后等 60 ms）；`PWR_MGMT0` 是否写成 `0x0F`；`I2C1` 是否被重复初始化 |
| `acc Z` 不是 ±1g | 模块贴装方向不同（Z 轴朝桌面还是朝上），不是故障；拿重力当场标定 |
| 屏幕第 2 行 `MOT --`（两轮都离线） | CAN 线未接/CANH-CANL 接反/没上电/缺 120 Ω 终端；先看 `can_dm.c` 的 `CanDm_Init()` 是否返回 1，再看 `[can] init=` 那行横幅 |
| 电机在线但 `E0`（未使能） | 驱动器 ERR 不是 1：上电顺序/欠压/超压/过温；`0x7C` 帧 `[14]/[15]` 就是 ERR 码（1=使能正常） |
| 一直 `tx_fail` 涨 | 总线上没人 ACK：波特率不是 1 Mbps、电机 CAN_ID 不对（左 2/右 1）、驱动器没使能或没上电 |
| 下发速度但车不动、扭矩 ~0 | 命令是否进了 HOST 模式（RC/PUSH 模式下速度帧被拒，看屏幕 `RJ` 是否在涨）；CAN 帧是否真发出去（`0x7C` 的 `tx_fail`） |
| 车走反了 | 先确认烧的是对应车型 target；方向在 `user/motion.h` 按 `VEHICLE_SEL` 定义（黄色扫地车 +1/−1，洗地车 X40 两轮都 −1）；**别改 CAN 驱动层** |

用 DAPLink 直接读寄存器也很好使（GPIOB 基址 `0x40010C00`）：

```
GPIOB_CRL  = 0x44484422   # PB0..PB7 的模式, 每 4 bit 一个脚 (0x2=推挽输出, 0x8=上拉输入)
GPIOB_ODR  = 0x00000c10   # 输出电平
GPIOB_IDR  = 0x0000fc10   # 实际电平
```

---

## 5. 代码结构

```
stm32-chassis-v2/
├── stm32-chassis-v2.uvprojx   双 target: sweeper(VEHICLE_SEL=1) / scrubber(VEHICLE_SEL=2)
├── user/
│   ├── main.c                 bring-up 主程序（屏幕 8 行 + 模式 + 传感器 + 按键 + 串口）
│   ├── board.c / board.h      板级：DWT 延时、关 JTAG、未用脚驻留、USART1(收发/发二进制)、按键
│   ├── mode.c / mode.h        工作模式状态机（HOST / RC / PUSH）
│   ├── proto.c / proto.h      上位机串口协议（0x7B 速度帧 / 0x7A 功能帧，切模式）
│   ├── telemetry.c / .h       32 字节遥测帧 + 24 字节电机状态帧（0x7C）
│   ├── motion.c / motion.h    运动控制：模式选源 → 斜坡 → 逆解 → CAN 下发（§1.4 的标定宏都在这里）
│   ├── rc.c / rc.h            遥控手柄：USART3 收 CH554G 转发的 15 字节 HID 帧，映射到 vx/wz，20Hz 回发 0x79 帧
│   ├── stm32f10x_conf.h       标准外设库裁剪
│   └── stm32f10x_it.c/h       中断向量（USART3_IRQHandler 在 rc.c 里）
├── hardware/
│   ├── ws2812.c / .h          WS2812 单线驱动（DWT 打拍，发送期间关中断）
│   ├── ssd1306.c / .h         SSD1306 驱动（软件 I2C + 5x7 字库 + 页寻址）
│   ├── softi2c.c / .h         PB8/PB9 软件 I2C 主机（OLED + AHT20 共用）
│   ├── icm42670.c / .h        ICM-42670-P 六轴 IMU（硬件 I2C1，±4g/±1000dps/200Hz）
│   ├── can_dm.c / .h          达妙 DM-H65 CAN 驱动（1Mbps 标准帧，速度帧/使能/反馈解码）
│   ├── aht20.c / .h           AHT20 温湿度（软件 I2C，非阻塞 触发→80ms 后取）
│   ├── ina226.c / .h          INA226 电流采集（软件 I2C 两条总线，4-20mA 液位计）
│   ├── level.c / .h           4-20mA → 液位百分比 + 状态机（EMA 平滑）
│   └── mos.c / .h             两路 MOS 输出（PA2/PA4 → TC4427A，开关/翻转/点动 + 1s 看门狗）
├── sys/Delay.c / .h           SysTick 微秒/毫秒延时（沿用旧工程）
├── start/                     CMSIS + 启动文件（startup_stm32f10x_md.s）
└── lib/                       ST 标准外设库 3.5.0
```

工程文件由脚本从旧工程生成（`tools/gen_v2_project.py`）：只改 target 名、输出目录、宏定义
和 user/hardware 两个文件组，编译选项与调试器配置沿用旧工程。**新增 .c 文件后要在这个脚本里登记并重跑。**

当前体积：**Code 23898 B / RO 738 B / RW 208 B / ZI 2496 B**（64 KB Flash，余量充足）。

---

## 6. 进度与下一步（按顺序）

已完成：点亮 OLED / RGB / 按键 → 亮度可调 → **三种工作模式（HOST / RC / PUSH，按键 + 串口命令切换）**
→ **IMU（ICM-42670-P，硬件 I2C1）读到真实加速度/角速度** → **AHT20 读到真实温湿度** → **20 Hz 32 字节上行遥测帧**
→ **CH554G 手柄链路（USART3 收 15 字节 HID，RC 模式摇杆控速，20 Hz 回发 0x79 帧，另带 0x78 调试注入帧）**
→ **CAN 电机控制（从旧固件 fw-v8.0 移植：达妙速度模式 + 反馈解码 + 斜坡 + 逆解 + PUSH 失能可推行 + 0x7C 状态帧）**
→ **INA226 两路 4-20 mA 液位采集（0x76 帧）** → **两路 MOS 输出（PA2/PA4 → TC4427A，0x75 帧 + 手柄 + 网页，1 s 死人开关）**。

1. **实车标定**：选择 `sweeper`（黄色扫地车 670 mm）或 `scrubber`（洗地车 X40 456 mm）target，
   必要时改 `MOTION_MAX_OMEGA_RAD_S`；标定宏都在 `user/motion.h`，方法见 §1.4
2. **CH554G 侧固件**：USB 主机读接收器 15 字节报告 → 串口 115200 原样转发（见 §1.3 的三条约定；
   固件源码已写好放在 `firmware/ch554-gamepad/`，但现场一直没有输出，排查记录见那里的 README）
3. **IMU 闭环/姿态**：现在只给原始数据，后面要做倾角/角速度零偏标定再谈闭环
4. **回退到旧协议**：旧固件的 24 B 遥测帧 / 44 B 诊断帧可以并行发，car_web 不用改
5. **速度环抖动**：旧底盘实测阶跃过冲 33~45 %、~4 Hz 振铃，根因参数已读出
   （`KP_ASR=0.02`、`KI_ASR=0`、`TIMEOUT=0`、`ACC/DEC=±0.1 Krad/s²`），是否调驱动器待定

旧固件可参考：`firmware/stm32-chassis/user/main.c` 的 CAN 收发与达妙协议；
`firmware/stm32-chassis/hardware/YbImu.c` 是老的 YbImu（不是 ICM-42670-P），只能参考写法。
