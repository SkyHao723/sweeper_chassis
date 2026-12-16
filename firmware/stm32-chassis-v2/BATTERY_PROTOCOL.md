# STM32 电池数据上报协议（上位机对接说明）

本文档给上位机同事对接电池数据用，重点说明 STM32 通过 CH343P 调试串口上报的 `0x74` 电池帧。

## 1. 链路参数

- 物理口：CH343P / USART1（PA9=TX、PA10=RX）
- 波特率：`115200`
- 数据格式：`8N1`（8 数据位、无校验、1 停止位）
- 上行内容：`0x7E` 遥测帧、`0x7C` 电机帧、`0x74` 电池帧，以及少量 ASCII 日志
- 本次固件不再发送 `0x75`（MOS）、`0x76`（液位）、`0x79`（手柄）帧

串口是字节流，文本日志和二进制帧混在一起，解析时应按帧头、长度、校验、帧尾查找，不要按固定偏移读取。

## 2. 电池帧 `0x74`

- 帧长：**16 字节**
- 发送频率：**4 Hz**（每 250 ms 一帧）
- 字节序：**大端**
- 数据来源：STM32 的 PA3（USART2 RX，125000 8N1）读取库仑计后转发

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | uint8 | 帧头 | 固定 `0x74` |
| 1 | 1 | uint8 | flags | `bit0=1` 库仑计在线、数据有效；`bit0=0` 离线，其余位保留为 0 |
| 2 | 2 | uint16 | voltage | 电压，大端；固件字段名为 `voltage_mv` |
| 4 | 4 | int32 | current | 电流，大端，有符号 32 位；由库仑计原始值直接转换 |
| 8 | 4 | uint32 | capacity | 剩余容量，大端；库仑计原始值 |
| 12 | 1 | uint8 | percent | 电量百分比，`0 ~ 100` |
| 13 | 1 | uint8 | reserved | 保留，固定 `0x00` |
| 14 | 1 | uint8 | BCC | 校验：`XOR(byte[0..13])` |
| 15 | 1 | uint8 | 帧尾 | 固定 `0x7D` |

### 校验算法

```c
uint8_t bcc = 0;
for (int i = 0; i < 14; i++) {
    bcc ^= frame[i];
}
/* 正确条件：bcc == frame[14] 且 frame[15] == 0x7D */
```

### 离线行为

STM32 即使没有收到库仑计数据，仍会每 250 ms 发送一帧：

- `flags = 0x00`
- `voltage = 0`
- `current = 0`
- `capacity = 0`
- `percent = 0`
- 校验和帧尾仍然正常

上位机应优先判断 `flags bit0`，为 0 时不要显示/使用旧数据。

### 单位说明

- `voltage`：固件字段名为 `voltage_mv`，但库仑计原始例程未标注单位；上位机可先按原始整数显示，确认量纲后再换算（例如原始值 `2324`）。
- `current` / `capacity`：当前固件没有做额外单位换算，直接透传库仑计原始值；库仑计原始协议本身也只定义了原始值。若上位机要按 mA / mAh 或充放电正负显示，需要和库仑计实际型号/量程再确认一次。
- `current` 字段按 4 字节有符号大端解析，但固件当前由库仑计 24 位原始值直接转成 32 位，未做符号扩展/换算；如接入后发现放电时出现特别大的正数，应按库仑计原始协议补做符号处理。

## 3. 示例

实测一帧：

```text
74 01 09 14 00 00 00 A0 00 00 2C 07 38 00 DB 7D
```

解析结果：

| 字段 | 值 |
|---|---|
| 帧头 | `0x74` |
| flags | `0x01`（在线） |
| voltage | `0x0914` = 2324 |
| current | `0x000000A0` = 160 |
| capacity | `0x00002C07` = 11271 |
| percent | `0x38` = 56 |
| reserved | `0x00` |
| BCC | `0xDB` |
| 帧尾 | `0x7D` |

## 4. 最小解析代码

```python
def parse_battery_frame(buf: bytes):
    if len(buf) != 16:
        return None
    if buf[0] != 0x74 or buf[15] != 0x7D:
        return None

    bcc = 0
    for b in buf[:14]:
        bcc ^= b
    if bcc != buf[14]:
        return None

    return {
        "online": bool(buf[1] & 0x01),
        "voltage": int.from_bytes(buf[2:4], "big"),
        "current": int.from_bytes(buf[4:8], "big", signed=True),
        "capacity": int.from_bytes(buf[8:12], "big"),
        "percent": buf[12],
    }
```

串口接收时可以先在缓冲区中查找 `0x74`，取其后 16 字节，按上面的条件校验；不匹配则丢弃当前字节继续向后找。

## 5. 上位机模式切换与心跳

上位机模式切换和心跳协议已单独整理到 [MODE_HEARTBEAT.md](MODE_HEARTBEAT.md)。
