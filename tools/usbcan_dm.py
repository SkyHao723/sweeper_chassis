#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 USB-CAN 直接读写达妙 DM 驱动器参数寄存器（只发参数帧，不发控制帧，电机不会动）。

协议:
  写参数: 0x7FF 标准帧 [CANID_L, CANID_H, 0x55, RID, value(uint32 小端)]
  读参数: 0x7FF 标准帧 [CANID_L, CANID_H, 0x33, RID, 0, 0, 0, 0]
  回帧:   驱动器 MST_ID (右轮 1 号=0x11, 左轮 2 号=0x12)
          [CANID_L, CANID_H, 0x33或0x55, RID, value(uint32 小端)]

常用:
  python tools/usbcan_dm.py --list
  python tools/usbcan_dm.py -i slcan -c COM5
  python tools/usbcan_dm.py -i canalystii -c 0 --set-timeout-ms 200
  python tools/usbcan_dm.py -i gs_usb -c 0 --write 0x09=4000

注意:
  - CAN 1 Mbps，总线两端 120Ω 终端。
  - 测试时最好让 STM32 断电或从 CAN 总线断开，避免它每 20ms 的控制帧和参数回帧混在一起。
  - 驱动器寄存器写在 RAM 中，掉电丢失（TIMEOUT 由 STM32 固件每次启动重写）。
"""
from __future__ import annotations

import argparse
import struct
import sys
import time

try:
    import can
except Exception as exc:  # pragma: no cover
    print(f"需要 python-can: {exc}")
    raise SystemExit(2)


# RID 语义（达妙 DM-H65 说明书 V1.2 参数表）: (rid, 名称, 类型, 中文说明)
REGISTERS = [
    (0x0D, "hw_ver", "ascii", "硬件版本"),
    (0x0E, "sw_ver", "ascii", "软件版本号"),
    (0x24, "sub_ver", "u32", "子版本号"),
    (0x25, "Boot_ver", "u32", "Boot 版本号"),
    (0x09, "TIMEOUT", "u32", "通讯超时(50us 计数, 0=关闭)"),
    (0x0A, "ctrl_mode", "u32", "控制模式(1=MIT, 3=速度)"),
    (0x23, "can_br", "u32", "CAN 波特率代码"),
    (0x07, "MST_ID", "u32", "反馈帧 ID"),
    (0x08, "ESC_ID", "u32", "接收帧 ID(CAN ID)"),
    (0x04, "ACC", "float", "加速度 Krad/s^2"),
    (0x05, "DEC", "float", "减速度 Krad/s^2"),
    (0x06, "MAX_SPD", "float", "限速 rad/s"),
    (0x15, "PMAX", "float", "位置映射幅值"),
    (0x16, "VMAX", "float", "速度映射幅值"),
    (0x17, "TMAX", "float", "力矩映射幅值"),
]
REG_BY_RID = {r[0]: r for r in REGISTERS}
READ_RIDS = [0x09, 0x0A, 0x07, 0x08]
# 电机实物编号: 1号板=右轮, 2号板=左轮（见 can_dm.h）
MOTORS = {1: "1号(右轮)", 2: "2号(左轮)"}
MST_FOR_CAN_ID = {1: 0x11, 2: 0x12}


def decode(rid: int, raw: bytes) -> str:
    u = struct.unpack("<I", raw)[0]
    f = struct.unpack("<f", raw)[0]
    asc = "".join(chr(b) if 32 <= b < 127 else "." for b in raw)
    reg = REG_BY_RID.get(rid)
    if reg:
        kind = reg[2]
        if kind == "float":
            return f"{f:.6g}   (raw {raw.hex(' ')})"
        if kind == "u32":
            extra = ""
            if rid == 0x09:
                extra = f"   = {u * 50 / 1000:g} ms"
            return f"{u}   (0x{u:08X}){extra}   ascii={asc!r}"
        return f"ascii={asc!r}   (0x{u:08X})"
    return f"0x{u:08X}  float={f:.6g}  ascii={asc!r}"


def build_frame(can_id: int, cmd: int, rid: int, value: int = 0) -> bytes:
    d = bytearray(8)
    d[0] = can_id & 0xFF
    d[1] = (can_id >> 8) & 0xFF
    d[2] = cmd
    d[3] = rid & 0xFF
    if cmd == 0x55:
        d[4:8] = struct.pack("<I", value & 0xFFFFFFFF)
    return bytes(d)


def wait_reply(bus: can.BusABC, can_id: int, rid: int, cmd: int,
               timeout: float) -> bytes | None:
    """等待某个电机某个 RID 的参数回帧；忽略普通反馈帧和其它参数帧。"""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        msg = bus.recv(timeout=max(0.0, end - time.monotonic()))
        if msg is None:
            break
        if msg.is_extended_id or len(msg.data) < 8:
            continue
        d = bytes(msg.data)
        if d[0] != (can_id & 0xFF) or d[1] != ((can_id >> 8) & 0xFF):
            continue
        if d[2] != cmd or d[3] != (rid & 0xFF):
            continue
        # 参数回帧走电机的 MST_ID（0x7FF 上是请求帧，不能当应答，否则适配器
        # 的本地回显会被误判成值全 0 的成功应答）
        if msg.arbitration_id != MST_FOR_CAN_ID.get(can_id, -1):
            continue
        return d[4:8]
    return None


def do_read(bus: can.BusABC, can_id: int, rid: int, timeout: float,
            retries: int = 3) -> bytes | None:
    for _ in range(retries):
        frame = can.Message(arbitration_id=0x7FF, is_extended_id=False,
                            data=build_frame(can_id, 0x33, rid))
        bus.send(frame)
        raw = wait_reply(bus, can_id, rid, 0x33, timeout)
        if raw is not None:
            return raw
    return None


def do_write(bus: can.BusABC, can_id: int, rid: int, value: int,
             timeout: float, retries: int = 3) -> bytes | None:
    for _ in range(retries):
        frame = can.Message(arbitration_id=0x7FF, is_extended_id=False,
                            data=build_frame(can_id, 0x55, rid, value))
        bus.send(frame)
        raw = wait_reply(bus, can_id, rid, 0x55, timeout)
        if raw is not None:
            return raw
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description="USB-CAN 读写达妙 DM 驱动器参数")
    ap.add_argument("--list", action="store_true", help="列出 python-can 检测到的适配器配置后退出")
    ap.add_argument("-i", "--interface", default=None,
                    help="python-can 接口: slcan / canalystii / gs_usb / pcan / usb2can ...")
    ap.add_argument("-c", "--channel", default=None, help="通道/串口，如 COM5、0、PCAN_USBBUS1")
    ap.add_argument("-b", "--bitrate", type=int, default=1_000_000, help="CAN 波特率，默认 1 Mbps")
    ap.add_argument("--timeout", type=float, default=0.25, help="单次等待回帧秒数")
    ap.add_argument("--rid", action="append", default=None, help="读取的 RID（可重复），默认读 0x09/0x0A/0x07/0x08")
    ap.add_argument("--write", action="append", default=[], metavar="RID=VALUE",
                    help="写寄存器，如 --write 0x0A=3；值按 uint32 处理")
    ap.add_argument("--set-timeout-ms", type=int, default=None,
                    help="写 TIMEOUT 寄存器为 N ms（0=关闭），换算为 N*20 个 50us 计数")
    args = ap.parse_args()

    if args.list:
        try:
            configs = can.detect_available_configs()
        except Exception as exc:
            print(f"检测失败: {exc}")
            return 1
        if not configs:
            print("python-can 没有检测到可用适配器配置（可能需要手动指定 interface/channel）")
            return 0
        for cfg in configs:
            print(cfg)
        return 0

    if not args.interface or args.channel is None:
        ap.error("需要 --interface 和 --channel（先用 --list 查看）")

    writes: list[tuple[int, int]] = []
    for item in args.write:
        try:
            k, v = item.split("=", 1)
            writes.append((int(k, 0), int(v, 0)))
        except ValueError:
            ap.error(f"--write 格式应为 RID=VALUE: {item}")
    if args.set_timeout_ms is not None:
        if args.set_timeout_ms < 0:
            ap.error("--set-timeout-ms 不能为负")
        writes.append((0x09, (args.set_timeout_ms * 20) & 0xFFFFFFFF))

    try:
        bus = can.Bus(interface=args.interface, channel=args.channel,
                      bitrate=args.bitrate, receive_own_messages=False)
    except Exception as exc:
        print(f"打开 {args.interface}:{args.channel} 失败: {exc}")
        print("可用配置：")
        try:
            for cfg in can.detect_available_configs():
                print(" ", cfg)
        except Exception:
            pass
        return 2

    try:
        rids = [int(x, 0) for x in args.rid] if args.rid else READ_RIDS
        # 清掉上电残留帧，避免把旧回帧当成本次请求的应答
        while bus.recv(timeout=0.01) is not None:
            pass

        if writes:
            print("== 写参数 ==")
            for rid, value in writes:
                name = REG_BY_RID.get(rid, (0, f"RID0x{rid:02X}", "", ""))[1]
                for can_id, motor_name in MOTORS.items():
                    raw = do_write(bus, can_id, rid, value, args.timeout)
                    if raw is None:
                        print(f"  {motor_name} {name} (0x{rid:02X}) <- 0x{value & 0xFFFFFFFF:08X}: 无应答")
                    else:
                        echoed = struct.unpack("<I", raw)[0]
                        ok = "OK" if echoed == (value & 0xFFFFFFFF) else "值不一致"
                        print(f"  {motor_name} {name} (0x{rid:02X}) <- 0x{value & 0xFFFFFFFF:08X}: "
                              f"{ok} ({decode(rid, raw)})")
                    time.sleep(0.03)

        print("== 读参数 ==")
        for can_id, motor_name in MOTORS.items():
            print(f"[{motor_name} CAN_ID={can_id}]")
            for rid in rids:
                name = REG_BY_RID.get(rid, (0, f"RID0x{rid:02X}", "", ""))[1]
                raw = do_read(bus, can_id, rid, args.timeout)
                if raw is None:
                    print(f"  {name:8s} (0x{rid:02X}) = 无应答")
                else:
                    print(f"  {name:8s} (0x{rid:02X}) = {decode(rid, raw)}")
                time.sleep(0.02)
    finally:
        bus.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
