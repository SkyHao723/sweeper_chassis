"""底盘主控 V2 上行遥测帧监视器。

两种用法：

1) 板子 USB 插在电脑上（CH343P 虚拟串口）——实时解读 32 字节遥测帧：
       python tools/v2_monitor.py --port COM15
       python tools/v2_monitor.py --port COM15 --seconds 5

2) 板子没插 USB（只有 DAPLink）——直接从 RAM 里把"最后发出的一帧"读出来。
   前提是固件里 telemetry.c 留了 s_last_frame 快照，且带 .map 文件：
       python tools/v2_monitor.py --ram

帧格式见 firmware/stm32-chassis-v2/user/telemetry.h。
"""
import argparse
import glob
import os
import re
import subprocess
import sys
import time

FRAME_SIZE = 32
HEAD = 0x7E
TAIL = 0x7D
VERSION = 1

MODE_NAMES = {0: "HOST", 1: "RC", 2: "PUSH"}

MAP_CANDIDATES = [
    r"firmware/stm32-chassis-v2/Listings/chassis-v2/chassis-v2.map",
]

OPENOCD_CANDIDATES = [
    r"D:\program\xpack-openocd-0.12.0-7\bin\openocd.exe",
]


def i16(frame, offset):
    value = (frame[offset] << 8) | frame[offset + 1]
    return value - 0x10000 if value >= 0x8000 else value


def u16(frame, offset):
    return (frame[offset] << 8) | frame[offset + 1]


def xor_bcc(data):
    value = 0
    for byte in data:
        value ^= byte
    return value


def decode(frame):
    """解析一帧，返回 dict；帧不合法返回 None。"""
    if len(frame) != FRAME_SIZE:
        return None
    if frame[0] != HEAD or frame[31] != TAIL:
        return None
    if xor_bcc(frame[:30]) != frame[30]:
        return None

    flags = frame[1]
    acc = [i16(frame, 7), i16(frame, 9), i16(frame, 11)]
    gyro = [i16(frame, 13), i16(frame, 15), i16(frame, 17)]

    return {
        "imu_ok": bool(flags & 0x01),
        "aht_ok": bool(flags & 0x02),
        "mode": frame[2],
        "mode_name": MODE_NAMES.get(frame[2], "?"),
        "vx_mm_s": i16(frame, 3),
        "wz_mrad_s": i16(frame, 5),
        "acc_g": [value / 1000.0 for value in acc],
        "gyro_dps": [value / 10.0 for value in gyro],
        "imu_temp_c": i16(frame, 19) / 100.0,
        "rh_percent": u16(frame, 21) / 100.0,
        "aht_temp_c": i16(frame, 23) / 100.0,
        "tick_ms": u16(frame, 25),
        "rx_count": frame[27],
        "rj_count": frame[28],
        "version": frame[29],
        "raw": bytes(frame).hex(),
    }


def format_line(info):
    return (
        "mode=%-4s imu=%s aht=%s "
        "acc[g]=(%6.3f %6.3f %6.3f) gyro[dps]=(%6.2f %6.2f %6.2f) "
        "T_imu=%5.2fC RH=%5.2f%% T_aht=%5.2fC "
        "v_cmd=(%4d,%5d) tick=%5d rx=%-3d rj=%-3d"
        % (
            info["mode_name"],
            "OK" if info["imu_ok"] else "--",
            "OK" if info["aht_ok"] else "--",
            info["acc_g"][0],
            info["acc_g"][1],
            info["acc_g"][2],
            info["gyro_dps"][0],
            info["gyro_dps"][1],
            info["gyro_dps"][2],
            info["imu_temp_c"],
            info["rh_percent"],
            info["aht_temp_c"],
            info["vx_mm_s"],
            info["wz_mrad_s"],
            info["tick_ms"],
            info["rx_count"],
            info["rj_count"],
        )
    )


# ----------------------------- 遥控上行帧 (0x79, 19 字节) -----------------------------

RC_HEAD = 0x79
RC_SIZE = 19
RC_BUTTONS = [(0x01, "A"), (0x02, "B"), (0x04, "X"), (0x08, "Y"),
              (0x10, "LB"), (0x20, "RB"), (0x40, "Back"), (0x80, "Start")]
RC_HATS = ["-", "U", "UR", "R", "DR", "D", "DL", "L", "UL"]


def decode_rc(frame):
    """19 字节: 79 | flags | 15 字节 HID 原始数据 | BCC | 7D"""
    if len(frame) != RC_SIZE:
        return None
    if frame[0] != RC_HEAD or frame[18] != TAIL:
        return None
    if xor_bcc(frame[:17]) != frame[17]:
        return None
    flags = frame[1]
    hid = frame[2:17]
    buttons = hid[11]
    names = [n for bit, n in RC_BUTTONS if buttons & bit]
    hat = (hid[12] >> 2) & 0x0F
    return {
        "flags": flags,
        "online": bool(flags & 0x01),
        "changed": bool(flags & 0x02),
        "x": hid[1] | (hid[2] << 8),
        "y": hid[3] | (hid[4] << 8),
        "rx": hid[5] | (hid[6] << 8),
        "ry": hid[7] | (hid[8] << 8),
        "z": hid[9] | (hid[10] << 8),
        "buttons": buttons,
        "button_names": names,
        "hat": hat,
        "hat_name": RC_HATS[hat] if hat < len(RC_HATS) else "?",
        "raw": bytes(hid).hex(),
    }


def format_rc(info):
    return ("[rc ] online=%d changed=%d X=%5d Y=%5d Rx=%5d Ry=%5d Z=%5d hat=%s btn=%s"
            % (info["online"], info["changed"], info["x"], info["y"],
               info["rx"], info["ry"], info["z"],
               info["hat_name"], "+".join(info["button_names"]) or "-"))


# ----------------------------- 电机上行帧 (0x7C, 24 字节) -----------------------------

MOTOR_HEAD = 0x7C
MOTOR_SIZE = 24


def decode_motor(frame):
    """24 字节: 7C | flags | tgt L/R | act L/R | tq L/R | err L/R | MOS L/R | coil L/R | tx | fb | BCC | 7D

    所有 omega 与扭矩都是 int16 大端, 放大 100 倍。
    """
    if len(frame) != MOTOR_SIZE:
        return None
    if frame[0] != MOTOR_HEAD or frame[23] != TAIL:
        return None
    if xor_bcc(frame[:22]) != frame[22]:
        return None
    flags = frame[1]
    return {
        "flags": flags,
        "l_online": bool(flags & 0x01),
        "r_online": bool(flags & 0x02),
        "l_enabled": bool(flags & 0x04),
        "r_enabled": bool(flags & 0x08),
        "can_fail": bool(flags & 0x10),
        "push_mode": bool(flags & 0x20),
        "target_omega": [i16(frame, 2) / 100.0, i16(frame, 4) / 100.0],
        "actual_omega": [i16(frame, 6) / 100.0, i16(frame, 8) / 100.0],
        "torque": [i16(frame, 10) / 100.0, i16(frame, 12) / 100.0],
        "err": [frame[14], frame[15]],
        "mos_temp": [frame[16], frame[17]],
        "coil_temp": [frame[18], frame[19]],
        "tx_fail": frame[20],
        "fb_count": frame[21],
        "raw": bytes(frame).hex(),
    }


def format_motor(info):
    return ("[mot] L %s%s tgt=%6.2f act=%6.2f tq=%6.2f err=%d %dC | "
            "R %s%s tgt=%6.2f act=%6.2f tq=%6.2f err=%d %dC | txfail=%d fb=%d%s"
            % ("on" if info["l_online"] else "--", "E" if info["l_enabled"] else "-",
               info["target_omega"][0], info["actual_omega"][0], info["torque"][0],
               info["err"][0], info["mos_temp"][0],
               "on" if info["r_online"] else "--", "E" if info["r_enabled"] else "-",
               info["target_omega"][1], info["actual_omega"][1], info["torque"][1],
               info["err"][1], info["mos_temp"][1],
               info["tx_fail"], info["fb_count"],
               " PUSH" if info["push_mode"] else ""))


# ----------------------------- 液位上行帧 (0x76, 20 字节) -----------------------------

LEVEL_HEAD = 0x76
LEVEL_SIZE = 20
LEVEL_STATUS = ["ABSENT", "OPEN", "UNDER", "OK", "OVER", "OFFLINE"]


def decode_level(frame):
    """20 字节: 76 | flags | uv L/R | mV L/R | uA L/R | status L/R | pct L/R | BCC | 7D

    ch0 = I2C 地址较小的那颗 INA226。电流 uA/1000 = mA, 4mA=0% 20mA=100%。
    """
    if len(frame) != LEVEL_SIZE:
        return None
    if frame[0] != LEVEL_HEAD or frame[19] != TAIL:
        return None
    if xor_bcc(frame[:18]) != frame[18]:
        return None
    flags = frame[1]
    return {
        "flags": flags,
        "present": [bool(flags & 0x01), bool(flags & 0x02)],
        "id_ok": [bool(flags & 0x04), bool(flags & 0x08)],
        "in_range": [bool(flags & 0x10), bool(flags & 0x20)],
        "shunt_uv": [i16(frame, 2), i16(frame, 4)],
        "bus_mv": [u16(frame, 6), u16(frame, 8)],
        "current_ua": [i16(frame, 10), i16(frame, 12)],
        "status": [frame[14], frame[15]],
        "percent": [frame[16], frame[17]],
        "raw": bytes(frame).hex(),
    }


def format_level(info):
    parts = []
    for ch in range(2):
        if not info["present"][ch]:
            parts.append("ch%d --" % ch)
            continue
        st = LEVEL_STATUS[info["status"][ch]] if info["status"][ch] < 6 else "?"
        parts.append("ch%d %s I=%7.3fmA %3d%% bus=%5.2fV %5duV %-6s%s"
                     % (ch, "idOK" if info["id_ok"][ch] else "id?-",
                        info["current_ua"][ch] / 1000.0, info["percent"][ch],
                        info["bus_mv"][ch] / 1000.0, info["shunt_uv"][ch], st,
                        "" if info["in_range"][ch] else " !"))
    return "[lvl] " + " | ".join(parts)


# ----------------------------- MOS 输出上行帧 (0x75, 5 字节) -----------------------------

MOS_HEAD = 0x75
MOS_SIZE = 5


def decode_mos(frame):
    """5 字节: 75 | state(bit0=A/PA2, bit1=B/PA4) | 因链路超时自动关断的次数 | BCC | 7D"""
    if len(frame) != MOS_SIZE:
        return None
    if frame[0] != MOS_HEAD or frame[4] != TAIL:
        return None
    if xor_bcc(frame[:3]) != frame[3]:
        return None
    return {
        "state": frame[1],
        "a": bool(frame[1] & 0x01),
        "b": bool(frame[1] & 0x02),
        "timeouts": frame[2],
        "raw": bytes(frame).hex(),
    }


def format_mos(info):
    return "[mos] A=%s B=%s 超时关断 %d 次" % (
        "开" if info["a"] else "关", "开" if info["b"] else "关", info["timeouts"])


# ----------------------------- 串口实时 -----------------------------


def run_serial(port, baud, seconds):
    try:
        import serial  # pyserial
    except ImportError:
        sys.exit("需要 pyserial: pip install pyserial")

    deadline = None if seconds <= 0 else time.time() + seconds
    buffer = bytearray()
    frames = 0
    rc_frames = 0
    motor_frames = 0
    level_frames = 0
    mos_frames = 0
    bad = 0
    last_rc = None
    last_mos = None
    last_motor_print = 0.0
    last_level_print = 0.0

    with serial.Serial(port, baud, timeout=0.2) as link:
        print("串口 %s @%d, 按 Ctrl-C 结束" % (port, baud))
        while True:
            if deadline is not None and time.time() > deadline:
                break
            chunk = link.read(64)
            if chunk:
                buffer.extend(chunk)

            # 五种帧都要认: 0x7E 遥测(32B) / 0x7C 电机(24B) / 0x79 遥控(19B) / 0x76 液位(20B) / 0x75 MOS(5B)
            while True:
                if not buffer:
                    break
                head = buffer[0]
                if head == HEAD:
                    need = FRAME_SIZE
                    decoder = decode
                elif head == MOTOR_HEAD:
                    need = MOTOR_SIZE
                    decoder = decode_motor
                elif head == RC_HEAD:
                    need = RC_SIZE
                    decoder = decode_rc
                elif head == LEVEL_HEAD:
                    need = LEVEL_SIZE
                    decoder = decode_level
                elif head == MOS_HEAD:
                    need = MOS_SIZE
                    decoder = decode_mos
                else:
                    bad += 1
                    del buffer[:1]
                    continue
                if len(buffer) < need:
                    break
                candidate = buffer[:need]
                info = decoder(candidate)
                if info is None:
                    bad += 1
                    del buffer[:1]
                    continue
                del buffer[:need]
                if head == HEAD:
                    frames += 1
                    print("[%6.2fs] %s" % (time.time() % 1000, format_line(info)))
                elif head == MOTOR_HEAD:
                    motor_frames += 1
                    now = time.time()
                    # 20Hz 太密, 每秒打一行就够看趋势
                    if (now - last_motor_print) >= 1.0:
                        last_motor_print = now
                        print("[%6.2fs] %s" % (now % 1000, format_motor(info)))
                elif head == LEVEL_HEAD:
                    level_frames += 1
                    now = time.time()
                    if (now - last_level_print) >= 1.0:
                        last_level_print = now
                        print("[%6.2fs] %s" % (now % 1000, format_level(info)))
                elif head == MOS_HEAD:
                    mos_frames += 1
                    line = format_mos(info)
                    if line != last_mos:      # 5 Hz 太密, 状态变了才打
                        last_mos = line
                        print("[%6.2fs] %s" % (time.time() % 1000, line))
                else:
                    rc_frames += 1
                    line = format_rc(info)
                    if line != last_rc:
                        last_rc = line
                        print("[%6.2fs] %s" % (time.time() % 1000, line))

    print("")
    print("共 %d 帧遥测, %d 帧电机, %d 帧遥控, %d 帧液位, %d 帧 MOS, 丢弃 %d 字节组"
          % (frames, motor_frames, rc_frames, level_frames, mos_frames, bad))
    return 0


# ----------------------------- RAM 快照 -----------------------------


def find_map():
    for path in MAP_CANDIDATES:
        if os.path.exists(path):
            return path
    hits = glob.glob("**/chassis-v2.map", recursive=True)
    return hits[0] if hits else None


def symbol_address(map_path, symbol):
    pattern = re.compile(r"^\s+%s\s+0x([0-9a-fA-F]+)" % re.escape(symbol))
    with open(map_path, "r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            match = pattern.match(line)
            if match:
                return int(match.group(1), 16)
    return None


def find_openocd():
    for path in OPENOCD_CANDIDATES:
        if os.path.exists(path):
            return path
    return "openocd"


def read_ram(address, size):
    dump = os.path.join(os.environ.get("TEMP", "."), "v2_monitor_ram.bin")
    if os.path.exists(dump):
        os.remove(dump)
    command = [
        find_openocd(),
        "-f",
        "interface/cmsis-dap.cfg",
        "-f",
        "target/stm32f1x.cfg",
        "-c",
        "adapter speed 500",
        "-c",
        "init",
        "-c",
        "halt",
        "-c",
        "dump_image {%s} 0x%08X %d" % (dump, address, size),
        "-c",
        "shutdown",
    ]
    result = subprocess.run(command, capture_output=True, text=True)
    if not os.path.exists(dump):
        sys.stderr.write(result.stdout)
        sys.stderr.write(result.stderr)
        sys.exit("dump_image 失败")
    with open(dump, "rb") as fh:
        return fh.read()


def run_ram():
    map_path = find_map()
    if not map_path:
        sys.exit("找不到 chassis-v2.map，先编译一次工程")
    address = symbol_address(map_path, "s_last_frame")
    if address is None:
        sys.exit("map 里没有 s_last_frame（固件太旧？）")

    print("map   : %s" % map_path)
    print("frame : 0x%08X (32 B)" % address)
    data = read_ram(address, FRAME_SIZE)
    print("raw   : %s" % data.hex())

    info = decode(data)
    if info is None:
        sys.exit("这一帧校验不过（可能还没发过帧，或固件版本不匹配）")
    print(format_line(info))
    print("version=%d" % info["version"])
    return 0


def main():
    parser = argparse.ArgumentParser(description="底盘 V2 遥测监视器")
    parser.add_argument("--port", help="串口，如 COM15")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=0, help="0 = 一直跑")
    parser.add_argument("--ram", action="store_true", help="从 RAM 读最后发出的一帧")
    args = parser.parse_args()

    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    if args.ram:
        return run_ram()
    if not args.port:
        parser.error("要么给 --port，要么用 --ram")
    return run_serial(args.port, args.baud, args.seconds)


if __name__ == "__main__":
    sys.exit(main())
