"""TB01 新底盘 V3 状态网页（简单只读监视）。

只读取开发板 USART1（CH343P 虚拟串口）上的数据，并通过浏览器显示：
  - 0x7E 32 字节遥测帧：模式 / IMU / AHT20 / 速度指令 / 统计
  - 0x7C 24 字节电机帧：左右电机在线、使能、目标/实际转速、扭矩、温度、错误码
  - 0x74 16 字节电池帧：库仑计电压、电流、剩余容量、电量百分比
  - 串口文本日志：USB 手柄状态、[gamepad] 15 字节报告解析结果

用法：
    python tools/v2_status_web.py --port auto
    python tools/v2_status_web.py --port COM33 --web-port 8020
然后在浏览器打开 http://127.0.0.1:8020

注意：串口是独占的。运行本脚本时不要同时运行 v2_monitor.py 或其他打开同一个
COM 口的程序。脚本只读串口，不会向板子发送任何数据。
"""

import argparse
import copy
import json
import re
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial
from serial.tools import list_ports


BAUD_DEFAULT = 115200

MODE_CN = {0: "主机", 1: "遥控", 2: "推行"}
MODE_EN = {0: "HOST", 1: "REMOTE", 2: "PUSH"}
BUTTON_NAMES = ["A", "B", "X", "Y", "LB", "RB", "Back", "Start"]
HAT_NAMES = ["中", "上", "右上", "右", "右下", "下", "左下", "左", "左上"]

FRAME_SPECS = {
    0x7E: (32, "telemetry"),
    0x7C: (24, "motor"),
    0x74: (16, "battery"),
}


def xor_bcc(data):
    value = 0
    for byte in data:
        value ^= byte
    return value


def i16(data, offset):
    return int.from_bytes(data[offset:offset + 2], "big", signed=True)


def u16(data, offset):
    return int.from_bytes(data[offset:offset + 2], "big", signed=False)


def i32(data, offset):
    return int.from_bytes(data[offset:offset + 4], "big", signed=True)


def u32(data, offset):
    return int.from_bytes(data[offset:offset + 4], "big", signed=False)


def find_ch343_port():
    """优先找 CH343/CH343P 对应的串口。"""
    for item in list_ports.comports():
        text = " ".join(
            str(x or "") for x in (item.description, item.product, item.hwid, item.name)
        ).upper()
        if "CH343" in text or "1A86" in text:
            return item.device
    return ""


class StatusParser:
    """解析串口字节流，线程安全地保存最新板子状态。"""

    def __init__(self, port="", baud=BAUD_DEFAULT):
        self.lock = threading.RLock()
        self._buf = bytearray()
        self._rates = {key: deque() for key in FRAME_SPECS}
        self._mono = {
            "telemetry": 0.0,
            "motor": 0.0,
            "battery": 0.0,
            "gamepad": 0.0,
            "usb": 0.0,
        }
        self.state = {
            "link": {
                "port": port,
                "baud": baud,
                "serial_open": False,
                "error": "",
                "telemetry_count": 0,
                "motor_count": 0,
                "battery_count": 0,
                "bad_bytes": 0,
            },
            "telemetry": None,
            "motor": None,
            "battery": None,
            "gamepad": {
                "connected": False,
                "ready": False,
                "report_valid": False,
                "x_raw": None,
                "y_raw": None,
                "rx_raw": None,
                "ry_raw": None,
                "z_raw": None,
                "lx": None,
                "ly": None,
                "rx": None,
                "ry": None,
                "z": None,
                "buttons_mask": 0,
                "buttons": [],
                "ls": None,
                "rs": None,
                "hat": None,
                "frames": 0,
            },
            "usb": {
                "status": "unknown",
                "ep": "",
                "mps": None,
                "poll": None,
            },
            "events": [],
        }

    # ------------------------------ 串口读取状态 ------------------------------

    def set_link(self, **kwargs):
        with self.lock:
            self.state["link"].update(kwargs)

    def _rate_add(self, head, now):
        q = self._rates[head]
        q.append(now)
        while q and q[0] < now - 2.0:
            q.popleft()

    def _rate_get(self, head, now):
        q = self._rates[head]
        while q and q[0] < now - 2.0:
            q.popleft()
        return round(len(q) / 2.0, 1)

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            out = copy.deepcopy(self.state)
            for name in ("telemetry", "motor", "battery", "gamepad", "usb"):
                mono = self._mono.get(name, 0.0)
                out["link"][name + "_age_s"] = (
                    round(now - mono, 2) if mono else None
                )
            out["link"]["telemetry_hz"] = self._rate_get(0x7E, now)
            out["link"]["motor_hz"] = self._rate_get(0x7C, now)
            out["link"]["battery_hz"] = self._rate_get(0x74, now)
            return out

    # ------------------------------ 字节流解析 ------------------------------

    def feed(self, data):
        if not data:
            return
        with self.lock:
            self._buf.extend(data)
            self._process()

    def _process(self):
        buf = self._buf
        while buf:
            head = buf[0]
            if head in FRAME_SPECS:
                need = FRAME_SPECS[head][0]
                if len(buf) < need:
                    return
                frame = bytes(buf[:need])
                if self._decode_frame(frame):
                    del buf[:need]
                else:
                    del buf[:1]
                    self.state["link"]["bad_bytes"] += 1
                continue

            # 文本日志（[usb]、[gamepad] 等），等待一行结束
            if head in (9, 10, 13) or 32 <= head <= 126:
                newline = buf.find(b"\n")
                if newline < 0:
                    if len(buf) > 4096:
                        del buf[:1024]
                    return
                line = bytes(buf[:newline]).decode("ascii", "ignore").strip()
                del buf[:newline + 1]
                if line:
                    self._handle_text(line)
                continue

            del buf[:1]
            self.state["link"]["bad_bytes"] += 1

    def _decode_frame(self, frame):
        head = frame[0]
        if frame[-1] != 0x7D or xor_bcc(frame[:-2]) != frame[-2]:
            return False

        now = time.monotonic()
        if head == 0x7E:
            flags = frame[1]
            mode = frame[2]
            telemetry = {
                "flags": flags,
                "imu_ok": bool(flags & 0x01),
                "aht_ok": bool(flags & 0x02),
                "mode": mode,
                "mode_name": MODE_EN.get(mode, "?"),
                "mode_cn": MODE_CN.get(mode, "未知"),
                "vx_mm_s": i16(frame, 3),
                "wz_mrad_s": i16(frame, 5),
                "acc_mg": [i16(frame, 7), i16(frame, 9), i16(frame, 11)],
                "gyro_0d1dps": [i16(frame, 13), i16(frame, 15), i16(frame, 17)],
                "acc_g": [i16(frame, 7) / 1000.0, i16(frame, 9) / 1000.0, i16(frame, 11) / 1000.0],
                "gyro_dps": [i16(frame, 13) / 10.0, i16(frame, 15) / 10.0, i16(frame, 17) / 10.0],
                "imu_temp_c": i16(frame, 19) / 100.0,
                "rh_percent": u16(frame, 21) / 100.0,
                "aht_temp_c": i16(frame, 23) / 100.0,
                "tick_ms": u16(frame, 25),
                "rx_count": frame[27],
                "rj_count": frame[28],
                "version": frame[29],
                "raw": frame.hex(),
            }
            self.state["telemetry"] = telemetry
            self.state["link"]["telemetry_count"] += 1
            self._mono["telemetry"] = now
            self._rate_add(0x7E, now)
            return True

        if head == 0x7C:
            flags = frame[1]
            motor = {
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
                "raw": frame.hex(),
            }
            self.state["motor"] = motor
            self.state["link"]["motor_count"] += 1
            self._mono["motor"] = now
            self._rate_add(0x7C, now)
            return True

        if head == 0x74:
            battery = {
                "online": bool(frame[1] & 0x01),
                "voltage_mv": u16(frame, 2),
                "current_ma": i32(frame, 4),
                "capacity_mah": u32(frame, 8),
                "percent": frame[12],
                "raw": frame.hex(),
            }
            self.state["battery"] = battery
            self.state["link"]["battery_count"] += 1
            self._mono["battery"] = now
            self._rate_add(0x74, now)
            return True

        return False

    # ------------------------------ 文本日志解析 ------------------------------

    def _handle_text(self, line):
        now = time.monotonic()
        if line.startswith("[gamepad]"):
            match = re.match(
                r"^\[gamepad\] X=(\d+) Y=(\d+) RX=(\d+) RY=(\d+) Z=(\d+) "
                r"BTN=([0-9A-Fa-f]+)(?:\s+LS=(\d+)\s+RS=(\d+))?\s+"
                r"HAT=(\d+)\s+FRAMES=(\d+)",
                line,
            )
            if match:
                x_raw = int(match.group(1))
                y_raw = int(match.group(2))
                rx_raw = int(match.group(3))
                ry_raw = int(match.group(4))
                z_raw = int(match.group(5))
                mask = int(match.group(6), 16)
                ls = int(match.group(7)) if match.group(7) is not None else None
                rs = int(match.group(8)) if match.group(8) is not None else None
                hat = int(match.group(9))
                frames = int(match.group(10))
                gamepad = self.state["gamepad"]
                gamepad.update(
                    {
                        "report_valid": True,
                        "x_raw": x_raw,
                        "y_raw": y_raw,
                        "rx_raw": rx_raw,
                        "ry_raw": ry_raw,
                        "z_raw": z_raw,
                        "lx": x_raw - 32768,
                        "ly": 32767 - y_raw,
                        "rx": rx_raw - 32768,
                        "ry": 32767 - ry_raw,
                        "z": z_raw - 32768,
                        "buttons_mask": mask,
                        "buttons": [
                            name for i, name in enumerate(BUTTON_NAMES) if mask & (1 << i)
                        ],
                        "ls": ls,
                        "rs": rs,
                        "hat": hat,
                        "frames": frames,
                    }
                )
                self._mono["gamepad"] = now
                return
            self._add_event(line)
            return

        if line.startswith("[usb]"):
            self._handle_usb(line, now)
        self._add_event(line)

    def _handle_usb(self, line, now):
        usb = self.state["usb"]
        gamepad = self.state["gamepad"]
        self._mono["usb"] = now

        match = re.match(
            r"^\[usb\] HID ep=0x([0-9A-Fa-f]+) mps=(\d+) poll=(\d+)", line
        )
        if match:
            usb.update(
                {
                    "status": "HID active",
                    "ep": "0x" + match.group(1).upper(),
                    "mps": int(match.group(2)),
                    "poll": int(match.group(3)),
                }
            )
            return

        if line == "[usb] device connected":
            gamepad["connected"] = True
            gamepad["ready"] = False
            gamepad["report_valid"] = False
            usb["status"] = "device connected"
        elif line == "[usb] gamepad class active":
            gamepad["connected"] = True
            gamepad["ready"] = True
            usb["status"] = "class active"
        elif line == "[usb] disconnected":
            gamepad["connected"] = False
            gamepad["ready"] = False
            gamepad["report_valid"] = False
            usb["status"] = "disconnected"
        elif line == "[usb] unrecovered error":
            gamepad["connected"] = False
            gamepad["ready"] = False
            usb["status"] = "unrecovered error"
        elif line == "[usb] host started":
            usb["status"] = "host started"
        elif line in (
            "[usb] host init failed",
            "[usb] register class failed",
            "[usb] host start failed",
            "[usb] no HID interface",
            "[usb] no interrupt IN endpoint",
        ):
            usb["status"] = line[len("[usb] "):]

    def _add_event(self, line):
        events = self.state["events"]
        events.append({"ts": time.time(), "line": line})
        if len(events) > 80:
            del events[:-80]


class BoardLink:
    """后台打开串口并持续喂给 StatusParser；串口断开时自动重试。"""

    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.parser = StatusParser(port if port != "auto" else "", baud)
        self.stop_evt = threading.Event()
        self.thread = None

    def start(self):
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_evt.set()

    def _run(self):
        while not self.stop_evt.is_set():
            port = self.port
            if not port or port.lower() == "auto":
                port = find_ch343_port()
                if not port:
                    self.parser.set_link(
                        serial_open=False,
                        port="auto",
                        error="未找到 CH343 串口，请检查 USB 连接",
                    )
                    self.stop_evt.wait(1.0)
                    continue
            self.parser.set_link(port=port)
            try:
                ser = serial.Serial(port, self.baud, timeout=0.05)
            except Exception as exc:
                self.parser.set_link(serial_open=False, error=str(exc))
                self.stop_evt.wait(1.0)
                continue

            self.parser.set_link(serial_open=True, error="")
            try:
                while not self.stop_evt.is_set():
                    data = ser.read(512)
                    if data:
                        self.parser.feed(data)
            except Exception as exc:
                self.parser.set_link(serial_open=False, error=str(exc))
            finally:
                try:
                    ser.close()
                except Exception:
                    pass
            self.stop_evt.wait(0.5)


PAGE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>TB01 底盘状态</title>
<style>
:root{--bg:#0e1217;--card:#171d25;--line:#26303b;--fg:#e8eef5;--dim:#8d9aa8;--ok:#27c46b;--bad:#ef5350;--warn:#f5a623;--blue:#4b9cff}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.55 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
header{display:flex;gap:10px;align-items:center;flex-wrap:wrap;padding:14px 20px;border-bottom:1px solid var(--line);position:sticky;top:0;background:var(--bg);z-index:5}
h1{font-size:17px;margin:0 10px 0 0;letter-spacing:.5px}
.pill{padding:4px 10px;border-radius:999px;background:#26303b;font-size:12px;white-space:nowrap}
.pill.ok{background:#123d28;color:var(--ok)}
.pill.bad{background:#442020;color:var(--bad)}
.pill.mode{font-weight:700;font-size:14px;background:#234a78}
.dim{color:var(--dim);font-size:12px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(340px,1fr));gap:14px;padding:16px 20px 40px;max-width:1500px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px;min-width:0}
.card.wide{grid-column:1/-1}
.card h2{margin:0 0 10px;color:var(--dim);font-size:12px;text-transform:uppercase;letter-spacing:1.2px;font-weight:600}
.row{display:flex;justify-content:space-between;gap:12px;padding:3px 0;border-bottom:1px dashed #202a34}
.row:last-child{border-bottom:0}
.k{color:var(--dim);white-space:nowrap}
.v{text-align:right;font-variant-numeric:tabular-nums;font-family:ui-monospace,Consolas,monospace;overflow-wrap:anywhere}
.v.ok{color:var(--ok)} .v.bad{color:var(--bad)} .v.warn{color:var(--warn)}
.bar{height:10px;background:#0b0f14;border-radius:5px;overflow:hidden;margin:4px 0 8px}
.bar>b{display:block;height:100%;background:linear-gradient(90deg,#f5a623,#27c46b);width:0}
.chips{display:flex;flex-wrap:wrap;gap:6px;margin:8px 0 10px}
.chip{padding:4px 9px;border-radius:6px;border:1px solid var(--line);color:var(--dim);font-size:12px}
.chip.on{background:#1b4d7a;border-color:#4b9cff;color:#fff;font-weight:600}
.log{max-height:260px;overflow:auto;font:12px/1.5 ui-monospace,Consolas,monospace;color:#b8c4d0;white-space:pre-wrap;word-break:break-all}
.log div{padding:1px 0;border-bottom:1px solid #1d252e}
.two{display:grid;grid-template-columns:1fr 1fr;gap:10px}
@media(max-width:520px){.two{grid-template-columns:1fr}.grid{padding:12px}}
</style>
</head>
<body>
<header>
  <h1>TB01 底盘状态</h1>
  <span id="conn" class="pill">串口</span>
  <span id="mode" class="pill mode">模式 --</span>
  <span id="age" class="dim"></span>
</header>
<main class="grid">
  <section class="card">
    <h2>链路 / 遥测</h2>
    <div id="link-rows"></div>
  </section>
  <section class="card">
    <h2>传感器</h2>
    <div id="sensor-rows"></div>
  </section>
  <section class="card">
    <h2>遥控接收器 / 手柄</h2>
    <div class="chips" id="gp-chips"></div>
    <div id="gp-rows"></div>
  </section>
  <section class="card">
    <h2>电机</h2>
    <div id="motor-rows"></div>
  </section>
  <section class="card">
    <h2>电池</h2>
    <div class="bar"><b id="bat-bar"></b></div>
    <div id="bat-rows"></div>
  </section>
  <section class="card wide">
    <h2>日志（[usb] / [mode] 等）</h2>
    <div class="log" id="log"></div>
  </section>
</main>
<script>
const MODE_CN = {0:"主机", 1:"遥控", 2:"推行"};
const MODE_EN = {0:"HOST", 1:"REMOTE", 2:"PUSH"};
const BUTTONS = ["A","B","X","Y","LB","RB","Back","Start"];
const HATS = ["中","上","右上","右","右下","下","左下","左","左上"];
const $ = id => document.getElementById(id);
const esc = s => String(s).replace(/[&<>"']/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;","\"":"&quot;","'":"&#39;"}[c]));
const fmt = (v, n=2) => (v === null || v === undefined || Number.isNaN(Number(v))) ? "--" : Number(v).toFixed(n);
function rows(id, items) {
  $(id).innerHTML = items.map(([k, v, cls]) =>
    `<div class="row"><span class="k">${esc(k)}</span><span class="v ${cls||""}">${v}</span></div>`
  ).join("");
}
function boolText(v) { return v ? "正常" : "未就绪"; }
function ageText(v) { return (v === null || v === undefined) ? "--" : fmt(v,2) + " s"; }
function pct(v) { return clamp(v / 32768 * 100, -100, 100); }
function fmtStick(v) {
  if (v === null || v === undefined) return "--";
  return `${v} (${fmt(pct(v),1)}%)`;
}
function clamp(v,a,b){return Math.max(a,Math.min(b,v));}
function render(s) {
  const l = s.link;
  $("conn").className = "pill " + (l.serial_open ? "ok" : "bad");
  $("conn").textContent = l.serial_open ? `串口 ${l.port}` : (l.error || "串口未打开");
  const t = s.telemetry;
  if (t) {
    $("mode").textContent = `模式 ${MODE_CN[t.mode] || "?"} ${t.mode_name || ""}`;
    $("mode").className = "pill mode";
    $("age").textContent = `遥测 ${ageText(l.telemetry_age_s)} · tick ${t.tick_ms} ms`;
  } else {
    $("mode").textContent = "模式 --";
    $("age").textContent = "";
  }
  rows("link-rows", [
    ["串口", l.serial_open ? `${l.port} @ ${l.baud}` : esc(l.error || "--")],
    ["遥测 0x7E", l.telemetry_count ? `${l.telemetry_count} 帧 · ${fmt(l.telemetry_hz,1)} Hz` : "等待帧"],
    ["电机 0x7C", l.motor_count ? `${l.motor_count} 帧 · ${fmt(l.motor_hz,1)} Hz` : "等待帧"],
    ["电池 0x74", l.battery_count ? `${l.battery_count} 帧 · ${fmt(l.battery_hz,1)} Hz` : "等待帧"],
    ["更新延迟", ageText(l.telemetry_age_s)],
    ["坏字节", l.bad_bytes],
    ["上位机命令", t ? `RX ${t.rx_count} · 拒绝 ${t.rj_count}` : "--"],
  ]);
  rows("sensor-rows", t ? [
    ["IMU", t.imu_ok ? "正常" : "未就绪", t.imu_ok ? "ok" : "bad"],
    ["AHT20", t.aht_ok ? "正常" : "未就绪", t.aht_ok ? "ok" : "bad"],
    ["加速度 mg", t.acc_mg.map(v => fmt(v,0)).join(" / ")],
    ["加速度 g", t.acc_g.map(v => fmt(v,3)).join(" / ")],
    ["陀螺仪 °/s", t.gyro_dps.map(v => fmt(v,2)).join(" / ")],
    ["IMU 温度", fmt(t.imu_temp_c,2) + " °C"],
    ["湿度", fmt(t.rh_percent,2) + " %RH"],
    ["AHT20 温度", fmt(t.aht_temp_c,2) + " °C"],
    ["速度指令", `vx ${t.vx_mm_s} mm/s · wz ${t.wz_mrad_s} mrad/s`],
  ] : [["传感器", "等待 0x7E 遥测帧"]]);

  const gp = s.gamepad;
  const usb = s.usb;
  const chips = [
    ...BUTTONS.map((name, i) => [name, !!(gp.buttons_mask & (1 << i))]),
    ["LS", gp.ls === 1],
    ["RS", gp.rs === 1],
  ];
  $("gp-chips").innerHTML = chips.map(([name, on]) =>
    `<span class="chip ${on ? "on" : ""}">${name}</span>`
  ).join("");
  rows("gp-rows", [
    ["USB 状态", `${gp.connected ? "已连接" : "未连接"} · ${gp.ready ? "HID 已就绪" : "等待 HID"}`, gp.ready ? "ok" : (gp.connected ? "warn" : "bad")],
    ["USB 详情", usb.status + (usb.ep ? ` · ep ${usb.ep} mps ${usb.mps} poll ${usb.poll}` : "")],
    ["报告", gp.report_valid ? `有效 · ${gp.frames} 帧` : "等待报告"],
    ["手柄数据延迟", ageText(l.gamepad_age_s)],
    ["左摇杆 X/Y", gp.report_valid ? `${fmtStick(gp.lx)} / ${fmtStick(gp.ly)}` : "--"],
    ["右摇杆 X/Y", gp.report_valid ? `${fmtStick(gp.rx)} / ${fmtStick(gp.ry)}` : "--"],
    ["扳机 Z", gp.report_valid ? `raw ${gp.z_raw} · 差值 ${gp.z}` : "--"],
    ["十字键", gp.report_valid ? `${gp.hat} · ${HATS[gp.hat] || "?"}` : "--"],
    ["按键", gp.report_valid ? (gp.buttons.length ? gp.buttons.join(" + ") : "无") : "--"],
    ["原始 X/Y/RX/RY", gp.report_valid ? `${gp.x_raw} / ${gp.y_raw} / ${gp.rx_raw} / ${gp.ry_raw}` : "--"],
  ]);

  const m = s.motor;
  rows("motor-rows", m ? [
    ["左/右在线", `${m.l_online ? "在线" : "离线"} / ${m.r_online ? "在线" : "离线"}`, (m.l_online && m.r_online) ? "ok" : "bad"],
    ["左/右使能", `${m.l_enabled ? "是" : "否"} / ${m.r_enabled ? "是" : "否"}`, (m.l_enabled && m.r_enabled) ? "ok" : "warn"],
    ["目标 omega", m.target_omega.map(v => fmt(v,2)).join(" / ") + " rad/s"],
    ["实际 omega", m.actual_omega.map(v => fmt(v,2)).join(" / ") + " rad/s"],
    ["扭矩", m.torque.map(v => fmt(v,2)).join(" / ") + " Nm"],
    ["ERR", m.err.map(v => "0x" + v.toString(16).padStart(2,"0")).join(" / "), (m.err[0] === 0 && m.err[1] === 0) ? "ok" : "bad"],
    ["MOS 温度", m.mos_temp.join(" / ") + " °C"],
    ["线圈温度", m.coil_temp.join(" / ") + " °C"],
    ["CAN", `${m.can_fail ? "初始化失败" : "正常"} · TX fail ${m.tx_fail} · FB ${m.fb_count}`, m.can_fail ? "bad" : "ok"],
    ["PUSH 模式", m.push_mode ? "是" : "否"],
  ] : [["电机", "等待 0x7C 电机帧"]]);

  const b = s.battery;
  if (b) {
    $("bat-bar").style.width = clamp(b.percent, 0, 100) + "%";
    rows("bat-rows", [
      ["库仑计", b.online ? "在线" : "离线", b.online ? "ok" : "bad"],
      ["电压", fmt(b.voltage_mv / 1000.0, 2) + " V"],
      ["电流", `${b.current_ma} mA`],
      ["剩余容量", `${b.capacity_mah} mAh`],
      ["电量", `${b.percent} %`],
      ["数据延迟", ageText(l.battery_age_s)],
    ]);
  } else {
    $("bat-bar").style.width = "0";
    rows("bat-rows", [["电池", "等待 0x74 电池帧"]]);
  }

  const evs = (s.events || []).slice(-60).reverse();
  $("log").innerHTML = evs.map(e => {
    const t = new Date(e.ts * 1000).toLocaleTimeString();
    return `<div>${esc(t)}  ${esc(e.line)}</div>`;
  }).join("");
}
async function tick() {
  try {
    const r = await fetch("/api/state", {cache: "no-store"});
    render(await r.json());
  } catch (e) {
    $("conn").className = "pill bad";
    $("conn").textContent = "无法连接网页服务";
  }
}
tick();
setInterval(tick, 250);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    link = None

    def log_message(self, fmt, *args):
        return

    def _send(self, status, content, content_type):
        data = content.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            self._send(200, PAGE, "text/html; charset=utf-8")
        elif path == "/api/state":
            data = json.dumps(self.link.parser.snapshot(), ensure_ascii=False)
            self._send(200, data, "application/json; charset=utf-8")
        else:
            self._send(404, "not found", "text/plain; charset=utf-8")


def main():
    parser = argparse.ArgumentParser(description="TB01 底盘状态只读网页")
    parser.add_argument("--port", default="auto", help="串口，如 COM33；默认自动找 CH343")
    parser.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--web-port", type=int, default=8020)
    args = parser.parse_args()

    link = BoardLink(args.port, args.baud)
    link.start()
    Handler.link = link
    server = ThreadingHTTPServer((args.host, args.web_port), Handler)
    print("串口: %s @ %d" % (args.port, args.baud))
    print("网页: http://%s:%d" % (args.host, args.web_port))
    print("按 Ctrl+C 停止")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        server.server_close()


if __name__ == "__main__":
    main()
