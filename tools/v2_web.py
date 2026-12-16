"""底盘主控 V2 网页监视/控制面板（单文件，只用标准库 + pyserial）。

把板子调试口（CH343P，如 COM18）上的上行帧解出来展示在网页上：
  - 0x7E 32 字节遥测帧：模式 / IMU 加速度陀螺 / 温湿度 / 速度指令 / 计数
  - 0x79 19 字节遥控帧：CH554G 转发的手柄 15 字节原始报告
  - 0x75  5 字节 MOS 输出帧：PA2(INA)/PA4(INB) 两路输出状态 + 超时关断次数

还能从网页下发：
  - 切模式（0x7A func=0x02：HOST / RC / PUSH）
  - HOST 模式下的速度指令（0x7B 11 字节速度帧）
  - 停车
  - 两路 MOS 输出开关（0x7A func=0x01：开 / 关 / 翻转 / 点动；带 1.5 s 租约喂狗）

用法：
    python tools/v2_web.py --port COM18
    python tools/v2_web.py --port COM18 --web-port 8010
然后浏览器打开 http://127.0.0.1:8010

注意：串口是独占的，跑这个脚本时不要同时跑 v2_monitor.py。
"""
import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

import v2_monitor as mon

MODE_NAMES = mon.MODE_NAMES
MODE_LED = {0: "#2b6cff", 1: "#20c060", 2: "#ff8a00"}   # 与板上 LED 颜色一致: 蓝/绿/橙

# 死人开关: 网页每 100 ms 发一次速度指令; 超过这个时间没收到就自动发 0
CMD_TIMEOUT_S = 0.60

# MOS 输出: 网页每次操作(和 400 ms 心跳)续这么久的"人还在"租约;
# 租约内服务端每 100 ms 发一帧空功能帧喂固件的 1 s 看门狗, 过期就停 -> 固件自动全关
MOS_LEASE_S = 1.5


# ----------------------------- 串口 & 帧解析 -----------------------------


class BoardLink:
    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.lock = threading.Lock()
        self.ser = None
        self.stop_evt = threading.Event()
        self.buffer = bytearray()

        self.telemetry = None          # 最近一帧遥测的解码结果
        self.motor = None              # 最近一帧电机状态 (0x7C) 的解码结果
        self.rc = None                 # 最近一帧遥控的解码结果
        self.mos = None                # 最近一帧 MOS 输出状态 (0x75) 的解码结果
        self.telemetry_count = 0
        self.motor_count = 0
        self.rc_count = 0
        self.mos_count = 0
        self.bad_bytes = 0
        self.tel_ts = 0.0
        self.motor_ts = 0.0
        self.rc_ts = 0.0
        self.mos_ts = 0.0
        self.started = time.time()
        self.error = ""

        # ---- MOS 两路输出的"人还在"租约 ----
        # 固件有 1 s 链路看门狗: 输出开着时上位机必须不停地发合法帧。
        # 网页每 400 ms 调一次 /api/mos/keepalive 续租约; 租约有效期间服务端每
        # 100 ms 发一帧空功能帧(7A 01 00 ...)喂狗 —— 这帧不改状态, 不动车速。
        # 页面关了 / 断网 -> 租约 1.5 s 后过期 -> 停止喂狗 -> 固件 1 s 后自动全关。
        self.mos_lease = 0.0           # 租约到期时间 (time.time())
        self.mos_ka_count = 0
        self.mos_ka_last = 0.0

        # ---- 死人开关 (dead-man switch) ----
        # 固件是"命令锁存"语义: 发一条速度就一直跑。所以这里必须兜底:
        # 上位机每隔 CMD_KEEPALIVE_S 内必须再发一次指令, 否则服务端自动发 0。
        self.cmd = (0, 0)              # 最近一次下发的速度指令 (mm/s, mrad/s)
        self.cmd_ts = 0.0              # 最近一次收到指令的时间
        self.cmd_source = "-"
        self.auto_stops = 0            # 自动停车次数
        self.last_auto_stop = ""

        self._tel_hist = []            # (时间, 累计帧数) 用来算帧率

    # ---- 打开串口, 起读线程 + 看门狗线程 ----
    def start(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._watchdog, daemon=True).start()
        threading.Thread(target=self._mos_pump, daemon=True).start()

    # ---- 指令 ----
    def set_cmd(self, vx_mm_s, wz_mrad_s=0, source="web"):
        """记下指令并下发; 看门狗据此判断"上位机还活着"。"""
        ok = self.send(self.frame_speed(vx_mm_s, wz_mrad_s))
        with self.lock:
            self.cmd = (int(vx_mm_s), int(wz_mrad_s))
            self.cmd_ts = time.time()
            self.cmd_source = source
        return ok

    def stop_cmd(self, reason="stop"):
        ok = self.send(self.frame_speed(0, 0))
        with self.lock:
            self.cmd = (0, 0)
            self.cmd_ts = time.time()
            self.cmd_source = reason
            self.auto_stops += 1
            self.last_auto_stop = reason
        return ok

    def _watchdog(self):
        """超过 CMD_TIMEOUT_S 没收到新指令 -> 自动发 0 停车。"""
        while not self.stop_evt.is_set():
            time.sleep(0.05)
            with self.lock:
                vx, wz = self.cmd
                age = time.time() - self.cmd_ts
                need_stop = (vx != 0 or wz != 0) and age > CMD_TIMEOUT_S
            if need_stop:
                self.stop_cmd("watchdog %.1fs 没收到指令" % age)
                with self.lock:
                    self.error = ""   # 只是自动停, 不是串口错误

    def _reader(self):
        while not self.stop_evt.is_set():
            try:
                chunk = self.ser.read(256)
            except Exception as exc:      # 串口被拔 / 驱动异常
                with self.lock:
                    self.error = str(exc)
                break
            if not chunk:
                continue
            self.buffer.extend(chunk)
            self._pump()

    def _pump(self):
        while True:
            if not self.buffer:
                return
            head = self.buffer[0]
            if head == mon.HEAD:
                need, decoder = mon.FRAME_SIZE, mon.decode
            elif head == mon.MOTOR_HEAD:
                need, decoder = mon.MOTOR_SIZE, mon.decode_motor
            elif head == mon.RC_HEAD:
                need, decoder = mon.RC_SIZE, mon.decode_rc
            elif head == mon.LEVEL_HEAD:
                need, decoder = mon.LEVEL_SIZE, mon.decode_level
            elif head == mon.MOS_HEAD:
                need, decoder = mon.MOS_SIZE, mon.decode_mos
            else:
                with self.lock:
                    self.bad_bytes += 1
                del self.buffer[:1]
                continue
            if len(self.buffer) < need:
                return
            info = decoder(bytes(self.buffer[:need]))
            if info is None:
                with self.lock:
                    self.bad_bytes += 1
                del self.buffer[:1]
                continue
            del self.buffer[:need]
            now = time.time()
            with self.lock:
                if head == mon.HEAD:
                    self.telemetry = info
                    self.telemetry_count += 1
                    self.tel_ts = now
                    self._tel_hist.append((now, self.telemetry_count))
                    while len(self._tel_hist) > 100:
                        self._tel_hist.pop(0)
                elif head == mon.MOTOR_HEAD:
                    self.motor = info
                    self.motor_count += 1
                    self.motor_ts = now
                elif head == mon.MOS_HEAD:
                    self.mos = info
                    self.mos_count += 1
                    self.mos_ts = now
                else:
                    self.rc = info
                    self.rc_count += 1
                    self.rc_ts = now

    # ---- 下行 ----
    def send(self, data):
        if self.ser is None:
            return False
        try:
            self.ser.write(data)
            return True
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
            return False

    def frame_speed(self, vx_mm_s, wz_mrad_s=0):
        vx = int(max(-32768, min(32767, vx_mm_s)))
        wz = int(max(-32768, min(32767, wz_mrad_s)))
        body = bytes([0x7B, 0x00, 0x00,
                      (vx >> 8) & 0xFF, vx & 0xFF,
                      0x00, 0x00,
                      (wz >> 8) & 0xFF, wz & 0xFF])
        return body + bytes([mon.xor_bcc(body), 0x7D])

    def frame_set_mode(self, mode):
        body = bytes([0x7A, 0x02, mode & 0xFF, 0, 0, 0])
        return body + bytes([mon.xor_bcc(body), 0x7D])

    def frame_mos(self, mask, action):
        """功能帧 0x7A func=0x01: mask bit0=A/PA2 bit1=B/PA4, action 见 mos.h"""
        body = bytes([0x7A, 0x01, int(mask) & 0xFF, int(action) & 0xFF, 0, 0])
        return body + bytes([mon.xor_bcc(body), 0x7D])

    # ---- MOS 两路输出 (PA2=INA, PA4=INB -> TC4427A -> 两个低边 MOS) ----
    def set_mos(self, mask, action, source="web"):
        """action: 0 关 / 1 开 / 2 翻转 / >=3 点动 (action*10 ms 后固件自动关)"""
        mask = int(mask) & 0x03
        action = int(action) & 0xFF
        if mask == 0:
            return False
        ok = self.send(self.frame_mos(mask, action))
        with self.lock:
            if action == 0:
                self.mos_lease = 0.0          # 关了就不用再喂狗
            else:
                self.mos_lease = time.time() + MOS_LEASE_S
        return ok

    def mos_keepalive(self):
        """网页每 400 ms 续一次租约 (页面上还显示有输出开着时)。"""
        with self.lock:
            self.mos_lease = time.time() + MOS_LEASE_S
        return True

    def _mos_pump(self):
        """有输出开着且租约有效 -> 每 100 ms 发一帧空功能帧, 喂固件的 1 s 看门狗。

        mask=0 的 0x7A 01 帧固件不当作任何动作(不改状态、不动车速), 但算"链路还活着"。
        """
        while not self.stop_evt.is_set():
            time.sleep(0.05)
            now = time.time()
            with self.lock:
                lease = self.mos_lease
                state = self.mos["state"] if self.mos else 0
            if state == 0 or lease <= now:
                continue
            if (now - self.mos_ka_last) < 0.10:
                continue
            self.mos_ka_last = now
            self.send(self.frame_mos(0x00, 0x00))
            with self.lock:
                self.mos_ka_count += 1

    # ---- 对外快照 ----
    def snapshot(self):
        with self.lock:
            tel = dict(self.telemetry) if self.telemetry else None
            mot = dict(self.motor) if self.motor else None
            rc = dict(self.rc) if self.rc else None
            mos = dict(self.mos) if self.mos else None
            if tel is not None:
                tel.pop("raw", None)
            if mot is not None:
                mot.pop("raw", None)
            if rc is not None:
                rc.pop("raw", None)
            if mos is not None:
                mos.pop("raw", None)

            hist = list(self._tel_hist)
            hz = 0.0
            if len(hist) >= 2:
                span = hist[-1][0] - hist[0][0]
                if span > 0.5:
                    hz = (hist[-1][1] - hist[0][1]) / span
            age_tel = (time.time() - self.tel_ts) if self.tel_ts else None
            age_mot = (time.time() - self.motor_ts) if self.motor_ts else None
            age_rc = (time.time() - self.rc_ts) if self.rc_ts else None
            age_mos = (time.time() - self.mos_ts) if self.mos_ts else None

            return {
                "ok": True,
                "port": self.port,
                "uptime_s": round(time.time() - self.started, 1),
                "telemetry": tel,
                "motor": mot,
                "rc": rc,
                "mos": mos,
                "link": {
                    "telemetry_frames": self.telemetry_count,
                    "motor_frames": self.motor_count,
                    "rc_frames": self.rc_count,
                    "mos_frames": self.mos_count,
                    "telemetry_hz": round(hz, 1),
                    "bad_bytes": self.bad_bytes,
                    "telemetry_age_s": None if age_tel is None else round(age_tel, 2),
                    "motor_age_s": None if age_mot is None else round(age_mot, 2),
                    "rc_age_s": None if age_rc is None else round(age_rc, 2),
                    "mos_age_s": None if age_mos is None else round(age_mos, 2),
                    "mos_keepalives": self.mos_ka_count,
                    "mos_lease_s": round(max(0.0, self.mos_lease - time.time()), 2),
                    "error": self.error,
                },
                "cmd": {
                    "vx_mm_s": self.cmd[0],
                    "wz_mrad_s": self.cmd[1],
                    "age_s": round(time.time() - self.cmd_ts, 2) if self.cmd_ts else None,
                    "source": self.cmd_source,
                    "auto_stops": self.auto_stops,
                    "last_auto_stop": self.last_auto_stop,
                    "timeout_s": CMD_TIMEOUT_S,
                },
                "mode_names": MODE_NAMES,
                "mode_led": MODE_LED,
            }


# ----------------------------- 网页 -----------------------------

PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>TB01 底盘主控 V2</title>
<style>
:root{--bg:#0f1216;--card:#171c22;--line:#242c35;--fg:#e7edf3;--dim:#8b98a5;--ok:#20c060;--bad:#e04a4a}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.5 -apple-system,"Segoe UI",Roboto,"Microsoft YaHei",sans-serif}
header{display:flex;align-items:center;gap:14px;padding:14px 20px;border-bottom:1px solid var(--line);position:sticky;top:0;background:var(--bg);z-index:5}
h1{font-size:16px;margin:0;font-weight:600;letter-spacing:.5px}
#mode{font-weight:700;font-size:18px;padding:4px 14px;border-radius:8px;background:#222;color:#fff}
.wrap{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px;padding:16px 20px 40px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px}
.card h2{font-size:12px;margin:0 0 10px;color:var(--dim);font-weight:600;letter-spacing:1px;text-transform:uppercase}
.row{display:flex;justify-content:space-between;align-items:baseline;padding:3px 0}
.k{color:var(--dim)}
.v{font-variant-numeric:tabular-nums;font-family:ui-monospace,Consolas,monospace}
.big{font-size:26px;font-weight:700}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;background:var(--bad);margin-right:7px;vertical-align:middle}
.dot.on{background:var(--ok)}
.bar{position:relative;height:8px;background:#0b0e12;border-radius:4px;overflow:hidden;margin:4px 0 8px}
.bar>i{position:absolute;top:0;bottom:0;left:50%;width:2px;background:#4a5563}
.bar>b{position:absolute;top:0;bottom:0;background:#3b82f6;border-radius:4px}
button{background:#1f2731;color:var(--fg);border:1px solid var(--line);border-radius:9px;padding:9px 14px;font-size:13px;cursor:pointer;margin:0 6px 6px 0}
button:hover{background:#27313d}
button.on{background:#2b6cff;border-color:#2b6cff}
button.stop{background:#8c1d1d;border-color:#a52a2a}
button.hold{width:100%;padding:16px 8px;font-size:16px;touch-action:none;user-select:none}
button.hold.on{background:#1f6b3a;border-color:#2ea55c}
.pad{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px;margin-bottom:6px}
.pad button{margin:0}
input[type=range]{vertical-align:middle;accent-color:#2b6cff}
small{color:var(--dim)}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;text-align:center}
.grid3 div{background:#0b0e12;border-radius:8px;padding:8px 4px}
.grid3 b{display:block;font-size:17px;font-variant-numeric:tabular-nums}
.grid3 span{color:var(--dim);font-size:11px}
</style>
</head>
<body>
<header>
  <h1>TB01 底盘主控 V2</h1>
  <span id="mode" style="background:#222">--</span>
  <small id="link">连接中…</small>
</header>

<div class="wrap">
  <div class="card">
    <h2>IMU（ICM-42670-P）</h2>
    <div class="grid3" id="acc"></div>
    <div style="height:10px"></div>
    <div class="grid3" id="gyro"></div>
    <div style="height:10px"></div>
    <div class="row"><span class="k">加速度</span><span class="v" id="accmag">--</span></div>
    <div class="row"><span class="k">倾角</span><span class="v" id="tilt">--</span></div>
    <div class="row"><span class="k">IMU 温度</span><span class="v" id="timu">--</span></div>
  </div>

  <div class="card">
    <h2>温湿度（AHT20）</h2>
    <div class="row"><span class="k">温度</span><span class="v big" id="taht">--</span></div>
    <div class="row"><span class="k">湿度</span><span class="v big" id="rh">--</span></div>
    <div class="row"><span class="k">状态</span><span class="v" id="ahtok">--</span></div>
  </div>

  <div class="card">
    <h2>速度指令（mm/s, mrad/s）</h2>
    <div class="row"><span class="k">vx</span><span class="v big" id="vx">--</span></div>
    <div class="row"><span class="k">wz</span><span class="v" id="wz">--</span></div>
    <div class="row"><span class="k">上位机命令数</span><span class="v" id="rx">--</span></div>
    <div class="row"><span class="k">被拒（模式不对）</span><span class="v" id="rj">--</span></div>
    <div class="row"><span class="k">固件计时</span><span class="v" id="tick">--</span></div>
  </div>

  <div class="card">
    <h2>电机（达妙 DM-H65, CAN 1Mbps）</h2>
    <div class="row"><span class="k"><span id="lmot" class="dot"></span>左轮 ID2</span><span class="v" id="ml">--</span></div>
    <div class="row"><span class="k">左 目标/实际 ω</span><span class="v" id="mlw">--</span></div>
    <div class="row"><span class="k">左 扭矩 / ERR / 温度</span><span class="v" id="mlt">--</span></div>
    <div class="row"><span class="k"><span id="rmot" class="dot"></span>右轮 ID1</span><span class="v" id="mr">--</span></div>
    <div class="row"><span class="k">右 目标/实际 ω</span><span class="v" id="mrw">--</span></div>
    <div class="row"><span class="k">右 扭矩 / ERR / 温度</span><span class="v" id="mrt">--</span></div>
    <div class="row"><span class="k">CAN 发送失败 / 反馈帧</span><span class="v" id="mcan">--</span></div>
  </div>

  <div class="card">
    <h2>遥控手柄（CH554G）</h2>
    <div class="row"><span class="k"><span id="rcdot" class="dot"></span>在线</span><span class="v" id="rconline">--</span></div>
    <div class="row"><span class="k">左摇杆 X</span><span class="v" id="rcx">--</span></div>
    <div class="bar"><i></i><b id="rcxbar" style="width:0%;left:50%"></b></div>
    <div class="row"><span class="k">左摇杆 Y</span><span class="v" id="rcy">--</span></div>
    <div class="bar"><i></i><b id="rcybar" style="width:0%;left:50%"></b></div>
    <div class="row"><span class="k">Z（扳机差）</span><span class="v" id="rcz">--</span></div>
    <div class="row"><span class="k">十字键</span><span class="v" id="rchat">--</span></div>
    <div class="row"><span class="k">按钮</span><span class="v" id="rcbtn">--</span></div>
  </div>

  <div class="card">
    <h2>MOS 输出（PA2=INA / PA4=INB → TC4427A）</h2>
    <div class="row"><span class="k"><span id="mosdota" class="dot"></span>A 路 PA2</span><span class="v" id="mosa">--</span></div>
    <div class="row"><span class="k"><span id="mosdotb" class="dot"></span>B 路 PA4</span><span class="v" id="mosb">--</span></div>
    <div style="height:6px"></div>
    <div class="pad">
      <button data-mos="1-1">A 开</button>
      <button data-mos="1-0">A 关</button>
      <button data-mos="1-2">A 翻转</button>
    </div>
    <div class="pad">
      <button data-mos="2-1">B 开</button>
      <button data-mos="2-0">B 关</button>
      <button data-mos="2-2">B 翻转</button>
    </div>
    <div class="pad" style="grid-template-columns:1fr 1fr">
      <button data-mos="3-1">两路开</button>
      <button class="stop" data-mos="3-0">两路全关</button>
    </div>
    <div class="row"><span class="k">点动（自动关）</span><span class="v">
      <button data-mos="1-50" style="padding:4px 8px">A 0.5s</button>
      <button data-mos="2-50" style="padding:4px 8px">B 0.5s</button></span></div>
    <div class="row"><span class="k">超时自动关断</span><span class="v" id="mosto">--</span></div>
    <div class="row"><span class="k">喂狗帧 / 租约</span><span class="v" id="moska">--</span></div>
    <small>输出开着时网页每 0.4 s 续租约、服务端每 0.1 s 喂狗；关掉网页或断网 1 s 后固件自动全关。</small>
  </div>

  <div class="card">
    <h2>链路</h2>
    <div class="row"><span class="k">端口</span><span class="v" id="lport">--</span></div>
    <div class="row"><span class="k">遥测帧率</span><span class="v" id="lhz">--</span></div>
    <div class="row"><span class="k">遥测帧数</span><span class="v" id="lcount">--</span></div>
    <div class="row"><span class="k">遥控帧数</span><span class="v" id="lrc">--</span></div>
    <div class="row"><span class="k">重同步字节</span><span class="v" id="lbad">--</span></div>
    <div class="row"><span class="k">程序版本</span><span class="v" id="lver">--</span></div>
    <div class="row"><span class="k">错误</span><span class="v" id="lerr">--</span></div>
  </div>

  <div class="card">
    <h2>遥控（按住才走 · 松手自动停）</h2>
    <div class="row"><span class="k">指令</span><span class="v" id="cmdtxt">0 / 0</span></div>
    <div class="row"><span class="k">指令年龄</span><span class="v" id="cmdage">--</span></div>
    <div class="row"><span class="k">看门狗自动停</span><span class="v" id="wdstop">0 次</span></div>
    <div style="height:8px"></div>
    <div>
      <button data-mode="0" class="modebtn">HOST（上位机）</button>
      <button data-mode="1" class="modebtn">RC（遥控）</button>
      <button data-mode="2" class="modebtn">PUSH（推行）</button>
    </div>
    <div style="height:8px"></div>
    <div>
      <span class="k">最大速度</span>
      <input type="range" id="spd" min="50" max="500" step="10" value="150" style="width:60%">
      <span class="v" id="spdv">0.15 m/s</span>
    </div>
    <div style="height:8px"></div>
    <div class="pad">
      <button class="hold" data-hold="f">▲ 前进</button>
    </div>
    <div class="pad">
      <button class="hold" data-hold="l">◀ 左转</button>
      <button class="stop" id="stopbtn">停车</button>
      <button class="hold" data-hold="r">右转 ▶</button>
    </div>
    <div class="pad">
      <button class="hold" data-hold="b">▼ 后退</button>
    </div>
    <div style="height:8px"></div>
    <small>
      按住方向按钮（或键盘 <b>W/A/S/D</b>、方向键）才走，松开或断网 <b>0.6 s 内自动停车</b>。<br>
      PUSH 模式会拒收速度指令；切回 HOST 才能动。
    </small>
  </div>
</div>

<script>
const MODE_LED = %MODE_LED%;

function num(v, d) { return (v === null || v === undefined) ? "--" : Number(v).toFixed(d); }
function setText(id, s) { const e = document.getElementById(id); if (e) e.textContent = s; }
function setBar(id, permille) {
  const e = document.getElementById(id);
  const p = Math.max(-1000, Math.min(1000, permille)) / 1000;
  const w = Math.abs(p) * 50;
  e.style.width = w + "%";
  e.style.left = p >= 0 ? "50%" : (50 - w) + "%";
  e.style.background = p >= 0 ? "#3b82f6" : "#c07a20";
}

async function tick() {
  let s;
  try { s = await (await fetch("/api/state", {cache: "no-store"})).json(); }
  catch (e) { setText("link", "连不上服务"); return; }

  const t = s.telemetry, m = s.motor, rc = s.rc, L = s.link;

  // 模式
  const mode = t ? t.mode : null;
  const name = (mode !== null && s.mode_names[mode]) ? s.mode_names[mode] : "--";
  const badge = document.getElementById("mode");
  badge.textContent = name;
  badge.style.background = (mode !== null ? MODE_LED[mode] : "#222") || "#222";
  document.querySelectorAll(".modebtn").forEach(b => {
    b.classList.toggle("on", mode !== null && Number(b.dataset.mode) === mode);
  });

  setText("link", L.error ? ("串口错误: " + L.error) :
    ("遥测 " + L.telemetry_hz + " Hz  ·  " + (L.telemetry_age_s ?? "-") + " s 前"));

  if (t) {
    const acc = t.acc_g, gyro = t.gyro_dps;
    document.getElementById("acc").innerHTML =
      acc.map((v, i) => `<div><b>${num(v, 3)}</b><span>${"XYZ"[i]} (g)</span></div>`).join("");
    document.getElementById("gyro").innerHTML =
      gyro.map((v, i) => `<div><b>${num(v, 1)}</b><span>${"XYZ"[i]} (°/s)</span></div>`).join("");
    const mag = Math.sqrt(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
    setText("accmag", num(mag, 3) + " g");
    const tilt = Math.atan2(Math.hypot(acc[0], acc[1]), acc[2]) * 180 / Math.PI;
    setText("tilt", num(tilt, 2) + " °");
    setText("timu", num(t.imu_temp_c, 2) + " °C");
    setText("taht", num(t.aht_temp_c, 1) + " °C");
    setText("rh", num(t.rh_percent, 1) + " %");
    setText("ahtok", t.aht_ok ? "正常" : "无数据");
    setText("vx", String(t.vx_mm_s));
    setText("wz", String(t.wz_mrad_s));
    setText("rx", String(t.rx_count));
    setText("rj", String(t.rj_count));
    setText("tick", (t.tick_ms / 1000).toFixed(1) + " s");
    setText("lver", "v" + t.version);
  }

  if (rc) {
    document.getElementById("rcdot").className = "dot" + (rc.online ? " on" : "");
    setText("rconline", rc.online ? "在线" : "离线");
    setText("rcx", String(rc.x));
    setText("rcy", String(rc.y));
    setText("rcz", String(rc.z));
    setText("rchat", rc.hat_name);
    setText("rcbtn", (rc.button_names && rc.button_names.length) ? rc.button_names.join("+") : "-");
    setBar("rcxbar", Math.round((rc.x - 32768) / 327.68));
    setBar("rcybar", Math.round((rc.y - 32767) / 327.67));
  } else {
    document.getElementById("rcdot").className = "dot";
    setText("rconline", "还没收到");
  }

  // MOS 两路输出
  const mo = s.mos;
  if (mo) {
    setText("mosa", mo.a ? "开" : "关");
    setText("mosb", mo.b ? "开" : "关");
    document.getElementById("mosdota").className = "dot" + (mo.a ? " on" : "");
    document.getElementById("mosdotb").className = "dot" + (mo.b ? " on" : "");
    setText("mosto", mo.timeouts + " 次");
    setText("moska", L.mos_keepalives + " 帧 · 租约 " +
      (L.mos_lease_s > 0 ? L.mos_lease_s + " s" : "无"));
    mosState = mo.state;
  } else {
    document.getElementById("mosdota").className = "dot";
    document.getElementById("mosdotb").className = "dot";
    setText("mosa", "--");
    setText("mosb", "--");
    mosState = 0;
  }

  if (m) {
    document.getElementById("lmot").className = "dot" + (m.l_online ? " on" : "");
    document.getElementById("rmot").className = "dot" + (m.r_online ? " on" : "");
    setText("ml", (m.l_online ? "在线" : "离线") + (m.l_enabled ? " · 使能" : " · 未使能"));
    setText("mr", (m.r_online ? "在线" : "离线") + (m.r_enabled ? " · 使能" : " · 未使能"));
    setText("mlw", num(m.target_omega[0], 2) + " / " + num(m.actual_omega[0], 2) + " rad/s");
    setText("mrw", num(m.target_omega[1], 2) + " / " + num(m.actual_omega[1], 2) + " rad/s");
    setText("mlt", num(m.torque[0], 2) + " Nm / " + m.err[0] + " / " +
                   m.mos_temp[0] + "°C(线圈 " + m.coil_temp[0] + "°C)");
    setText("mrt", num(m.torque[1], 2) + " Nm / " + m.err[1] + " / " +
                   m.mos_temp[1] + "°C(线圈 " + m.coil_temp[1] + "°C)");
    setText("mcan", m.tx_fail + " / " + m.fb_count + (m.push_mode ? "  ·  PUSH(失能)" : ""));
  } else {
    document.getElementById("lmot").className = "dot";
    document.getElementById("rmot").className = "dot";
    setText("ml", "还没收到 0x7C 帧");
  }

  if (s.cmd) {
    setText("cmdtxt", s.cmd.vx_mm_s + " mm/s / " + s.cmd.wz_mrad_s + " mrad/s  (" + s.cmd.source + ")");
    setText("cmdage", (s.cmd.age_s === null ? "--" : s.cmd.age_s + " s") +
      " / 超时 " + s.cmd.timeout_s + " s");
    setText("wdstop", s.cmd.auto_stops + " 次" +
      (s.cmd.last_auto_stop ? "  ·  最近: " + s.cmd.last_auto_stop : ""));
  }

  setText("lport", s.port);
  setText("lhz", L.telemetry_hz + " Hz");
  setText("lcount", String(L.telemetry_frames));
  setText("lrc", String(L.rc_frames));
  setText("lbad", String(L.bad_bytes));
  setText("lerr", L.error || "-");
}

async function post(url, body) {
  try {
    await fetch(url, {method: "POST", headers: {"Content-Type": "application/json"},
                       body: JSON.stringify(body || {})});
  } catch (e) { /* 下一轮 tick 会把链路状态显示出来 */ }
}

document.querySelectorAll(".modebtn").forEach(b => b.onclick = () => post("/api/mode", {mode: Number(b.dataset.mode)}));

// ---------------- 按住式遥控 + 死人开关 ----------------
// 设计: 只要还按着(按钮/键盘), 每 100 ms 重发一次指令 -> 服务端看门狗续命;
//       松手立刻发 0; 万一浏览器崩了/断网, 服务端 0.6 s 后自己发 0。
const held = new Set();      // 'f' 前 / 'b' 后 / 'l' 左 / 'r' 右
let lastSent = {vx: 0, wz: 0};
let mosState = 0;            // 固件回报的 MOS 输出位图 (bit0=A, bit1=B)
const KEYMAP = {
  "w": "f", "W": "f", "ArrowUp": "f",
  "s": "b", "S": "b", "ArrowDown": "b",
  "a": "l", "A": "l", "ArrowLeft": "l",
  "d": "r", "D": "r", "ArrowRight": "r",
};

function maxSpeed() { return Number(document.getElementById("spd").value); }
function desired() {
  const f = held.has("f"), b = held.has("b"), l = held.has("l"), r = held.has("r");
  let vx = 0, wz = 0;
  const s = maxSpeed();
  if (f && !b) vx = s;
  else if (b && !f) vx = -s;
  if (l && !r) wz = 300;
  else if (r && !l) wz = -300;
  return {vx: Math.round(vx), wz: Math.round(wz)};
}

document.getElementById("spd").oninput = () => {
  setText("spdv", (maxSpeed() / 1000).toFixed(2) + " m/s");
};
setText("spdv", (maxSpeed() / 1000).toFixed(2) + " m/s");

// 方向按钮: 按下开始, 松开/移出/取消 立刻停
document.querySelectorAll(".hold").forEach(btn => {
  const dir = btn.dataset.hold;
  const down = (e) => { e.preventDefault(); held.add(dir); btn.classList.add("on"); };
  const up = (e) => { if (e) e.preventDefault(); held.delete(dir); btn.classList.remove("on"); };
  btn.addEventListener("pointerdown", down);
  btn.addEventListener("pointerup", up);
  btn.addEventListener("pointercancel", up);
  btn.addEventListener("pointerleave", up);
  btn.addEventListener("contextmenu", (e) => e.preventDefault());
});

// 键盘
window.addEventListener("keydown", (e) => {
  const dir = KEYMAP[e.key];
  if (!dir) return;
  e.preventDefault();
  held.add(dir);
  document.querySelectorAll(".hold").forEach(b => { if (b.dataset.hold === dir) b.classList.add("on"); });
});
window.addEventListener("keyup", (e) => {
  const dir = KEYMAP[e.key];
  if (!dir) return;
  e.preventDefault();
  held.delete(dir);
  document.querySelectorAll(".hold").forEach(b => { if (b.dataset.hold === dir) b.classList.remove("on"); });
});
// 切走页面/失焦: 全部松开 (服务端还有看门狗兜底)
function releaseAll() {
  held.clear();
  document.querySelectorAll(".hold").forEach(b => b.classList.remove("on"));
}
window.addEventListener("blur", releaseAll);
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll(); });

document.getElementById("stopbtn").onclick = async () => {
  releaseAll();
  lastSent = {vx: 0, wz: 0};
  await post("/api/stop");
};

// 100 ms 的指令泵
setInterval(async () => {
  const d = desired();
  const moving = (d.vx !== 0 || d.wz !== 0);
  const wasMoving = (lastSent.vx !== 0 || lastSent.wz !== 0);
  if (moving) {
    lastSent = d;
    await post("/api/cmd", {vx: d.vx, wz: d.wz, source: "web"});
  } else if (wasMoving) {
    lastSent = {vx: 0, wz: 0};
    await post("/api/stop");
  }
}, 100);

// ---------------- MOS 两路输出 ----------------
// data-mos="掩码-动作": 掩码 1=A(PA2) 2=B(PA4) 3=两路; 动作 0 关 / 1 开 / 2 翻转 / >=3 点动(×10ms)
document.querySelectorAll("[data-mos]").forEach(b => b.onclick = () => {
  const p = b.dataset.mos.split("-").map(Number);
  post("/api/mos", {mask: p[0], action: p[1]});
});

// 有输出开着时每 400 ms 续租约; 页面关了/断网 -> 服务端停止喂狗 -> 固件 1 s 后自动全关
setInterval(() => { if (mosState) post("/api/mos/keepalive", {}); }, 400);

tick();
setInterval(tick, 200);
</script>
</body>
</html>
"""


# ----------------------------- HTTP 服务 -----------------------------


class Handler(BaseHTTPRequestHandler):
    link = None

    def log_message(self, *args):     # 安静点，不往控制台刷访问日志
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            page = PAGE.replace("%MODE_LED%", json.dumps(MODE_LED))
            self._send(200, page, "text/html; charset=utf-8")
        elif self.path.startswith("/api/state"):
            self._send(200, json.dumps(self.link.snapshot(), ensure_ascii=False))
        else:
            self._send(404, json.dumps({"ok": False, "error": "not found"}))

    def do_POST(self):
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except ValueError:
            body = {}

        if self.path.startswith("/api/mode"):
            mode = int(body.get("mode", 0))
            if mode < 0 or mode > 2:
                self._send(400, json.dumps({"ok": False, "error": "mode 只能是 0/1/2"}))
                return
            ok = self.link.send(self.link.frame_set_mode(mode))
            self._send(200, json.dumps({"ok": ok, "mode": mode}))

        elif self.path.startswith("/api/cmd"):
            vx = int(body.get("vx", 0))
            wz = int(body.get("wz", 0))
            ok = self.link.set_cmd(vx, wz, str(body.get("source", "web")))
            self._send(200, json.dumps({"ok": ok, "vx": vx, "wz": wz}))

        elif self.path.startswith("/api/stop"):
            ok = self.link.stop_cmd("网页停车")
            self._send(200, json.dumps({"ok": ok}))

        elif self.path.startswith("/api/keepalive"):
            # 只续命不下发新指令(当前指令原样重发一次)
            with self.link.lock:
                vx, wz = self.link.cmd
            ok = self.link.set_cmd(vx, wz, "keepalive")
            self._send(200, json.dumps({"ok": ok, "vx": vx, "wz": wz}))

        elif self.path.startswith("/api/mos/keepalive"):
            self.link.mos_keepalive()
            self._send(200, json.dumps({"ok": True}))

        elif self.path.startswith("/api/mos"):
            mask = int(body.get("mask", 0)) & 0x03
            action = int(body.get("action", 0)) & 0xFF
            if mask == 0:
                self._send(400, json.dumps({"ok": False, "error": "mask 至少选一路 (1=A, 2=B, 3=两路)"}))
                return
            ok = self.link.set_mos(mask, action, str(body.get("source", "web")))
            self._send(200, json.dumps({"ok": ok, "mask": mask, "action": action}))

        else:
            self._send(404, json.dumps({"ok": False, "error": "not found"}))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM18", help="板子调试口, 如 COM18")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 则局域网可访问")
    ap.add_argument("--web-port", type=int, default=8010)
    args = ap.parse_args()

    link = BoardLink(args.port, args.baud)
    try:
        link.start()
    except Exception as exc:
        raise SystemExit("打开串口 %s 失败: %s（是不是 v2_monitor.py 还占着？）" % (args.port, exc))

    Handler.link = link
    server = ThreadingHTTPServer((args.host, args.web_port), Handler)
    print("串口 %s @%d  网页 http://%s:%d" % (args.port, args.baud, args.host, args.web_port))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        link.stop_evt.set()
        server.server_close()


if __name__ == "__main__":
    main()
