# 底盘遥控服务（TB01 底盘主控 V2 / 网页遥控）

## 是什么

`tools/v2_web.py` 是一个单文件网页遥控/监视服务：串口直连底盘主控（CH343P 调试口），
浏览网页就能看到板子全部状态，并用鼠标/触屏/键盘遥控底盘。

![面板](v2-remote-panel.png)

## 一、它显示什么

| 卡片 | 内容 |
|---|---|
| 顶部徽章 | 当前模式（HOST 蓝 / RC 绿 / PUSH 橙，与板上 RGB 灯同色）+ 遥测帧率 |
| IMU | 三轴加速度(g)、三轴角速度(°/s)、合加速度、倾角、IMU 温度 |
| 温湿度 | AHT20 温度、湿度、状态 |
| 速度指令 | 当前下发的 vx(mm/s) / wz(mrad/s)、上位机命令数、被拒数（非 HOST 模式）、固件计时 |
| 电机 | 左右轮在线/使能、目标 ω 与**实际 ω**、扭矩、ERR 码、MOS/线圈温度、CAN 发送失败/反馈帧计数 |
| 遥控手柄 | CH554G 转发的手柄 15 字节解码：摇杆、扳机差、十字键、按钮 |
| 链路 | 串口、遥测帧率/帧数、遥控帧数、重同步字节、程序版本、错误 |
| 遥控（控制区） | 指令值/年龄、看门狗自动停次数、模式切换、最大速度滑条、按住式方向按钮、停车 |

## 二、怎么遥控（安全语义：按住才走）

底盘的固件是**命令锁存**语义：收到一条速度帧就一直按这条跑，不会自己停。
所以遥控服务必须自己兜底，这是设计核心：

1. **按住才走**：方向按钮（或键盘 `W/A/S/D`、方向键）按下时，网页每 **100 ms** 重发一次速度指令；
   松手、移出按钮、切走页面、窗口失焦 → **立刻发 0**。
2. **服务端死人开关（dead-man switch）**：串口线程旁有独立看门狗线程，
   距上次指令超过 **0.6 s** 没收到新的 → **服务端自己发 0 停车**，并在页面记一次"看门狗自动停"。
   所以浏览器崩溃、Wi-Fi 掉线、笔记本合盖，底盘最多再跑 0.6 s。
3. **停车按钮**：清空所有按键状态 + 发 0（红色）。
4. 模式：`HOST` 才接受速度帧；`RC` 用手柄；`PUSH` 会发失能帧、电机可自由推行（切回来要 1~2 s 重新使能）。

**注意**：网页是"点对点"直连，服务进程本身挂了（不是网页挂）就没有任何东西在发指令了，
此时固件会保持最后一条指令 —— 所以实际部署请用 `start.sh` 里的 `setsid nohup`（或 systemd），
不要让服务随手被杀掉。

## 三、部署（以 RK3576 主机 192.168.5.20 为例）

主机上备用目录 `/home/smart/v2_web/`：

```
v2_web.py            # 服务本体
v2_monitor.py        # 帧解码库（被 v2_web 导入，必须放同目录）
v2_service_start.sh  # 启动（可传串口/端口）
v2_service_stop.sh   # 停止
```

拷贝：

```powershell
# Windows 侧（本仓库根目录）
python tools/rsh.py 192.168.5.20 123456 --put tools/v2_web.py            /home/smart/v2_web/v2_web.py
python tools/rsh.py 192.168.5.20 123456 --put tools/v2_monitor.py        /home/smart/v2_web/v2_monitor.py
python tools/rsh.py 192.168.5.20 123456 --put tools/v2_service_start.sh  /home/smart/v2_web/v2_service_start.sh
python tools/rsh.py 192.168.5.20 123456 --put tools/v2_service_stop.sh   /home/smart/v2_web/v2_service_stop.sh
```

启动：

```bash
cd /home/smart/v2_web
sed -i 's/\r$//' *.py *.sh      # 从 Windows 传过去的文件可能带 CRLF
chmod +x *.sh
bash v2_service_start.sh                        # 默认 /dev/zhizen_chassis + 8010
bash v2_service_start.sh /dev/ttyACM0 8010      # 也可以显式指定
bash v2_service_stop.sh
```

看到 `网页: http://<ip>:8010` 即可访问。日志在 `/home/smart/v2_web/web.log`。

> 串口软链：这台主机有 udev 规则把 `1a86:55d3`（CH343P）软链成 `/dev/zhizen_chassis`；
> 通用叫法就是 `/dev/ttyACM0`。别的机器上用实际设备名。

## 四、自测过什么

在 192.168.5.20 的真机上（板子接着达妙电机、CAN 通）：

| 项目 | 结果 |
|---|---|
| 遥测/电机帧 | 20 Hz、`bad_bytes=0`、两轮 `在线·使能`、`err=1` |
| 发 1 mm/s（目标 ω 仅 ±0.01 rad/s，肉眼不动） | 0x7C 帧目标变成 ±0.01，符合预期 |
| 之后 0.6 s 不再发指令 | 看门狗自动发 0：`自动停 1 次`、目标 ω 回 0 ✓ |
| 显式停车 | `自动停` 计数 +1、指令 0 ✓ |

离线单元测试（不需要真板子）：

```bash
cd tools
python -c "import v2_web"   # 语法
# 用一个假串口验证看门狗：set_cmd → 0.6 s 后自动 stop；持续 keepalive 不触发
```

## 五、排错

| 现象 | 原因/处理 |
|---|---|
| `打开串口失败` | 设备名不对 / 被 `v2_monitor.py` 或别的进程占着：`fuser -v /dev/ttyACM0` |
| 页面一直"遥测 -- Hz" | 只收不发：板子没在跑 v2 固件、或串口 TX/RX 接反（板载 CH343P 侧曾出现过 RXD 虚焊） |
| 电机卡片全是"离线" | 底盘 CAN 没接/没上电/缺终端电阻；看"CAN 发送失败"是否在猛涨 |
| 按了方向键不走 | 看模式徽章是不是 `HOST`；`被拒（模式不对）` 一直涨说明被固件拒收 |
| 走一下就停 | 服务端看门狗的 0.6 s 在起作用：确认页面没失焦、浏览器没省电休眠；按住按钮期间网页必须一直发（100 ms/次） |
