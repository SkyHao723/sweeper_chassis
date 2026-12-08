#!/bin/bash
# 底盘遥控服务 (TB01 底盘主控 V2)
#   用法: bash start.sh [串口] [网页端口]
#   默认: /dev/zhizen_chassis + 8010
set -u
DIR=/home/smart/v2_web
PORT=${1:-/dev/zhizen_chassis}
WEBPORT=${2:-8010}

cd "$DIR" || { echo "目录不存在: $DIR"; exit 1; }
if [ ! -e "$PORT" ]; then
  echo "!! 串口 $PORT 不存在; 现在有:"; ls /dev/ttyACM* /dev/ttyUSB* /dev/zhizen_chassis 2>/dev/null
  exit 1
fi

pkill -f 'v2_web.py' 2>/dev/null
sleep 0.5
setsid nohup python3 v2_web.py --port "$PORT" --web-port "$WEBPORT" --host 0.0.0.0 \
  > "$DIR/web.log" 2>&1 < /dev/null &
sleep 1.2

if pgrep -f 'v2_web.py' > /dev/null; then
  echo "已启动:"
  pgrep -af 'v2_web.py'
  echo "网页: http://$(hostname -I | awk '{print $1}'):$WEBPORT"
  tail -3 "$DIR/web.log"
else
  echo "!! 启动失败, 日志:"; tail -20 "$DIR/web.log"
  exit 1
fi
