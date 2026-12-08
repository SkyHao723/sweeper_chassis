#!/bin/bash
# 停底盘遥控服务
pkill -f 'v2_web.py' 2>/dev/null && echo "已停止 v2_web.py" || echo "没有在跑"
sleep 0.3
pgrep -af 'v2_web.py' || true
