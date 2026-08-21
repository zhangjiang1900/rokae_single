#!/usr/bin/env bash
# kill.sh —— 专门清理 bridge_node 占用的进程和端口
#
# bridge_node 绑定的端口（"Address already in use / Errno 98" 的根源）：
#   TCP 5001  Flask_Socket_Server
#   TCP 5002  QT_Socket_Server
#   UDP 5015  UDP-VR 接收口
# （5003/9998 只是 sendto 目标，不 bind，无需释放）
#
# 用法: bash kill.sh   或   ./kill.sh

set -uo pipefail

TCP_PORTS=(5001 5002)
UDP_PORTS=(5015)

echo "[kill] 1) 杀掉 bridge_node 进程（无论来自 ~/rokae 还是 ~/rokae_single）"
# 用可执行文件路径匹配；pkill 默认不会杀自己，所以脚本安全
if pkill -f "lib/bridge/bridge_node"; then
  echo "      已发送 SIGTERM 给 bridge_node"
else
  echo "      没有正在运行的 bridge_node"
fi

# 给优雅退出一点时间，没退干净再 SIGKILL
sleep 1
if pgrep -f "lib/bridge/bridge_node" >/dev/null; then
  echo "      仍有残留，强制 SIGKILL"
  pkill -9 -f "lib/bridge/bridge_node" || true
  sleep 0.5
fi

echo "[kill] 2) 释放残留端口（针对孤儿 socket 的兜底）"
for p in "${TCP_PORTS[@]}"; do
  if fuser -k "${p}/tcp" 2>/dev/null; then echo "      释放 tcp/$p"; else echo "      tcp/$p 空闲"; fi
done
for p in "${UDP_PORTS[@]}"; do
  if fuser -k "${p}/udp" 2>/dev/null; then echo "      释放 udp/$p"; else echo "      udp/$p 空闲"; fi
done

sleep 0.3

echo "[kill] 3) 复查"
fail=0
for p in "${TCP_PORTS[@]}"; do
  if ss -tlnp 2>/dev/null | grep -qE "[:.]${p}\b"; then
    echo "      ⚠ tcp/$p 仍被占用:"; ss -tlnp 2>/dev/null | grep -E "[:.]${p}\b"; fail=1
  else
    echo "      ✓ tcp/$p 已释放"
  fi
done
for p in "${UDP_PORTS[@]}"; do
  if ss -ulnp 2>/dev/null | grep -qE "[:.]${p}\b"; then
    echo "      ⚠ udp/$p 仍被占用:"; ss -ulnp 2>/dev/null | grep -E "[:.]${p}\b"; fail=1
  else
    echo "      ✓ udp/$p 已释放"
  fi
done

if [ "$fail" -eq 0 ]; then
  echo "[kill] done —— 现在可以重新 ros2 run bridge bridge_node"
else
  echo "[kill] 仍有端口被占用，请检查上面 ⚠ 行（可能是非 bridge 进程占用）"
  exit 1
fi
