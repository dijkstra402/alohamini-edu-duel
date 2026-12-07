#!/usr/bin/env bash
# 端侧独立硬件急停兜底脚本：不依赖博弈引擎，直接并发禁用本机 arbiter + bridge 并向对端广播急停
set -euo pipefail

ONBOARD_DIR="${ONBOARD_DIR:-/home/pi5/alohamini-duel-onboard}"
# shellcheck source=/dev/null
[ -f "$ONBOARD_DIR/config.env" ] && source "$ONBOARD_DIR/config.env"
PI_PASS="${PI_PASS:-123456}"
STACK_NAME="alohamini-duel-onboard"

# 1. 立刻向对端广播 5 帧 UDP 急停信号（reason 注明来源：systemd 停服务/重启/关机 或 面板/手动）
if [ -n "${SERVICE_RESULT:-}" ]; then  # 仅 systemd ExecStop/ExecStopPost 会设置（面板经 systemd-run 启动也不会有）
  ESTOP_REASON="${1:-$(hostname) 服务停止/重启/关机(systemd ExecStop)}"
else
  ESTOP_REASON="${1:-$(hostname) 本地急停脚本(触屏面板或手动)}"
fi
python3 - "${ROBOT_ID:-sword_a}" "${DEFAULT_PEER_IP:-}" "${DUEL_UDP_PORT:-5595}" "$ESTOP_REASON" << 'PY' >/dev/null 2>&1 || true
import json, socket, sys
rid, peer, port, reason = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
raw = json.dumps({"t": "estop", "rid": rid, "reason": reason}, ensure_ascii=False).encode()
for _ in range(5):
    if peer:
        try: s.sendto(raw, (peer, port))
        except OSError: pass
    try: s.sendto(raw, ("255.255.255.255", port))
    except OSError: pass
s.close()
PY

# 2. 在本机控制容器内直接下发零速并并发禁用 arbiter + bridge
echo "$PI_PASS" | sudo -S true >/dev/null 2>&1
if [ "$(sudo docker inspect -f '{{.State.Running}}' "$STACK_NAME" 2>/dev/null || echo false)" = "true" ]; then
  sudo docker exec "$STACK_NAME" bash -lc '
    source /opt/ros/humble/setup.bash
    python3 - << "PY"
import time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool
rclpy.init(); n = Node("onboard_estop_cli")
p1 = n.create_publisher(Twist, "/cmd_vel_duel", 1)
p2 = n.create_publisher(Twist, "/cmd_vel", 1)
c1 = n.create_client(SetBool, "/alohamini_duel_base/command_enable")
c2 = n.create_client(SetBool, "/alohamini_lerobot_bridge/command_enable")
z = Twist(); req = SetBool.Request(data=False)
f1 = f2 = None
t0 = time.monotonic()
while time.monotonic() - t0 < 2.0:
    p1.publish(z); p2.publish(z)
    if f1 is None and c1.service_is_ready(): f1 = c1.call_async(req)
    if f2 is None and c2.service_is_ready(): f2 = c2.call_async(req)
    rclpy.spin_once(n, timeout_sec=0.02)
    if f1 is not None and f1.done() and f2 is not None and f2.done():
        break
n.destroy_node(); rclpy.shutdown()
PY
  ' >/dev/null 2>&1 || true
fi
