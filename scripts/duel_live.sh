#!/usr/bin/env bash
# AlohaMini A/B 双真机「任意位置自动定位 + 一键开打」本地终端总控脚本
# 用法：
#   ./scripts/duel_live.sh                  # 一键开打（6 回合、双臂剑盾联动、自动任意位置定位）
#   ./scripts/duel_live.sh --clashes 8      # 自定义回合数
#   ./scripts/duel_live.sh --no-arms        # 纯底盘模式（不动机械臂）
#   ./scripts/duel_live.sh --status         # 只读检查双车状态与定位匹配率（不动车）
#   ./scripts/duel_live.sh --reloc          # 强制任意位置全图重定位（不动车）
#   ./scripts/duel_live.sh --estop          # 独立急停：立即强制停止双车并关闭 5555 隧道

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
DELIVERY_ROOT="/Users/sml/work/alohamini/击剑博弈/双车联调交付"
FIELD_DIR="$DELIVERY_ROOT/正式场地地图-停稳重扫.XFKS4Z"
BASE_INSTALL="/private/tmp/alohamini-offboard.y8ZCQD/static-humble.t9AXWb/install"
OVERLAY_INSTALL="$DELIVERY_ROOT/M4双真机联调Humble.brTLOA/install"
CALIB_DIR="$DELIVERY_ROOT/B车惯导校准静态预检.E1PmzK/现场配置"
MESH_DIR="$REPO_ROOT/models/alohamini2edu/meshes/visual"
IMAGE="alohamini-duel-p2-check:humble-arm64"
CYCLONE='<CycloneDDS><Domain id="any"><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>16</MaxAutoParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'

SOCK_A="/tmp/alohamini-a-wired/ssh"
SOCK_B="/tmp/alohamini-b-wired/ssh"
PI_A="192.168.10.2"
PI_B="192.168.11.2"
PC_A="192.168.10.1"
PC_B="192.168.11.1"
PI_USER="pi5"
PI_PASS="123456"

# 默认参数
MODE="play"
CLASHES=8
DURATION=85
SPEED=0.22
YAW_SPEED=0.85
BASE_RADIUS=0.48
ARMS_FLAG="--arms"
FORCE_RELOC=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --status)     MODE="status"; shift ;;
    --reloc)      MODE="reloc"; FORCE_RELOC="--force"; shift ;;
    --estop|--stop) MODE="estop"; shift ;;
    --force-reloc) FORCE_RELOC="--force"; shift ;;
    --clashes)    CLASHES="$2"; shift 2 ;;
    --duration)   DURATION="$2"; shift 2 ;;
    --speed)      SPEED="$2"; shift 2 ;;
    --yaw-speed)  YAW_SPEED="$2"; shift 2 ;;
    --base-radius) BASE_RADIUS="$2"; shift 2 ;;
    --arms)       ARMS_FLAG="--arms"; shift ;;
    --no-arms)    ARMS_FLAG="--no-arms"; shift ;;
    -h|--help)
      sed -n '2,10p' "$0"
      exit 0
      ;;
    *)
      echo "未知参数: $1 (使用 --help 查看用法)" >&2
      exit 2
      ;;
  esac
done

log() { echo "[duel-live] $*"; }

# 并行硬件急停工具：直接向单台车的 PC 控制容器下发零速 + arbiter/bridge 双重禁用，并等待 Host 确认刹车帧
emergency_stop_one() {
  local cname="$1" label="$2"
  if [[ "$(docker inspect -f '{{.State.Running}}' "$cname" 2>/dev/null || echo false)" != "true" ]]; then
    log "【急停】${label} 车容器 $cname 未运行，跳过容器内急停"
    return 0
  fi
  docker exec "$cname" bash -lc '
    source /opt/ros/humble/setup.bash
    python3 - "'"$label"'" << "PY"
import sys, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool
from diagnostic_msgs.msg import DiagnosticArray

label = sys.argv[1]
t0 = time.monotonic()
rclpy.init()
node = Node(f"duel_estop_{label.lower()}")
pub_duel = node.create_publisher(Twist, "/cmd_vel_duel", 1)
pub_vel = node.create_publisher(Twist, "/cmd_vel", 1)
cli_arb = node.create_client(SetBool, "/alohamini_duel_base/command_enable")
cli_brg = node.create_client(SetBool, "/alohamini_lerobot_bridge/command_enable")

diag = {"enabled": None, "stop_pending": None, "rx_at": -1.0}
def on_diag(msg):
    for s in msg.status:
        if s.name == "AlohaMini Host state bridge":
            vals = {kv.key: kv.value for kv in s.values}
            diag["enabled"] = vals.get("command_enabled")
            diag["stop_pending"] = vals.get("stop_pending")
            diag["rx_at"] = time.monotonic()

node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 10)

zero = Twist()
req = SetBool.Request(data=False)
fut_arb = fut_brg = None
arb_ok = brg_ok = None
replied_at = None

deadline = t0 + 2.6
while time.monotonic() < deadline:
    pub_duel.publish(zero)
    pub_vel.publish(zero)
    if fut_arb is None and cli_arb.service_is_ready():
        fut_arb = cli_arb.call_async(req)
    if fut_brg is None and cli_brg.service_is_ready():
        fut_brg = cli_brg.call_async(req)
    rclpy.spin_once(node, timeout_sec=0.02)
    if fut_arb is not None and fut_arb.done() and arb_ok is None:
        try:
            arb_ok = bool(fut_arb.result().success)
        except Exception:
            arb_ok = False
    if fut_brg is not None and fut_brg.done() and brg_ok is None:
        try:
            brg_ok = bool(fut_brg.result().success)
        except Exception:
            brg_ok = False
    if arb_ok is not None and brg_ok is not None:
        now = time.monotonic()
        if replied_at is None:
            replied_at = now
        # 至少保留 0.25s 给 50Hz 桥接把刹车帧通过 5555 发送给 Host 并收回 ACK；
        # 若 1Hz 诊断确认 command_enabled=false & stop_pending=false，或已满 1.1s，则完成
        if now - replied_at >= 0.25:
            if (diag["rx_at"] >= replied_at and diag["enabled"] == "false" and diag["stop_pending"] == "false") or (now - replied_at >= 1.1):
                break

elapsed = time.monotonic() - t0
en = diag["enabled"]
sp = diag["stop_pending"]
print(
    f"[duel-live] 【急停确认】{label}车: arbiter={arb_ok} bridge={brg_ok} "
    f"enabled={en} stop_pending={sp} (耗时 {elapsed:.2f}s)",
    flush=True,
)
node.destroy_node()
rclpy.shutdown()
PY
  ' 2>&1 | grep -v ddsi_udp_conn_write || log "【急停】${label} 车容器急停命令执行异常（请核查该车状态）"
}

emergency_stop_both() {
  emergency_stop_one "alohamini-static-a" "A" &
  local pid_a=$!
  emergency_stop_one "alohamini-static-b-wired" "B" &
  local pid_b=$!
  wait "$pid_a" 2>/dev/null || true
  wait "$pid_b" 2>/dev/null || true
}

cancel_5555_tunnels() {
  ssh -S "$SOCK_A" -O cancel -L "${PC_A}:5555:127.0.0.1:5555" "$PI_A" 2>/dev/null || true
  ssh -S "$SOCK_B" -O cancel -L "${PC_B}:5555:127.0.0.1:5555" "$PI_B" 2>/dev/null || true
}

if [[ "$MODE" == "estop" ]]; then
  log "【手动急停】立即强杀所有博弈容器、向 A/B 下发并行硬件急停并关闭 5555 隧道..."
  while IFS= read -r rn; do
    [[ -n "$rn" ]] && docker rm -f "$rn" >/dev/null 2>&1 || true
  done < <(docker ps --format '{{.Names}}' | grep -E '^duel-live-runner-' || true)
  emergency_stop_both
  cancel_5555_tunnels
  log "【手动急停完成】A/B 双车已禁用控制并关闭 5555 隧道。"
  exit 0
fi

# 1. 确保 OrbStack / Docker 就绪
if ! docker info >/dev/null 2>&1; then
  log "正在启动 OrbStack..."
  open -a OrbStack
  for _ in $(seq 1 30); do
    docker info >/dev/null 2>&1 && break
    sleep 1
  done
  docker info >/dev/null 2>&1 || { echo "Docker 未就绪，请先打开 OrbStack" >&2; exit 1; }
fi

# 2. 确保有线 SSH 多路复用与只读/传感器隧道就绪（5555 控制口保持关闭）
ensure_ssh_mux() {
  local label="$1" sock="$2" pi_ip="$3" pc_ip="$4" zport="$5"
  mkdir -p "$(dirname "$sock")"
  if ssh -S "$sock" -O check "${PI_USER}@${pi_ip}" >/dev/null 2>&1 \
     && ssh -S "$sock" -o BatchMode=yes -o ConnectTimeout=3 "${PI_USER}@${pi_ip}" true >/dev/null 2>&1; then
    return 0
  fi
  log "建立 $label 车有线 SSH 隧道 ($pc_ip -> $pi_ip)..."
  ssh -S "$sock" -O exit "${PI_USER}@${pi_ip}" >/dev/null 2>&1 || true
  pkill -f "$sock" >/dev/null 2>&1 || true
  rm -f "$sock"
  if command -v sshpass >/dev/null 2>&1; then
    SSHPASS="$PI_PASS" sshpass -e ssh -fNM -S "$sock" \
      -o StrictHostKeyChecking=no -o ServerAliveInterval=10 -o ServerAliveCountMax=3 \
      -L "${pc_ip}:5556:127.0.0.1:5556" \
      -L "${pc_ip}:${zport}:127.0.0.1:17447" \
      "${PI_USER}@${pi_ip}"
  else
    expect << EXP >/dev/null
set timeout 15
spawn ssh -fNM -S "$sock" -o StrictHostKeyChecking=no -o ServerAliveInterval=10 -o ServerAliveCountMax=3 -L "${pc_ip}:5556:127.0.0.1:5556" -L "${pc_ip}:${zport}:127.0.0.1:17447" "${PI_USER}@${pi_ip}"
expect {
  "password:" { send "${PI_PASS}\r"; exp_continue }
  eof
}
EXP
  fi
}

ensure_ssh_mux "A" "$SOCK_A" "$PI_A" "$PC_A" "17448"
ensure_ssh_mux "B" "$SOCK_B" "$PI_B" "$PC_B" "17449"

# 3. 检查并自愈树莓派侧时钟、传感器容器（含重启后串口映射防反转校验）、Zenoh 与 Host
ensure_pi_services() {
  local label="$1" sock="$2" pi_ip="$3" dom="$4" pc_cname="$5"
  local mac_ts
  mac_ts=$(python3 -c 'import time; print(f"{time.time():.6f}")')
  local out
  out=$(ssh -S "$sock" "${PI_USER}@${pi_ip}" "PI_PASS='$PI_PASS' LABEL='$label' DOM='$dom' MAC_TS='$mac_ts' bash -s" << 'EOF'
set -e
DRIFT=$(python3 -c "import time; print(abs(time.time() - float('$MAC_TS')))")
if python3 -c "import sys; sys.exit(0 if float('$DRIFT') > 0.025 else 1)"; then
  echo "$PI_PASS" | sudo -S date -u -s "@$MAC_TS" >/dev/null 2>&1 || true
  echo "SYNCED_CLOCK_${DRIFT}"
fi
REAL_LIDAR=$(readlink -f /dev/lidar_c1)
REAL_IMU=$(readlink -f /dev/imu_usb)
CUR_DEV=$(echo "$PI_PASS" | sudo -S docker inspect --format '{{range .HostConfig.Devices}}{{.PathOnHost}}={{.PathInContainer}} {{end}}' alohamini-edu-sensors 2>/dev/null || true)
IS_UP=$(echo "$PI_PASS" | sudo -S docker inspect --format '{{.State.Running}}' alohamini-edu-sensors 2>/dev/null || echo false)
if [ "$IS_UP" != "true" ] || [[ "$CUR_DEV" != *"${REAL_LIDAR}=/dev/lidar_c1"* ]] || [[ "$CUR_DEV" != *"${REAL_IMU}=/dev/imu_usb"* ]]; then
  echo "REBUILT_SENSORS"
  echo "$PI_PASS" | sudo -S docker rm -f alohamini-edu-sensors >/dev/null 2>&1 || true
  echo "$PI_PASS" | sudo -S docker run -d --name alohamini-edu-sensors --network host \
    --device "${REAL_LIDAR}:/dev/lidar_c1" --device "${REAL_IMU}:/dev/imu_usb" \
    -e "ROS_DOMAIN_ID=$DOM" -e ROS_LOCALHOST_ONLY=0 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    alohamini-edu-sensors:jazzy ros2 launch alohamini_sensors sensors.launch.py >/dev/null
  sleep 4
fi
if ! pgrep -f "zenoh-bridge-ros2dds" >/dev/null 2>&1; then
  echo "RESTARTED_ZENOH"
  ZBIN=$(find /home/pi5 -maxdepth 3 -name "zenoh-bridge-ros2dds" -type f 2>/dev/null | head -n 1)
  ZCFG=$(find /home/pi5 -maxdepth 3 -name "sensor-*.json5" -type f 2>/dev/null | head -n 1)
  if [ -n "$ZBIN" ] && [ -n "$ZCFG" ]; then
    nohup "$ZBIN" -c "$ZCFG" >"/tmp/zenoh-${LABEL}-tx.log" 2>&1 &
    sleep 2
  fi
fi
if ! pgrep -f "alohamini host" >/dev/null 2>&1; then
  echo "RESTARTED_HOST"
  # 注意：alohamini host 仅传 --cameras（不跟相机名）才是不启用任何相机
  nohup /home/pi5/miniconda3/envs/alohamini_host/bin/alohamini host \
    --robot_model alohamini2edu \
    --calibration /home/pi5/Alohamini_workspace/calibration/robots/AlohaMiniRobot.json \
    --bind_host 127.0.0.1 --cameras >"/home/pi5/alohamini-host-${LABEL}.log" 2>&1 &
  sleep 5
fi
EOF
  )
  if [[ "$out" == *"RESTARTED_ZENOH"* ]]; then
    log "$label 车 Zenoh 已自愈启动，重建 PC 容器以重连订阅..."
    docker rm -f "$pc_cname" >/dev/null 2>&1 || true
  fi
  if [[ "$out" == *"REBUILT_SENSORS"* ]]; then
    log "$label 车传感器容器已自愈重建，刷新 PC 端 collision_monitor..."
    docker exec "$pc_cname" bash -lc '
      source /opt/ros/humble/setup.bash
      ros2 service call /lifecycle_manager_collision_monitor/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 3}" >/dev/null 2>&1 || true
      ros2 service call /lifecycle_manager_collision_monitor/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}" >/dev/null 2>&1 || true
    ' >/dev/null 2>&1 || true
  fi
  if [[ "$out" == *"RESTARTED_HOST"* ]]; then
    log "$label 车 Host 已自愈重启，重建 PC 端容器以清除桥接旧故障..."
    docker rm -f "$pc_cname" >/dev/null 2>&1 || true
  fi
}

ensure_pi_services "A" "$SOCK_A" "$PI_A" 5 "alohamini-static-a"
ensure_pi_services "B" "$SOCK_B" "$PI_B" 6 "alohamini-static-b-wired"

# 若 PC 端桥接存在 level!=0 的残留故障，自动删除以便重建清零
check_bridge_health() {
  local cname="$1" label="$2"
  if [[ "$(docker inspect -f '{{.State.Running}}' "$cname" 2>/dev/null || echo false)" != "true" ]]; then
    return 0
  fi
  local lvl
  lvl=$(docker exec "$cname" bash -lc '
    source /opt/ros/humble/setup.bash
    python3 - << "PY"
import time, rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
rclpy.init(); n = Node("bhchk")
lvl = [-1]
def on_d(m):
    for s in m.status:
        if "Host state bridge" in s.name:
            lvl[0] = int(s.level[0]) if isinstance(s.level, bytes) else int(s.level)
n.create_subscription(DiagnosticArray, "/diagnostics", on_d, 10)
t0 = time.monotonic()
while time.monotonic() - t0 < 1.5 and lvl[0] < 0:
    rclpy.spin_once(n, timeout_sec=0.05)
print(lvl[0])
n.destroy_node(); rclpy.shutdown()
PY
  ' 2>/dev/null | grep -E '^-?[0-9]+$' | tail -n 1 || echo "-1")
  if [[ "$lvl" != "0" ]]; then
    log "$label 车 PC 桥接诊断异常 (level=$lvl)，自动重建 $cname..."
    docker rm -f "$cname" >/dev/null 2>&1 || true
  fi
}

check_bridge_health "alohamini-static-a" "A"
check_bridge_health "alohamini-static-b-wired" "B"

# 4. 确保 PC 端 ROS 容器在线（已运行则直接复用，<1 秒）
ensure_pc_stack() {
  local cname="$1" rxname="$2" dom="$3" rid="$4" hostip="$5" bport="$6" pport="$7"
  if [[ "$(docker inspect -f '{{.State.Running}}' "$cname" 2>/dev/null || echo false)" == "true" ]]; then
    return 0
  fi
  log "启动 PC 端控制栈 $cname ($rid, domain=$dom)..."
  docker rm -f "$cname" >/dev/null 2>&1 || true
  docker restart "$rxname" >/dev/null 2>&1 || true
  sleep 2
  docker run -d \
    --name "$cname" \
    --entrypoint /bin/bash \
    --network "container:$rxname" \
    -v "$OVERLAY_INSTALL:/tmp/m4-overlay/install:ro" \
    -v "$MESH_DIR:/tmp/duel-colcon/install/alohamini_core/local/lib/python3.10/dist-packages/alohamini/_assets/alohamini2edu/meshes/visual:ro" \
    -v "$CALIB_DIR:/calibration:ro" \
    -v "$FIELD_DIR:/field:ro" \
    -v "$BASE_INSTALL:/tmp/duel-colcon/install:ro" \
    -e "ROS_DOMAIN_ID=$dom" \
    -e "ROS_LOCALHOST_ONLY=0" \
    -e "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" \
    -e "CYCLONEDDS_URI=$CYCLONE" \
    -e "HOME=/tmp" \
    "$IMAGE" \
    -c "set -e
source /opt/ros/humble/setup.bash
source /tmp/duel-colcon/install/setup.bash
source /tmp/m4-overlay/install/local_setup.bash
ros2 run tf2_ros static_transform_publisher --x 0.20 --z 0.12 --yaw 3.141592653589793 --frame-id base_link --child-frame-id laser_frame &
ros2 run tf2_ros static_transform_publisher --x 0.0 --y 0.0 --z 0.0 --frame-id base_link --child-frame-id imu_link &
exec ros2 launch alohamini_duel duel_hw.launch.py \
  robot_id:=$rid map:=/field/map.yaml arena:=/field/arena.yaml \
  host:=$hostip peer_ip:=127.0.0.2 bind_ip:=127.0.0.2 bind_port:=$bport peer_port:=$pport \
  start_sensors:=false referee_status:=true use_nav2:=false use_rviz:=false base_only:=false \
  ekf_params:=/tmp/m4-overlay/install/alohamini_duel/share/alohamini_duel/config/ekf_duel.yaml \
  collision_params:=/tmp/m4-overlay/install/alohamini_duel/share/alohamini_duel/config/collision_duel.yaml \
  max_speed:=$SPEED max_yaw_speed:=$YAW_SPEED base_radius:=$BASE_RADIUS lookahead:=0.25 \
  scan_timeout:=0.45 max_scan_age:=0.55" >/dev/null
  sleep 9
  docker exec "$cname" bash -lc '
    source /opt/ros/humble/setup.bash
    ros2 service call /lifecycle_manager_collision_monitor/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 3}" >/dev/null 2>&1 || true
    ros2 service call /lifecycle_manager_collision_monitor/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}" >/dev/null 2>&1 || true
  ' >/dev/null 2>&1
}

ensure_pc_stack "alohamini-static-a" "alohamini-offboard-sensor-rx-a-wired" 61 "sword_a" "$PC_A" 5588 5589
ensure_pc_stack "alohamini-static-b-wired" "alohamini-offboard-sensor-rx-b-wired" 62 "shield_b" "$PC_B" 5589 5588

# 5. 自动检测当前定位 / 任意位置全局激光重定位
run_auto_localize() {
  local extra_args="$1"
  docker run --rm --entrypoint "" \
    --network container:alohamini-offboard-sensor-rx-a-wired \
    -v "$FIELD_DIR:/field:ro" \
    -v "$BASE_INSTALL:/tmp/duel-colcon/install:ro" \
    -v "$OVERLAY_INSTALL:/tmp/m4-overlay/install:ro" \
    -e ROS_LOCALHOST_ONLY=0 \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e "CYCLONEDDS_URI=$CYCLONE" \
    "$IMAGE" \
    bash -lc "
      source /opt/ros/humble/setup.bash
      source /tmp/duel-colcon/install/setup.bash
      source /tmp/m4-overlay/install/setup.bash
      ros2 run alohamini_duel duel_auto_localize \
        --arena /field/arena.yaml --map /field/map.yaml --domains 61 62 $extra_args
    " 2>&1 | grep -v ddsi_udp_conn_write | grep -v "not found:"
}

if [[ "$MODE" == "status" ]]; then
  log "执行只读状态与定位匹配率检查（5555 未打开）..."
  run_auto_localize "--check-only"
  exit 0
fi

if [[ "$MODE" == "reloc" ]]; then
  log "执行任意位置全图自动重定位（5555 未打开）..."
  run_auto_localize "--force"
  exit 0
fi

log "检查双车定位（若已锁紧则秒过，若位置被挪动则自动全图重定位）..."
run_auto_localize "$FORCE_RELOC"

# 6. 开启 5555 控制隧道（Ctrl+C 时双层并行硬件急停，确认刹车后再关闭 5555）并一键开打
STAMP="$(date +"%Y%m%d-%H%M%S")"
OUT_DIR="$DELIVERY_ROOT/一键实车博弈.$STAMP"
mkdir -p "$OUT_DIR"
RUNNER_NAME="duel-live-runner-$$"
LOG_PID=""
TUNNELS_OPEN=0
ESTOP_DONE=0

cleanup_5555() {
  if [[ "$TUNNELS_OPEN" == "1" ]]; then
    TUNNELS_OPEN=0
    log "关闭 A/B 5555 控制隧道..."
    cancel_5555_tunnels
  fi
}

cleanup_on_exit() {
  if [[ "$TUNNELS_OPEN" == "1" && "$ESTOP_DONE" == "0" ]]; then
    ESTOP_DONE=1
    docker kill -s KILL "$RUNNER_NAME" >/dev/null 2>&1 || true
    docker rm -f "$RUNNER_NAME" >/dev/null 2>&1 || true
    emergency_stop_both
    cleanup_5555
  fi
}

on_interrupt() {
  # 屏蔽重复 Ctrl+C，防止急停流程被二次中断
  trap '' INT TERM HUP
  if [[ "$ESTOP_DONE" == "1" ]]; then
    exit 130
  fi
  ESTOP_DONE=1
  echo "" >&2
  log "【急停触发】收到中断信号，立即向 A/B 双车下发并行硬件急停（保持 5555 直到刹车确认）..."
  # 0ms 停止日志尾随
  if [[ -n "$LOG_PID" ]]; then
    kill "$LOG_PID" 2>/dev/null || true
  fi
  # 第 1 层（<25ms）：向 --init + exec 的博弈容器发 SIGINT，利用已连接 DDS 并发禁用 A/B
  docker kill -s INT "$RUNNER_NAME" >/dev/null 2>&1 || true
  # 第 2 层（0ms 同步并行）：不依赖博弈容器，直接向 A/B 控制容器下发零速 + arbiter/bridge 双重禁用
  emergency_stop_both &
  local estop_pid=$!
  # 最多等 0.8s 让博弈进程自然收尾；超时立刻 SIGKILL 绝不拖延
  local forced_kill=0
  for _ in $(seq 1 8); do
    [[ "$(docker inspect -f '{{.State.Running}}' "$RUNNER_NAME" 2>/dev/null || echo false)" != "true" ]] && break
    sleep 0.1
  done
  if [[ "$(docker inspect -f '{{.State.Running}}' "$RUNNER_NAME" 2>/dev/null || echo false)" == "true" ]]; then
    forced_kill=1
    docker kill -s KILL "$RUNNER_NAME" >/dev/null 2>&1 || true
  fi
  docker rm -f "$RUNNER_NAME" >/dev/null 2>&1 || true
  wait "$estop_pid" 2>/dev/null || true
  # 若博弈进程曾被迫强杀，再补发一次快速确认，彻底消除并发竞态
  if [[ "$forced_kill" == "1" ]]; then
    emergency_stop_both
  fi
  cleanup_5555
  log "【急停完成】A/B 双车已停稳禁用并关闭 5555 隧道。"
  exit 130
}

trap cleanup_on_exit EXIT
trap on_interrupt INT TERM HUP

log "开启 A/B 5555 控制隧道，启动 ${CLASHES} 回合实车博弈（${ARMS_FLAG}, 速度 ${SPEED} m/s）..."
TUNNELS_OPEN=1
ssh -S "$SOCK_A" -O forward -L "${PC_A}:5555:127.0.0.1:5555" "$PI_A"
ssh -S "$SOCK_B" -O forward -L "${PC_B}:5555:127.0.0.1:5555" "$PI_B"

MATCH_RC=0
docker run -d --init --name "$RUNNER_NAME" --entrypoint "" \
  --network container:alohamini-offboard-sensor-rx-a-wired \
  -v "$FIELD_DIR:/field:ro" \
  -v "$BASE_INSTALL:/tmp/duel-colcon/install:ro" \
  -v "$OVERLAY_INSTALL:/tmp/m4-overlay/install:ro" \
  -v "$OUT_DIR:/out" \
  -e ROS_LOCALHOST_ONLY=0 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e "CYCLONEDDS_URI=$CYCLONE" \
  "$IMAGE" \
  bash -c '
    source /opt/ros/humble/setup.bash
    source /tmp/duel-colcon/install/setup.bash
    source /tmp/m4-overlay/install/setup.bash
    exec python3 -u -m alohamini_duel.live_match "$@"
  ' -- \
    --hardware \
    --arena /field/arena.yaml \
    --map /field/map.yaml \
    --domains 61 62 \
    --clashes "$CLASHES" \
    --duration "$DURATION" \
    --speed "$SPEED" \
    --yaw-speed "$YAW_SPEED" \
    --base-radius "$BASE_RADIUS" \
    "$ARMS_FLAG" \
    --report /out/match_report.json >/dev/null

docker logs -f "$RUNNER_NAME" 2>&1 \
  | grep --line-buffered -v ddsi_udp_conn_write \
  | grep --line-buffered -v "not found:" \
  | tee "$OUT_DIR/match_stdout.log" &
LOG_PID=$!
wait "$LOG_PID" || true

MATCH_RC=$(docker wait "$RUNNER_NAME" 2>/dev/null || echo 1)
docker rm -f "$RUNNER_NAME" >/dev/null 2>&1 || true

# 若博弈非正常退出，同样在关闭 5555 前执行双车并行硬件急停兜底
if [[ "$MATCH_RC" != "0" ]]; then
  log "博弈异常退出 (rc=$MATCH_RC)，关闭 5555 前执行双车急停兜底..."
  emergency_stop_both
fi

ESTOP_DONE=1
trap - INT TERM HUP
cleanup_5555
trap - EXIT

log "比赛结束 (rc=$MATCH_RC)，战报已保存至: $OUT_DIR/match_report.json"
exit "$MATCH_RC"
