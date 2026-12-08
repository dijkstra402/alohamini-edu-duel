#!/usr/bin/env bash
# AlohaMini 树莓派端侧控制栈一键自愈启动脚本（零 PC 依赖）
set -euo pipefail

ONBOARD_DIR="${ONBOARD_DIR:-$HOME/alohamini-duel-onboard}"
# shellcheck source=/dev/null
source "$ONBOARD_DIR/config.env"
CONFIG_PEER_IP="${PEER_IP:-}"

PI_PASS="${PI_PASS:-123456}"
ENABLE_VISION="${ENABLE_VISION:-1}"
VISION_CAM_SERIAL="${VISION_CAM_SERIAL:-forward_right}"
VISION_UDP_PORT="${VISION_UDP_PORT:-5596}"
IMAGE="alohamini-duel-p2-check:humble-arm64"
CYCLONE='<CycloneDDS><Domain id="any"><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
STACK_NAME="alohamini-duel-onboard"

log() { echo "[onboard-${ROBOT_ID}] $*"; }

sudo -n true 2>/dev/null || echo "$PI_PASS" | sudo -S true >/dev/null 2>&1 || true

# 1. 关闭端侧不再需要的 zenoh-bridge-ros2dds 释放内存，禁用熄屏，关闭 wlan0 省电模式，并静默同 Hub 上闲置的 UVC 摄像头以防 USB Hub 欠压重置
pkill -x "zenoh-bridge-ros2dds" 2>/dev/null || pkill -f "[z]enoh-bridge-ros2dds" 2>/dev/null || true
pkill -f 'ros2cli\.daemon' 2>/dev/null || true
pkill -x "swayidle" 2>/dev/null || true
[ -x "$ONBOARD_DIR/disable_sleep.sh" ] && bash "$ONBOARD_DIR/disable_sleep.sh" >/dev/null 2>&1 || true
sudo /usr/sbin/iw dev wlan0 set power_save off >/dev/null 2>&1 || true
for dev in /sys/bus/usb/devices/*; do
  [ -f "$dev/authorized" ] || continue
  ser=$(cat "$dev/serial" 2>/dev/null || true)
  if [ "$ENABLE_VISION" = "1" ] && [ -n "$ser" ] && [ "$ser" = "$VISION_CAM_SERIAL" ]; then
    echo 1 | sudo tee "$dev/authorized" >/dev/null 2>&1 || true
    continue
  fi
  # 仅匹配带有 Video 类接口 (0e) 的设备，绝不触碰 Hub (09) 或机械臂/雷达/IMU 串口
  if grep -q '^0e$' "$dev"/*/bInterfaceClass 2>/dev/null; then
    echo 0 | sudo tee "$dev/authorized" >/dev/null 2>&1 || true
  fi
done

# 1.5 启动独立前置单目轻量化视觉进程（仅启用隔离原生总线的前置相机，320x240@15fps）
pkill -f '/duel_vision\.py' 2>/dev/null || true
if [ "$ENABLE_VISION" = "1" ] && [ -f "$ONBOARD_DIR/duel_vision.py" ]; then
  VISION_DEV="/dev/am_camera_${VISION_CAM_SERIAL}"
  for _ in $(seq 1 15); do
    [ -e "$VISION_DEV" ] && break
    sleep 0.2
  done
  if [ -e "$VISION_DEV" ]; then
    HOST_PY="${HOST_PY:-$HOME/miniconda3/envs/alohamini_host/bin/python}"
    [ -x "$HOST_PY" ] || HOST_PY="/home/pi5/miniconda3/envs/alohamini_host/bin/python"
    [ -x "$HOST_PY" ] || HOST_PY="python3"
    VISION_BACKEND="${VISION_BACKEND:-auto}"
    VISION_NPU_MODEL="${VISION_NPU_MODEL:-}"
    VISION_EXTRA_ARGS=(--backend "$VISION_BACKEND")
    [ -n "$VISION_NPU_MODEL" ] && VISION_EXTRA_ARGS+=(--npu-model "$VISION_NPU_MODEL")
    log "启动前置视觉副进程 ($VISION_DEV -> 127.0.0.1:${VISION_UDP_PORT}, backend=${VISION_BACKEND})..."
    setsid nice -n 12 "$HOST_PY" "$ONBOARD_DIR/duel_vision.py" \
      --robot-id "$ROBOT_ID" \
      --device "$VISION_DEV" \
      --udp-port "$VISION_UDP_PORT" \
      --fps 12 --width 320 --height 240 \
      --panel-ppm /tmp/duel_vision_panel.ppm --panel-fps 3 --panel-size 200x150 \
      --snapshot /tmp/duel_vision_debug.jpg "${VISION_EXTRA_ARGS[@]}" </dev/null >/tmp/duel-vision.log 2>&1 &
  else
    log "警告：前置相机 $VISION_DEV 未就绪，视觉降级跳过"
  fi
fi

# 2. 自愈本机激光雷达与 IMU 传感器容器（挂载动态 /dev + cgroup 串口白名单，免疫运动 EMI 导致的 ttyUSB1->ttyUSB2 重枚举断连）
if [ -e /dev/imu_usb ] && ! python3 -c "import os; fd=os.open('/dev/imu_usb', os.O_RDONLY|os.O_NONBLOCK); os.close(fd)" 2>/dev/null; then
  IMU_DEV_PATH=$(udevadm info -q path -n /dev/imu_usb 2>/dev/null | sed -E 's|/tty/.*||; s|/[^/]*:[^/]*$||')
  if [ -n "$IMU_DEV_PATH" ] && [ -f "/sys${IMU_DEV_PATH}/authorized" ]; then
    log "检测到 /dev/imu_usb 端点异常(Errno 5)，自动软重置 USB 端口 /sys${IMU_DEV_PATH}..."
    echo 0 | sudo tee "/sys${IMU_DEV_PATH}/authorized" >/dev/null 2>&1 || true
    sleep 0.5
    echo 1 | sudo tee "/sys${IMU_DEV_PATH}/authorized" >/dev/null 2>&1 || true
    sleep 1.0
  fi
fi
CUR_BINDS=$(sudo docker inspect --format '{{range .HostConfig.Binds}}{{.}} {{end}}' alohamini-edu-sensors 2>/dev/null || true)
CUR_DOM=$(sudo docker inspect --format '{{range .Config.Env}}{{println .}}{{end}}' alohamini-edu-sensors 2>/dev/null | grep '^ROS_DOMAIN_ID=' | cut -d= -f2 || true)
CUR_DDS=$(sudo docker inspect --format '{{range .Config.Env}}{{println .}}{{end}}' alohamini-edu-sensors 2>/dev/null | grep '^CYCLONEDDS_URI=' || true)
CUR_ENV=$(sudo docker inspect --format '{{range .Config.Env}}{{println .}}{{end}}' alohamini-edu-sensors 2>/dev/null || true)
IS_UP=$(sudo docker inspect --format '{{.State.Running}}' alohamini-edu-sensors 2>/dev/null || echo false)
if [ "$IS_UP" != "true" ] || [ "$CUR_DOM" != "$ROS_DOMAIN_ID" ] || [[ "$CUR_DDS" != *"MaxAutoParticipantIndex>64"* ]] || [[ "$CUR_BINDS" != *"/dev:/dev"* ]] || [[ "$CUR_ENV" != *"MALLOC_ARENA_MAX=2"* ]]; then
  REAL_LIDAR=$(readlink -f /dev/lidar_c1 2>/dev/null || echo /dev/lidar_c1)
  REAL_IMU=$(readlink -f /dev/imu_usb 2>/dev/null || echo /dev/imu_usb)
  log "重建本机传感器容器 (动态 /dev 热插拔映射, domain=$ROS_DOMAIN_ID, lidar=$REAL_LIDAR, imu=$REAL_IMU)..."
  sudo docker rm -f alohamini-edu-sensors >/dev/null 2>&1 || true
  sudo docker run -d --name alohamini-edu-sensors --network host \
    --log-opt max-size=15m --log-opt max-file=2 \
    -v /dev:/dev \
    --device-cgroup-rule='c 188:* rmw' \
    --device-cgroup-rule='c 166:* rmw' \
    -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" -e ROS_LOCALHOST_ONLY=0 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e "CYCLONEDDS_URI=${CYCLONE}" \
    -e "MALLOC_ARENA_MAX=2" \
    alohamini-edu-sensors:jazzy ros2 launch alohamini_sensors sensors.launch.py >/dev/null
  sleep 4
fi

FORCE_RESTART_HOST=0
for arg in "$@"; do
  if [ "$arg" = "--restart-host" ]; then
    FORCE_RESTART_HOST=1
  fi
done

# 3. 自愈本机 alohamini host（若犀牛派 Android 无线 ADB 占用 5555 端口则自动释放；由 run_host_supervised.sh 守护）
if ss -tln 2>/dev/null | grep -q ':5555 ' && ! pgrep -f '/alohamini host --robot_model' >/dev/null 2>&1 && command -v and >/dev/null 2>&1; then
  log "检测到端口 5555 被 Android 无线 ADB 占用，自动释放..."
  and "setprop service.adb.tcp.port -1; stop adbd; start adbd" >/dev/null 2>&1 || true
  for _ in $(seq 1 8); do
    ss -tln 2>/dev/null | grep -q ':5555 ' || break
    sleep 0.5
  done
fi
if [ "$FORCE_RESTART_HOST" = "1" ]; then
  log "强制重启本机 alohamini host 守护进程..."
  pkill -f 'bash .*/run_host_supervised\.sh$' 2>/dev/null || true
  pkill -f '/alohamini host --robot_model' 2>/dev/null || true
  sleep 1.5
fi
if ! pgrep -f 'bash .*/run_host_supervised\.sh$' >/dev/null 2>&1 && ! ss -tln 2>/dev/null | grep -q ':5555 '; then
  log "启动本机 alohamini host 守护进程 (127.0.0.1, 无相机模式)..."
  setsid bash "$ONBOARD_DIR/run_host_supervised.sh" </dev/null >/dev/null 2>&1 &
  # 等待 5555 监听就绪（最长 12 秒，给夹爪回位 + 升降轴归零留足余量）
  for _ in $(seq 1 24); do
    if ss -tln 2>/dev/null | grep -q ':5555 '; then
      log "alohamini host 端口 5555 已就绪，等待升降轴归零..."
      sleep 2.5
      break
    fi
    sleep 0.5
  done
elif ! ss -tln 2>/dev/null | grep -q ':5555 '; then
  log "等待守护进程自动恢复 alohamini host (5555)..."
  for _ in $(seq 1 20); do
    if ss -tln 2>/dev/null | grep -q ':5555 '; then
      break
    fi
    sleep 0.5
  done
  if ! ss -tln 2>/dev/null | grep -q ':5555 '; then
    log "守护进程未监听 5555，强制重新拉起 alohamini host..."
    pkill -f 'bash .*/run_host_supervised\.sh$' 2>/dev/null || true
    setsid bash "$ONBOARD_DIR/run_host_supervised.sh" </dev/null >/dev/null 2>&1 &
    for _ in $(seq 1 20); do
      if ss -tln 2>/dev/null | grep -q ':5555 '; then
        log "alohamini host 端口 5555 已就绪，等待升降轴归零..."
        sleep 2.5
        break
      fi
      sleep 0.5
    done
  fi
fi

# 4. 运行模式：默认 MAP_FREE=1（免建图开放场地，不依赖 3x3 围栏与先验地图，仅凭纯里程计+雷达锁敌+Wi-Fi同步即可博弈）
MAP_FREE="${MAP_FREE:-1}"
VIRTUAL_SIZE="${VIRTUAL_SIZE:-2.8}"
STANDALONE="${STANDALONE:-0}"

if [ "$MAP_FREE" = "1" ]; then
  USE_MAP="false"
  MAP_LAUNCH_ARGS="use_map:=false"
  ONBOARD_MAP_ARGS="--no-map --virtual-size ${VIRTUAL_SIZE}"
else
  if [ ! -f "$ONBOARD_DIR/field/map.yaml" ] || [ ! -f "$ONBOARD_DIR/field/arena.yaml" ]; then
    log "错误：MAP_FREE=$MAP_FREE 有图模式要求 $ONBOARD_DIR/field/map.yaml 与 arena.yaml 存在！"
    exit 1
  fi
  USE_MAP="true"
  MAP_LAUNCH_ARGS="use_map:=true map:=/field/map.yaml arena:=/field/arena.yaml"
  ONBOARD_MAP_ARGS="--arena /field/arena.yaml --map /field/map.yaml"
fi

if [ "$STANDALONE" = "1" ]; then
  BIND_IP="127.0.0.1"
  PEER_IP="127.0.0.1"
  LAUNCH_PEER_IP="127.0.0.1"
  START_BASE="false"
  EXTRA_DUEL_ARGS="--standalone ${ONBOARD_MAP_ARGS}"
  log "运行模式：100% 免联网纯激光雷达独立博弈 (start_base=false, map_free=${MAP_FREE})"
else
  WAIT_FOR_WIFI="${WAIT_FOR_WIFI:-0}"
  if [ "$WAIT_FOR_WIFI" -gt 0 ] 2>/dev/null; then
    for _ in $(seq 1 "$WAIT_FOR_WIFI"); do
      LOCAL_WLAN_IP=$(ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -n 1 || true)
      [ -n "$LOCAL_WLAN_IP" ] && break
      sleep 1
    done
    # 开机初期同时等待左臂串口 udev 规则就绪（最多 10 秒）
    for _ in $(seq 1 10); do
      [ -e /dev/am_arm_follower_left ] && break
      sleep 1
    done
  fi
  LOCAL_WLAN_IP=$(ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -n 1 || true)
  BIND_IP="${LOCAL_WLAN_IP:-0.0.0.0}"
  if [ -n "$CONFIG_PEER_IP" ]; then
    PEER_IP="$CONFIG_PEER_IP"
    LINK_TIMEOUT="${LINK_TIMEOUT:-1.80}"
  elif [[ "$LOCAL_WLAN_IP" == 10.42.0.* ]]; then
    PEER_IP=$([ "$ROBOT_ID" = "sword_a" ] && echo "10.42.0.2" || echo "10.42.0.1")
    LINK_TIMEOUT="${LINK_TIMEOUT:-0.95}"
  elif [[ "$LOCAL_WLAN_IP" == 192.168.3.* ]]; then
    PEER_IP=$([ "$ROBOT_ID" = "sword_a" ] && echo "192.168.3.141" || echo "192.168.3.63")
    LINK_TIMEOUT="${LINK_TIMEOUT:-1.80}"
  elif [ -n "$LOCAL_WLAN_IP" ]; then
    PEER_IP=$([ "$MAP_FREE" = "1" ] && echo "" || echo "${DEFAULT_PEER_IP:-}")
    LINK_TIMEOUT="${LINK_TIMEOUT:-1.80}"
  elif [ "$MAP_FREE" = "1" ]; then
    PEER_IP=""
    LINK_TIMEOUT="${LINK_TIMEOUT:-1.80}"
  else
    PEER_IP="${DEFAULT_PEER_IP:-}"
    LINK_TIMEOUT="${LINK_TIMEOUT:-0.45}"
  fi
  LAUNCH_PEER_IP="${PEER_IP:-127.0.0.1}"
  if [ "$MAP_FREE" = "1" ]; then
    START_BASE="false"
    EXTRA_DUEL_ARGS="${ONBOARD_MAP_ARGS}"
    log "运行模式：免建图开放场地 Wi-Fi 双车联机 wlan0=$BIND_IP -> peer=${PEER_IP:-auto-broadcast} (duel_udp=${DUEL_UDP_PORT}, virtual_arena=${VIRTUAL_SIZE}m)"
  else
    START_BASE="true"
    EXTRA_DUEL_ARGS="${ONBOARD_MAP_ARGS}"
    log "运行模式：Wi-Fi 双车联机 wlan0=$BIND_IP -> peer=$PEER_IP (ports ${BIND_PORT}<->${PEER_PORT}, duel_udp=${DUEL_UDP_PORT}, link_timeout=${LINK_TIMEOUT})"
  fi
fi

# 5. 启动端侧 ROS 2 Humble 控制栈 + 博弈引擎（同容器、走 lo 回环）
sudo docker rm -f "$STACK_NAME" >/dev/null 2>&1 || true
DOCKER_EXTRA_ARGS=()
[ -d "$ONBOARD_DIR/field" ] && DOCKER_EXTRA_ARGS+=(-v "$ONBOARD_DIR/field:/field:ro")
sudo docker run -d \
  --init \
  --name "$STACK_NAME" \
  --network host \
  --log-opt max-size=15m --log-opt max-file=2 \
  --entrypoint /bin/bash \
  -v "$ONBOARD_DIR/base_install:/tmp/duel-colcon/install:ro" \
  -v "$ONBOARD_DIR/overlay_install:/tmp/m4-overlay/install:ro" \
  -v "$ONBOARD_DIR/meshes:/tmp/duel-colcon/install/alohamini_core/local/lib/python3.10/dist-packages/alohamini/_assets/alohamini2edu/meshes/visual:ro" \
  -v "$ONBOARD_DIR/calibration:/calibration:ro" \
  "${DOCKER_EXTRA_ARGS[@]}" \
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" \
  -e "ROS_LOCALHOST_ONLY=0" \
  -e "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" \
  -e "CYCLONEDDS_URI=${CYCLONE}" \
  -e "MALLOC_ARENA_MAX=2" \
  -e "HOME=/tmp" \
  "$IMAGE" \
  -c "set -e
source /opt/ros/humble/setup.bash
source /tmp/duel-colcon/install/setup.bash
source /tmp/m4-overlay/install/local_setup.bash
ros2 run tf2_ros static_transform_publisher --x 0.20 --z 0.12 --yaw 3.141592653589793 --frame-id base_link --child-frame-id laser_frame &
ros2 run tf2_ros static_transform_publisher --x 0.0 --y 0.0 --z 0.0 --frame-id base_link --child-frame-id imu_link &
ros2 launch alohamini_duel duel_hw.launch.py \
  robot_id:=${ROBOT_ID} ${MAP_LAUNCH_ARGS} \
  host:=127.0.0.1 peer_ip:=${LAUNCH_PEER_IP} bind_ip:=${BIND_IP} bind_port:=${BIND_PORT} peer_port:=${PEER_PORT} \
  start_base:=${START_BASE} start_sensors:=false referee_status:=true use_nav2:=false use_rviz:=false base_only:=false \
  ekf_params:=/tmp/m4-overlay/install/alohamini_duel/share/alohamini_duel/config/ekf_duel.yaml \
  collision_params:=/tmp/m4-overlay/install/alohamini_duel/share/alohamini_duel/config/collision_duel.yaml \
  max_speed:=${SPEED:-0.20} max_yaw_speed:=${YAW_SPEED:-0.82} base_radius:=${BASE_RADIUS:-0.37} lookahead:=0.20 \
  scan_timeout:=0.45 max_scan_age:=0.55 link_timeout:=${LINK_TIMEOUT:-0.40} &
sleep 8
ros2 service call /lifecycle_manager_collision_monitor/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 3}' >/dev/null 2>&1 || true
ros2 service call /lifecycle_manager_collision_monitor/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 0}' >/dev/null 2>&1 || true
exec python3 -u -m alohamini_duel.onboard_duel \
  --robot-id ${ROBOT_ID} \
  --peer-ip '${PEER_IP}' \
  --udp-port ${DUEL_UDP_PORT:-5595} \
  --vision-port ${VISION_UDP_PORT:-5596} \
  --http-port ${HTTP_PORT:-8765} \
  --clashes ${CLASHES:-40} \
  --duration ${DURATION:-180} \
  --speed ${SPEED:-0.20} \
  --yaw-speed ${YAW_SPEED:-0.82} \
  --base-radius ${BASE_RADIUS:-0.37} \
  --arms ${EXTRA_DUEL_ARGS}" >/dev/null

log "等待端侧引擎 HTTP API (127.0.0.1:${HTTP_PORT:-8765}) 就绪..."
# 冷启动（开机后 CPU 负载高、colcon overlay 首次加载）时引擎可能需要 60~120 s 才开放 HTTP，
# 原先仅等 20 s 会让 systemd 误判失败；改为最多等待 HTTP_WAIT_S（默认 180 s）
HTTP_WAIT_S="${HTTP_WAIT_S:-180}"
for _ in $(seq 1 $((HTTP_WAIT_S * 2))); do
  if curl -fsS "http://127.0.0.1:${HTTP_PORT:-8765}/status" >/dev/null 2>&1; then
    log "端侧控制栈与博弈引擎全部就绪！"
    exit 0
  fi
  sleep 0.5
done
log "警告：等待 HTTP API 超时，请检查 sudo docker logs $STACK_NAME"
exit 1
