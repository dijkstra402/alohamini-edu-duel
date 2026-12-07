#!/usr/bin/env bash
# AlohaMini Host 轻量自愈守护进程：每次启动前自动轻柔回位超限夹爪；偶发 USB 重置退出后 1.5s 自动拉起
set -u

HOST_HOME="${HOST_HOME:-$HOME}"
ONBOARD_DIR="${ONBOARD_DIR:-$HOST_HOME/alohamini-duel-onboard}"
# shellcheck source=/dev/null
source "$ONBOARD_DIR/config.env"

LOG_FILE="$HOST_HOME/alohamini-host-${ROLE_SHORT}.log"
HOST_PY="$HOST_HOME/miniconda3/envs/alohamini_host/bin/python"
HOST_BIN="$HOST_HOME/miniconda3/envs/alohamini_host/bin/alohamini"
CAL_FILE="$HOST_HOME/Alohamini_workspace/calibration/robots/AlohaMiniRobot.json"

reset_usb_sysfs_port() {
  local dir="$1"
  [ -f "${dir}/authorized" ] || return 1
  local pass="${PI_PASS:-123456}"
  if echo "$pass" | sudo -S sh -c "echo 0 > '${dir}/authorized' && sleep 0.4 && echo 1 > '${dir}/authorized'" >/dev/null 2>&1; then
    sleep 0.8
    return 0
  fi

  local port_name parent_dir
  port_name="$(basename "$dir")"
  case "$dir" in
    /sys/bus/usb/devices/*)
      if [ "${port_name%.*}" != "$port_name" ]; then
        parent_dir="/sys/bus/usb/devices/${port_name%.*}"
      else
        parent_dir=""
      fi
      ;;
    *)
      parent_dir="$(dirname "$dir")"
      ;;
  esac

  if [ -n "$parent_dir" ] && [ -f "${parent_dir}/authorized" ]; then
    echo "[host-supervisor] 子端口重置超时，升级重置父级 USB Hub ${parent_dir}..." >>"$LOG_FILE"
    if ! echo "$pass" | sudo -S sh -c "echo 0 > '${parent_dir}/authorized' && sleep 1.0 && echo 1 > '${parent_dir}/authorized'" >/dev/null 2>&1; then
      local pbase
      pbase="$(basename "$parent_dir")"
      echo "[host-supervisor] 父级 Hub authorized 复位失败，尝试 USB 驱动 unbind/bind ${pbase}..." >>"$LOG_FILE"
      echo "$pass" | sudo -S sh -c "echo '${pbase}' > /sys/bus/usb/drivers/usb/unbind && sleep 1.0 && echo '${pbase}' > /sys/bus/usb/drivers/usb/bind" >/dev/null 2>&1 || true
    fi
    sleep 2.2
    return 2
  fi
  return 1
}

soft_reset_usb_dev() {
  local dev_node="$1"
  [ -e "$dev_node" ] || return 0
  local usb_path
  usb_path=$(udevadm info -q path -n "$dev_node" 2>/dev/null | sed -E 's|/tty/.*||; s|/[^/]*:[^/]*$||')
  if [ -n "$usb_path" ] && [ -f "/sys${usb_path}/authorized" ]; then
    echo "[host-supervisor] 软重置卡滞 USB 端口 /sys${usb_path} ($dev_node)..." >>"$LOG_FILE"
    reset_usb_sysfs_port "/sys${usb_path}" || true
  fi
}

heal_usb_hub_if_stalled() {
  local ports reset_parents=""
  ports=$(echo "${PI_PASS:-123456}" | sudo -S dmesg -T 2>/dev/null | tail -n 30 | grep -E 'failed to (send|receive) control message: -110|failed to read modem status: -110|device not accepting address|can'\''t set config' | sed -nE 's/.*usb ([0-9]+-[0-9.]+):.*/\1/p' | sort -u || true)
  for port in $ports; do
    local parent="${port%.*}"
    case " $reset_parents " in
      *" $parent "*) continue ;;
    esac
    if { [ ! -e /dev/am_arm_follower_left ] || [ ! -e /dev/am_arm_follower_right ]; } && [ "$parent" != "$port" ] && [ -f "/sys/bus/usb/devices/${parent}/authorized" ]; then
      echo "[host-supervisor] 检测到 USB ${port} 超时且机械臂串口缺失，直接重置父级 Hub ${parent}..." >>"$LOG_FILE"
      reset_usb_sysfs_port "/sys/bus/usb/devices/${parent}" || true
      reset_parents="$reset_parents $parent"
      continue
    fi
    if [ -f "/sys/bus/usb/devices/${port}/authorized" ]; then
      echo "[host-supervisor] 检测到 USB ${port} (-110 控制超时)，执行自动软重置..." >>"$LOG_FILE"
      local rc=0
      reset_usb_sysfs_port "/sys/bus/usb/devices/${port}" || rc=$?
      if [ "$rc" = "2" ] && [ "$parent" != "$port" ]; then
        reset_parents="$reset_parents $parent"
      fi
    fi
  done
}

ensure_arm_ports_writable() {
  for d in /dev/am_arm_follower_left /dev/am_arm_follower_right; do
    if [ -e "$d" ] && { [ ! -r "$d" ] || [ ! -w "$d" ]; }; then
      local real_d
      real_d="$(readlink -f "$d" 2>/dev/null || echo "$d")"
      echo "[host-supervisor] 检测到 $d ($real_d) 权限受限，自动执行 chmod 0666..." >>"$LOG_FILE"
      echo "${PI_PASS:-123456}" | sudo -S chmod 0666 "$d" "$real_d" >/dev/null 2>&1 || true
    fi
  done
}

ensure_arm_ports_present() {
  if [ -e /dev/am_arm_follower_left ] && [ -e /dev/am_arm_follower_right ]; then
    ensure_arm_ports_writable
    return 0
  fi
  local existing=""
  for cand in /dev/am_arm_follower_left /dev/am_arm_follower_right; do
    if [ -e "$cand" ]; then
      existing="$cand"
      break
    fi
  done
  if [ -n "$existing" ]; then
    local usb_path parent_dir
    usb_path=$(udevadm info -q path -n "$existing" 2>/dev/null | sed -E 's|/tty/.*||; s|/[^/]*:[^/]*$||')
    if [ -n "$usb_path" ]; then
      parent_dir="$(dirname "/sys${usb_path}")"
      if [ -f "${parent_dir}/authorized" ]; then
        echo "[host-supervisor] 机械臂串口缺失，重置父级 USB Hub ${parent_dir}..." >>"$LOG_FILE"
        reset_usb_sysfs_port "${parent_dir}" || true
      fi
    fi
  fi
  if [ -e /dev/am_arm_follower_left ] && [ -e /dev/am_arm_follower_right ]; then
    ensure_arm_ports_writable
    return 0
  fi
  echo "[host-supervisor] 双臂串口未就绪 (left/right 缺失)，4s 后重试..." >>"$LOG_FILE"
  sleep 4
  return 1
}

precheck_grippers() {
  local rc=0
  CAL_FILE="$CAL_FILE" timeout -k 1 10 "$HOST_PY" - << 'PY' >>"$LOG_FILE" 2>&1 || rc=$?
import json, os, time
try:
    import scservo_sdk as scs
    cal = json.load(open(os.environ["CAL_FILE"]))
    for side, dev in (("left", "/dev/am_arm_follower_left"), ("right", "/dev/am_arm_follower_right")):
        motors = cal.get(side, {}).get("motors", {}) if isinstance(cal.get(side), dict) else {}
        g = motors.get(f"arm_{side}_gripper") or cal.get(f"arm_{side}_gripper")
        ph = scs.PortHandler(dev); pk = scs.PacketHandler(0)
        if not (ph.openPort() and ph.setBaudRate(1000000)):
            continue
        if getattr(ph, "ser", None) is not None:
            ph.ser.timeout = 0.08
            ph.ser.write_timeout = 0.15
        if g:
            lo, hi = int(g["range_min"]), int(g["range_max"])
            pos, rc_r, _ = pk.read2ByteTxRx(ph, 7, 56)
            if rc_r == 0 and (pos < lo - 40 or pos > hi + 40):
                target = (lo + 80) if pos < lo - 40 else (hi - 80)
                print(f"[host-supervisor] {side}_gripper ID7={pos} 超出 [{lo},{hi}]，轻柔回位至 {target}...", flush=True)
                pk.write2ByteTxRx(ph, 7, 48, 300)
                pk.write2ByteTxRx(ph, 7, 46, 420)
                pk.write1ByteTxRx(ph, 7, 40, 1)
                pk.write2ByteTxRx(ph, 7, 42, target)
                time.sleep(2.2)
        prefix = f"arm_{side}_"
        for name, m in cal.items():
            if not (isinstance(m, dict) and name.startswith(prefix) and name != f"arm_{side}_gripper"):
                continue
            mid = int(m.get("id", 0))
            if not (1 <= mid <= 6):
                continue
            lo, hi = int(m["range_min"]), int(m["range_max"])
            pos, rc_r, _ = pk.read2ByteTxRx(ph, mid, 56)
            if rc_r == 0 and ((lo - 180 <= pos < lo) or (hi < pos <= hi + 180)):
                target = (lo + 30) if pos < lo else (hi - 30)
                print(f"[host-supervisor] {name} ID{mid}={pos} 轻微超限 [{lo},{hi}]，轻柔回位至 {target}...", flush=True)
                pk.write2ByteTxRx(ph, mid, 48, 300)
                pk.write2ByteTxRx(ph, mid, 46, 350)
                pk.write1ByteTxRx(ph, mid, 40, 1)
                pk.write2ByteTxRx(ph, mid, 42, target)
                time.sleep(0.6)
        ph.closePort()
except Exception as exc:
    print(f"[host-supervisor] precheck skipped: {exc}", flush=True)
PY
  if [ "$rc" = "124" ] || [ "$rc" = "137" ]; then
    echo "[host-supervisor] precheck_grippers 超时 (rc=$rc)，自动重置左右臂 USB 串口..." >>"$LOG_FILE"
    soft_reset_usb_dev "/dev/am_arm_follower_left"
    soft_reset_usb_dev "/dev/am_arm_follower_right"
  fi
}

trap 'pkill -P $$ 2>/dev/null || true; exit 0' INT TERM

while true; do
  [ -f "$LOG_FILE" ] && [ "$(wc -c <"$LOG_FILE" 2>/dev/null || echo 0)" -gt 300000 ] && tail -c 150000 "$LOG_FILE" > "${LOG_FILE}.tmp" && mv "${LOG_FILE}.tmp" "$LOG_FILE" || true
  echo "[host-supervisor] $(date -Is) 启动/恢复 alohamini host..." >>"$LOG_FILE"
  heal_usb_hub_if_stalled
  ensure_arm_ports_present || continue
  precheck_grippers
  "$HOST_BIN" host \
    --robot_model alohamini2edu \
    --calibration "$CAL_FILE" \
    --bind_host 127.0.0.1 --cameras >>"$LOG_FILE" 2>&1 &
  HOST_PID=$!
  echo "${PI_PASS:-123456}" | sudo -S renice -n -12 -p "$HOST_PID" >/dev/null 2>&1 || true
  echo "${PI_PASS:-123456}" | sudo -S ionice -c 1 -n 0 -p "$HOST_PID" >/dev/null 2>&1 || true
  wait "$HOST_PID"
  rc=$?
  echo "[host-supervisor] $(date -Is) alohamini host 退出 (rc=$rc)，1.5s 后自动拉起..." >>"$LOG_FILE"
  sleep 1.5
done
