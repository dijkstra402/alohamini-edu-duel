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

precheck_grippers() {
  CAL_FILE="$CAL_FILE" "$HOST_PY" - << 'PY' >>"$LOG_FILE" 2>&1 || true
import json, os, time
try:
    import scservo_sdk as scs
    cal = json.load(open(os.environ["CAL_FILE"]))
    for side, dev in (("left", "/dev/am_arm_follower_left"), ("right", "/dev/am_arm_follower_right")):
        g = cal.get(side, {}).get("motors", {}).get(f"arm_{side}_gripper") or cal.get(f"arm_{side}_gripper")
        if not g:
            continue
        lo, hi = int(g["range_min"]), int(g["range_max"])
        ph = scs.PortHandler(dev); pk = scs.PacketHandler(0)
        if not (ph.openPort() and ph.setBaudRate(1000000)):
            continue
        pos, rc, _ = pk.read2ByteTxRx(ph, 7, 56)
        if rc == 0 and (pos < lo - 40 or pos > hi + 40):
            target = (lo + 80) if pos < lo - 40 else (hi - 80)
            print(f"[host-supervisor] {side}_gripper ID7={pos} 超出 [{lo},{hi}]，轻柔回位至 {target}...", flush=True)
            pk.write2ByteTxRx(ph, 7, 48, 300)
            pk.write2ByteTxRx(ph, 7, 46, 420)
            pk.write1ByteTxRx(ph, 7, 40, 1)
            pk.write2ByteTxRx(ph, 7, 42, target)
            time.sleep(2.2)
        ph.closePort()
except Exception as exc:
    print(f"[host-supervisor] precheck skipped: {exc}", flush=True)
PY
}

trap 'pkill -P $$ 2>/dev/null || true; exit 0' INT TERM

while true; do
  [ -f "$LOG_FILE" ] && [ "$(wc -c <"$LOG_FILE" 2>/dev/null || echo 0)" -gt 300000 ] && tail -c 150000 "$LOG_FILE" > "${LOG_FILE}.tmp" && mv "${LOG_FILE}.tmp" "$LOG_FILE" || true
  echo "[host-supervisor] $(date -Is) 启动/恢复 alohamini host..." >>"$LOG_FILE"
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
