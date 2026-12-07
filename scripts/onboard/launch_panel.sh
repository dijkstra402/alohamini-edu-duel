#!/usr/bin/env bash
# AlohaMini 触屏控制面板启动器（兼容树莓派 5 labwc/X11 与犀牛派 X1 AidLux 桌面）
set -u

export ONBOARD_DIR="${ONBOARD_DIR:-$HOME/alohamini-duel-onboard}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export PULSE_SERVER="${PULSE_SERVER:-127.0.0.1}"
export LANG="${LANG:-C.UTF-8}"
export LC_CTYPE="${LC_CTYPE:-C.UTF-8}"
[ -S "$XDG_RUNTIME_DIR/bus" ] && export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
[ -f "$HOME/.Xauthority" ] && export XAUTHORITY="$HOME/.Xauthority"
[ -S "$XDG_RUNTIME_DIR/wayland-0" ] && export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"

display_ready() {
  local d="$1"
  local num="${d#:}"
  [ -S "/tmp/.X11-unix/X${num}" ] && return 0
  command -v xdpyinfo >/dev/null 2>&1 && xdpyinfo -display "$d" >/dev/null 2>&1
}

find_live_display() {
  local order=(:0 :1 :2)
  [ -x /usr/local/bin/aidluxctl ] && order=(:1 :0 :2)
  for d in "${order[@]}"; do
    if display_ready "$d"; then
      echo "$d"
      return 0
    fi
  done
  return 1
}

if [ -z "${DISPLAY:-}" ] || ! display_ready "$DISPLAY"; then
  LIVE_D=$(find_live_display || true)
  if [ -z "$LIVE_D" ] && [ -x /usr/local/bin/aidluxctl ]; then
    /usr/local/bin/aidluxctl start >/dev/null 2>&1 || true
    for _ in $(seq 1 50); do
      LIVE_D=$(find_live_display || true)
      [ -n "$LIVE_D" ] && break
      sleep 0.3
    done
  fi
  if [ -n "$LIVE_D" ]; then
    export DISPLAY="$LIVE_D"
  elif [ -x /usr/local/bin/aidluxctl ]; then
    export DISPLAY=":1"
  else
    export DISPLAY=":0"
  fi
fi

PANEL_PY=""
# AidLux (Ubuntu 22.04 Tk 8.6.12) 的系统 /usr/bin/python3 在 create_polygon(..., smooth=True) 处会 SIGSEGV，
# 因此 AidLux 上优先使用 conda 环境的 Tk；树莓派上优先选择系统 Python3（自带 Xft/Noto CJK 矢量字体支持）。
if [ -x /usr/local/bin/aidluxctl ]; then
  cands=("$HOME/miniconda3/envs/alohamini_host/bin/python" "/usr/bin/python3" "python3")
else
  cands=("/usr/bin/python3" "python3" "$HOME/miniconda3/envs/alohamini_host/bin/python")
fi
for cand in "${cands[@]}"; do
  if command -v "$cand" >/dev/null 2>&1 || [ -x "$cand" ]; then
    if "$cand" -c "import tkinter" >/dev/null 2>&1; then
      PANEL_PY="$cand"
      break
    fi
  fi
done
[ -n "$PANEL_PY" ] || PANEL_PY="/usr/bin/python3"

OLD_PIDS=$(ps -eo pid,args | awk -v me="$$" -v par="$PPID" '/duel_panel\.py/ && $1 != me && $1 != par && $0 !~ /awk/ {print $1}')
[ -n "$OLD_PIDS" ] && kill $OLD_PIDS 2>/dev/null || true

exec "$PANEL_PY" "$ONBOARD_DIR/duel_panel.py" --fullscreen "$@"
