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

PANEL_SCRIPT="$ONBOARD_DIR/duel_panel.py"
PANEL_PY=""
if [ -x /usr/local/bin/aidluxctl ]; then
  if [ -f "$ONBOARD_DIR/duel_panel_rhino.py" ]; then
    # 犀牛派专属优化版已过滤 Noto Color Emoji，可安全使用系统 Python3 的 Xft/Noto Sans CJK SC 矢量字体
    PANEL_SCRIPT="$ONBOARD_DIR/duel_panel_rhino.py"
    cands=("/usr/bin/python3" "python3" "$HOME/miniconda3/envs/alohamini_host/bin/python")
  else
    # 原版 duel_panel.py 含高区彩色 Emoji，AidLux libxft2 2.3.4 下系统 Tk 会 SIGSEGV，回退 conda Tk
    cands=("$HOME/miniconda3/envs/alohamini_host/bin/python" "/usr/bin/python3" "python3")
  fi
else
  # 树莓派 5 保持原版 duel_panel.py 与既有 Python 优先级不变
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

OLD_PIDS=$(ps -eo pid,args | awk -v me="$$" -v par="$PPID" '/duel_panel(_rhino)?\.py/ && $1 != me && $1 != par && $0 !~ /awk/ {print $1}')
[ -n "$OLD_PIDS" ] && kill $OLD_PIDS 2>/dev/null || true

exec "$PANEL_PY" "$PANEL_SCRIPT" --fullscreen "$@"
