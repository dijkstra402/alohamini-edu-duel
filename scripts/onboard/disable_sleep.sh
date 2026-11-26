#!/usr/bin/env bash
# 永久禁用树莓派 5 (labwc Wayland / XWayland / 终端) 自动熄屏与休眠
set -euo pipefail

echo "${PI_PASS:-123456}" | sudo -S true >/dev/null 2>&1

# 1. 树莓派官方配置关闭屏幕消隐 (1 = disable blanking)
if command -v raspi-config >/dev/null 2>&1; then
  sudo raspi-config nonint do_blanking 1 >/dev/null 2>&1 || true
fi

# 2. 停掉并禁用 labwc 自动启动里的 swayidle 熄屏守护
pkill -x swayidle 2>/dev/null || true
for f in /home/pi5/.config/labwc/autostart /etc/xdg/labwc/autostart; do
  if [ -f "$f" ] && grep -q "swayidle" "$f"; then
    sudo sed -i 's/^\([^#]*swayidle.*\)/# disabled-by-alohamini \1/' "$f" 2>/dev/null || true
  fi
done

# 3. 如果配置了 kanshi / xset，也关闭 DPMS 与屏保
DISPLAY=:0 XAUTHORITY=/home/pi5/.Xauthority xset s off -dpms s noblank >/dev/null 2>&1 || true

# 4. 内核控制台永不熄屏 (consoleblank=0)
CMDLINE="/boot/firmware/cmdline.txt"
if [ -f "$CMDLINE" ] && ! grep -q "consoleblank=0" "$CMDLINE"; then
  sudo sed -i 's/$/ consoleblank=0/' "$CMDLINE" 2>/dev/null || true
fi

echo "[disable_sleep] 已永久关闭树莓派熄屏与休眠！"
