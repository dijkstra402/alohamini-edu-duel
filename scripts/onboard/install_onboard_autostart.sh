#!/usr/bin/env bash
# 为树莓派 5 / 犀牛派 X1 安装 AlohaMini 击剑控制栈与触屏面板开机自启（含开机自动等网 + 免密 systemd 支持）
set -euo pipefail

USER_HOME="${HOME:-/home/$(id -un)}"
ONBOARD_DIR="${ONBOARD_DIR:-$USER_HOME/alohamini-duel-onboard}"
RUN_USER="${USER:-$(id -un)}"

if [ -f "$ONBOARD_DIR/config.env" ]; then
  # shellcheck source=/dev/null
  source "$ONBOARD_DIR/config.env"
fi
ROLE_NAME="${ROLE_NAME:-击剑博弈}"

# 1. 若当前用户尚不能免密运行 sudo docker（如 RhinoPi aidlux），安装最小权限 sudoers.d 规则防止 systemd 卡死
if ! sudo -n docker ps >/dev/null 2>&1; then
  SUDOERS_TMP=$(mktemp)
  trap 'rm -f "$SUDOERS_TMP"' EXIT
  DOCKER_BIN=$(command -v docker || echo /usr/bin/docker)
  IW_BIN=$(command -v iw || echo /usr/sbin/iw)
  TEE_BIN=$(command -v tee || echo /usr/bin/tee)
  RENICE_BIN=$(command -v renice || echo /usr/bin/renice)
  IONICE_BIN=$(command -v ionice || echo /usr/bin/ionice)
  PKILL_BIN=$(command -v pkill || echo /usr/bin/pkill)
  cat > "$SUDOERS_TMP" << EOF
$RUN_USER ALL=(root) NOPASSWD: $DOCKER_BIN, $IW_BIN, $TEE_BIN, $RENICE_BIN, $IONICE_BIN, $PKILL_BIN
EOF
  sudo visudo -cf "$SUDOERS_TMP"
  sudo install -m 0440 -o root -g root "$SUDOERS_TMP" /etc/sudoers.d/alohamini-onboard
fi

# 2. 桌面自启全屏触屏控制面板
mkdir -p "$USER_HOME/.config/autostart"
cat > "$USER_HOME/.config/autostart/alohamini-duel-panel.desktop" << EOF
[Desktop Entry]
Type=Application
Name=击剑博弈 ($ROLE_NAME)
Comment=AlohaMini 端侧击剑博弈触屏控制台
Exec=/bin/bash $ONBOARD_DIR/launch_panel.sh
Icon=applications-games
Terminal=false
Categories=Utility;
X-GNOME-Autostart-enabled=true
EOF
chmod +x "$USER_HOME/.config/autostart/alohamini-duel-panel.desktop"

# 3. systemd 服务：开机自动等 Wi-Fi 就绪并拉起传感器、host、视觉与 8765 手机端/引擎
SERVICE_FILE="/etc/systemd/system/alohamini-duel-onboard.service"
sudo tee "$SERVICE_FILE" >/dev/null << EOF
[Unit]
Description=AlohaMini Onboard Fencing Control Stack
After=network.target docker.service
Wants=docker.service
StartLimitIntervalSec=900
StartLimitBurst=5

[Service]
Type=oneshot
RemainAfterExit=yes
TimeoutStartSec=480
Restart=on-failure
RestartSec=15
User=$RUN_USER
WorkingDirectory=$ONBOARD_DIR
Environment=HOME=$USER_HOME
Environment=ONBOARD_DIR=$ONBOARD_DIR
Environment=WAIT_FOR_WIFI=45
ExecStartPre=/bin/sleep 4
ExecStart=/bin/bash $ONBOARD_DIR/start_onboard.sh
ExecStop=/bin/bash $ONBOARD_DIR/estop_onboard.sh

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable alohamini-duel-onboard.service

# 4. systemd 服务：宿主机面板唤醒守护（手机网页点「唤醒屏幕」时立即拉起/置顶触屏面板）
WATCHDOG_FILE="/etc/systemd/system/alohamini-panel-watchdog.service"
sudo tee "$WATCHDOG_FILE" >/dev/null << EOF
[Unit]
Description=AlohaMini Touch Panel Wakeup Watchdog
After=network.target

[Service]
Type=simple
Restart=always
RestartSec=2
Environment=ONBOARD_DIR=$ONBOARD_DIR
ExecStart=/usr/bin/python3 $ONBOARD_DIR/panel_watchdog.py

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now alohamini-panel-watchdog.service
if systemctl list-unit-files | grep -q '^desktop-auto-start\.service'; then
  sudo systemctl enable desktop-auto-start.service || true
fi

echo "[install_onboard_autostart] 已配置开机自启："
echo "  - systemd: alohamini-duel-onboard.service (User=$RUN_USER, WAIT_FOR_WIFI=45s)"
echo "  - systemd: alohamini-panel-watchdog.service (root -> $RUN_USER display wakeup)"
echo "  - desktop: $USER_HOME/.config/autostart/alohamini-duel-panel.desktop"
