#!/usr/bin/env bash
# 为犀牛派 X1 (AidLux Ubuntu 22.04) 安装 AlohaMini 击剑控制栈与全屏触屏面板开机自启
set -euo pipefail

USER_HOME="${HOME:-/home/aidlux}"
ONBOARD_DIR="${ONBOARD_DIR:-$USER_HOME/alohamini-duel-onboard}"
RUN_USER="${USER:-$(id -un)}"

mkdir -p "$USER_HOME/.config/autostart"
cat > "$USER_HOME/.config/autostart/alohamini-duel-panel.desktop" << EOF
[Desktop Entry]
Type=Application
Name=击剑博弈 (B 车·右手剑)
Comment=AlohaMini 端侧击剑博弈全屏触屏控制台
Exec=/bin/bash $ONBOARD_DIR/launch_panel.sh
Icon=applications-games
Terminal=false
Categories=Utility;
X-GNOME-Autostart-enabled=true
EOF
chmod +x "$USER_HOME/.config/autostart/alohamini-duel-panel.desktop"

SERVICE_FILE="/etc/systemd/system/alohamini-duel-onboard.service"
sudo tee "$SERVICE_FILE" >/dev/null << EOF
[Unit]
Description=AlohaMini Onboard Fencing Control Stack
After=network-online.target docker.service
Wants=network-online.target docker.service

[Service]
Type=oneshot
RemainAfterExit=yes
User=$RUN_USER
WorkingDirectory=$ONBOARD_DIR
Environment=HOME=$USER_HOME
Environment=ONBOARD_DIR=$ONBOARD_DIR
ExecStart=/bin/bash $ONBOARD_DIR/start_onboard.sh
ExecStop=/bin/bash $ONBOARD_DIR/estop_onboard.sh

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable alohamini-duel-onboard.service
if systemctl list-unit-files | grep -q '^desktop-auto-start\.service'; then
  sudo systemctl enable desktop-auto-start.service || true
fi

echo "[install_rhinopi_autostart] 已配置开机自启："
echo "  - systemd: alohamini-duel-onboard.service (User=$RUN_USER)"
echo "  - desktop: $USER_HOME/.config/autostart/alohamini-duel-panel.desktop"
