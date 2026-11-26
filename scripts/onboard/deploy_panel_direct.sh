#!/usr/bin/env bash
# 一键将美化版 duel_panel.py 推送到两台树莓派并热重启触屏界面（零 Docker 重启，3 秒生效）
# 用法：Mac 连入 Wi-Fi「AlohaMini-Duel」(密码 alohamini2026) 后直接运行本脚本
#       也可通过参数指定自定义 IP：bash deploy_panel_direct.sh 192.168.3.63 192.168.3.60
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PANEL_PY="$SCRIPT_DIR/duel_panel.py"
IPS=("${1:-10.42.0.1}" "${2:-10.42.0.2}")

for ip in "${IPS[@]}"; do
  echo "=== 同步并热重启 $ip 触屏面板 ==="
  IP="$ip" PANEL="$PANEL_PY" expect << 'EXP'
set ip $env(IP); set panel $env(PANEL); set timeout 25
spawn scp -o StrictHostKeyChecking=no -o PreferredAuthentications=password -o PubkeyAuthentication=no -o ConnectTimeout=10 $panel pi5@$ip:/home/pi5/alohamini-duel-onboard/duel_panel.py
expect {
  "password:" { send "123456\r"; exp_continue }
  timeout { puts "\nSCP_TIMEOUT_$ip"; exit 1 }
  eof
}
lassign [wait] pid spawnid os_error rc
if {$rc != 0} { exit $rc }

spawn ssh -o StrictHostKeyChecking=no -o PreferredAuthentications=password -o PubkeyAuthentication=no -o ConnectTimeout=10 pi5@$ip {
  chmod +x /home/pi5/alohamini-duel-onboard/duel_panel.py
  pkill -f '^python3.*duel_panel\.py' 2>/dev/null || true
  sleep 0.5
  DISPLAY=:0 WAYLAND_DISPLAY=wayland-0 XAUTHORITY=/home/pi5/.Xauthority XDG_RUNTIME_DIR=/run/user/1000 setsid python3 /home/pi5/alohamini-duel-onboard/duel_panel.py </dev/null >/tmp/duel-panel.log 2>&1 &
  sleep 1.0
  pgrep -af '^python3.*duel_panel\.py' && echo "PANEL_RELOADED_OK"
}
expect {
  "password:" { send "123456\r"; exp_continue }
  timeout { puts "\nSSH_TIMEOUT_$ip"; exit 1 }
  eof
}
lassign [wait] pid spawnid os_error rc
exit $rc
EXP
done
echo "全部完成！两块树莓派屏幕已切换为新版高颜值控制台。"
