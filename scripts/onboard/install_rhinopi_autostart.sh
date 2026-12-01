#!/usr/bin/env bash
# 为犀牛派 X1 (AidLux Ubuntu 22.04) 安装 AlohaMini 开机自启（委托通用脚本）
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec /bin/bash "$SCRIPT_DIR/install_onboard_autostart.sh" "$@"
