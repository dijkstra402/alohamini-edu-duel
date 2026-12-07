#!/usr/bin/env bash
# Deploy an arena map bundle (map.pgm, map.yaml, arena.yaml, manifest.json) + switch robot to MAP_FREE=0
# Usage: deploy_arena_map.sh <user@host> <map_dir> [peer_ip]
set -euo pipefail

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <user@host> <map_dir> [peer_ip]" >&2
  exit 1
fi

TARGET="$1"
MAP_DIR="$2"
PEER_IP="${3:-}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
ONBOARD_DUEL="$REPO_ROOT/ros2/src/alohamini_duel/alohamini_duel/onboard_duel.py"
START_SH="$SCRIPT_DIR/start_onboard.sh"

for req in map.pgm map.yaml arena.yaml manifest.json; do
  if [ ! -f "$MAP_DIR/$req" ]; then
    echo "Missing required file: $MAP_DIR/$req" >&2
    exit 1
  fi
done

echo "[deploy-map] Uploading map bundle from $MAP_DIR to $TARGET:~/alohamini-duel-onboard/field ..."
ssh "$TARGET" 'mkdir -p ~/alohamini-duel-onboard/field && if [ ! -d ~/alohamini-duel-onboard/field.bak_prev ] && [ -f ~/alohamini-duel-onboard/field/map.yaml ]; then cp -a ~/alohamini-duel-onboard/field ~/alohamini-duel-onboard/field.bak_prev; fi'
scp "$MAP_DIR/map.pgm" "$MAP_DIR/map.yaml" "$MAP_DIR/arena.yaml" "$MAP_DIR/manifest.json" "$TARGET:~/alohamini-duel-onboard/field/"

echo "[deploy-map] Updating start_onboard.sh and onboard_duel.py on $TARGET ..."
scp "$START_SH" "$TARGET:~/alohamini-duel-onboard/start_onboard.sh"
scp "$ONBOARD_DUEL" "$TARGET:~/alohamini-duel-onboard/overlay_install/alohamini_duel/lib/python3.10/site-packages/alohamini_duel/onboard_duel.py"

ssh "$TARGET" "chmod +x ~/alohamini-duel-onboard/start_onboard.sh && python3 - << 'PY'
from pathlib import Path
env_p = Path.home() / 'alohamini-duel-onboard' / 'config.env'
lines = [l for l in env_p.read_text(encoding='utf-8').splitlines() if not l.startswith(('MAP_FREE=', 'PEER_IP=')) and (not '${PEER_IP}' or not l.startswith('DEFAULT_PEER_IP='))]
lines.append('MAP_FREE=0')
if '${PEER_IP}':
    lines.append('PEER_IP=${PEER_IP}')
    lines.append('DEFAULT_PEER_IP=${PEER_IP}')
env_p.write_text('\n'.join(lines) + '\n', encoding='utf-8')
PY
sudo systemctl restart alohamini-duel-onboard.service || bash ~/alohamini-duel-onboard/start_onboard.sh"

echo "[deploy-map] Done! Check http://${TARGET#*@}:8765/"
