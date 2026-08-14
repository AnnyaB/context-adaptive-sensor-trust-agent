#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

SCENARIOS="${1:-all}"
if [[ ! "$SCENARIOS" =~ ^(all|[1-3](,[1-3])*)$ ]]; then
  echo "usage: bash webots/run_demo_macos.sh [all|1|2|3|1,2]" >&2
  exit 2
fi
export LEC_DEMO_SCENARIOS="$SCENARIOS"

WEBOTS_APP=""
for candidate in "$HOME/Applications/Webots.app" "/Applications/Webots.app"; do
  if [[ -x "$candidate/Contents/MacOS/webots" ]] && \
     [[ -f "$candidate/Contents/projects/samples/environments/indoor/worlds/complete_apartment.wbt" ]]; then
    WEBOTS_APP="$candidate"
    break
  fi
done

if [[ -z "$WEBOTS_APP" ]]; then
  cat >&2 <<'EOF'
Full Webots R2025a installation not found.
Expected an app containing:
  Contents/MacOS/webots
  Contents/projects/samples/environments/indoor/worlds/complete_apartment.wbt
Install the official Cyberbotics R2025a DMG into ~/Applications or /Applications.
EOF
  exit 1
fi

export WEBOTS_HOME="$WEBOTS_APP/Contents"

echo "[launcher] Webots: $WEBOTS_APP"
echo "[launcher] WEBOTS_HOME: $WEBOTS_HOME"
echo "[launcher] scenarios: $LEC_DEMO_SCENARIOS"
python3 "$REPO_ROOT/webots/build_complete_apartment.py"

echo "[launcher] starting complete-apartment sensor-trust demo"
exec "$WEBOTS_APP/Contents/MacOS/webots" \
  --mode=realtime \
  "$REPO_ROOT/webots/worlds/sensor_trust_complete_apartment.wbt"
