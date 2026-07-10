#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-humble}"

if [[ "$(basename "$(dirname "$ROOT")")" == "src" ]]; then
  WORKSPACE="$(cd "$ROOT/../.." && pwd)"
else
  WORKSPACE="${SURROUND_VIEW_WS:-$HOME/ros2_ws}"
fi

git -C "$ROOT" pull --ff-only
source "/opt/ros/$ROS_DISTRO/setup.bash"
cd "$WORKSPACE"
colcon build --symlink-install --packages-select surround_view
"$ROOT/scripts/vehicle_smoke_test.sh"
echo "[OK] 갱신 완료. 실행: $ROOT/scripts/run_ui.sh"
