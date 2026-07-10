#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-humble}"
CONFIG="${SURROUND_VIEW_CONFIG:-$HOME/.config/surround_view/config/vehicle.yaml}"

if [[ "$(basename "$(dirname "$ROOT")")" == "src" ]]; then
  WORKSPACE="$(cd "$ROOT/../.." && pwd)"
else
  WORKSPACE="${SURROUND_VIEW_WS:-$HOME/ros2_ws}"
fi

if [[ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  echo "[FAIL] ROS2 $ROS_DISTRO가 없습니다. $ROOT/scripts/install_vehicle.sh를 실행하세요." >&2
  exit 2
fi
if [[ ! -f "$WORKSPACE/install/setup.bash" ]]; then
  echo "[FAIL] 빌드 결과가 없습니다. $ROOT/scripts/install_vehicle.sh를 실행하세요." >&2
  exit 2
fi
if [[ ! -f "$CONFIG" ]]; then
  echo "[FAIL] 설정 파일이 없습니다: $CONFIG. 설치 스크립트를 다시 실행하세요." >&2
  exit 2
fi

source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$WORKSPACE/install/setup.bash"
exec ros2 run surround_view surround-ui --config "$CONFIG"
