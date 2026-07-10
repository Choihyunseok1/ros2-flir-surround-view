#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-humble}"

if [[ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  echo "[FAIL] ROS2 $ROS_DISTRO가 /opt/ros/$ROS_DISTRO에 없습니다. ROS2를 먼저 설치하세요." >&2
  exit 2
fi

echo "[1/5] 시스템 의존성 설치"
sudo apt-get update
sudo apt-get install -y \
  "ros-$ROS_DISTRO-cv-bridge" \
  "ros-$ROS_DISTRO-message-filters" \
  python3-opencv \
  python3-yaml \
  python3-pytest \
  python3-tk

if [[ "$(basename "$(dirname "$ROOT")")" == "src" ]]; then
  WORKSPACE="$(cd "$ROOT/../.." && pwd)"
else
  WORKSPACE="${SURROUND_VIEW_WS:-$HOME/ros2_ws}"
  mkdir -p "$WORKSPACE/src"
  ln -sfn "$ROOT" "$WORKSPACE/src/ros2-flir-surround-view"
fi

echo "[2/5] ROS dependency 확인"
source "/opt/ros/$ROS_DISTRO/setup.bash"
rosdep install --from-paths "$WORKSPACE/src" --ignore-src -r -y

echo "[3/5] surround_view 빌드"
cd "$WORKSPACE"
colcon build --symlink-install --packages-select surround_view

echo "[4/5] 사용자 설정 준비"
CONFIG_DIR="$HOME/.config/surround_view/config"
mkdir -p "$CONFIG_DIR" "$HOME/surround_capture" "$HOME/.ros/surround_view"
if [[ ! -f "$CONFIG_DIR/vehicle.yaml" ]]; then
  cp "$ROOT/config/vehicle.yaml" "$CONFIG_DIR/vehicle.yaml"
  echo "[OK] 기본 설정 생성: $CONFIG_DIR/vehicle.yaml"
else
  echo "[OK] 기존 사용자 설정 보존: $CONFIG_DIR/vehicle.yaml"
fi
cp "$ROOT/flir_intrinsic_calibration.txt" "$HOME/.config/surround_view/flir_intrinsic_calibration.txt"

echo "[5/5] 실행 아이콘 설치"
mkdir -p "$HOME/.local/bin" "$HOME/.local/share/applications"
ln -sfn "$ROOT/scripts/run_ui.sh" "$HOME/.local/bin/surround-view-ui"
cat > "$HOME/.local/share/applications/surround-view.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=FLIR Surround View
Comment=Parking surround-view calibration and runtime
Exec=$HOME/.local/bin/surround-view-ui
Terminal=false
Categories=Education;Utility;
EOF

echo
echo "[OK] 설치 완료"
echo "실행: $HOME/.local/bin/surround-view-ui"
echo "설정: $CONFIG_DIR/vehicle.yaml"
