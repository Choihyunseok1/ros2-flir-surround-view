# ROS2 FLIR Parking Surround View

ROS2 Humble 차량 PC에서 동일 모델 FLIR 카메라 여러 대의 영상을 평면 homography로 정렬하는 수업용 주차 surround-view MVP입니다. 기본 설정은 7대지만 `cameras` 목록은 2대 이상이면 자유롭게 증감할 수 있습니다.

📘 **상세 실차 작업서:** [ROS2 FLIR Surround View 실차 설치·보정 가이드북 PDF](docs/guidebook/ROS2_FLIR_Surround_View_실차_가이드북.pdf) — 실제 UI 화면, 7대 예시 과정, BEV 직접 조정, 실패 진단과 현장 팁을 포함한 A4 28쪽 문서입니다.

![7-camera synthetic calibration 결과](sample_data/result_preview.jpg)

정밀 3D 측정, 차량 자세 추정, 자율주차 제어를 목표로 하지 않습니다. 평평한 바닥에서 카메라를 고정한 뒤, 큰 체커보드형 바닥 격자를 한 번 촬영하고 저장된 homography를 계속 재사용하는 구조입니다.

## 실차에서 가장 빠른 시작

최초 한 번만 실행합니다.

```bash
cd ~/ros2_ws/src/ros2-flir-surround-view
./scripts/install_vehicle.sh
```

이후에는 앱 메뉴의 **FLIR Surround View** 또는 아래 명령으로 통합 UI만 엽니다.

```bash
~/.local/bin/surround-view-ui
```

UI의 기본 순서는 **1. 카메라 촬영 → 2. 자동 보정 → 3. 실시간 시작**입니다. 사용자가 ROS 명령으로 이미지를 따로 저장하거나 homography/extrinsic을 입력할 필요가 없습니다. 카메라 수, 이름, topic, 이미지 경로, 출력 크기는 **간편 설정** 표에서 바꿉니다. **전체 카메라 화면 확인**은 설정된 모든 카메라의 최신 촬영 화면, topic, path, intrinsic, 보정 방식을 한 번에 카드로 보여줍니다. 실시간 시작 후에는 발행 BEV를 같은 UI 오른쪽에 약 3 FPS로 표시하므로 별도 rqt 창도 필수가 아닙니다. 자세한 한 장 설명은 [`QUICKSTART_KO.md`](QUICKSTART_KO.md), 오류별 조치는 [`docs/FAILURE_GUIDE_KO.md`](docs/FAILURE_GUIDE_KO.md)를 참고합니다.

자동 결과에서 경계 일부만 어긋나면 **BEV에서 카메라 맞추기**를 엽니다. 합성 BEV 위에 선택 카메라의 실제 투영 경계와 네 모서리가 표시됩니다. 레이어 드래그는 이동, 모서리 드래그는 perspective, 휠은 0.25° 회전이며 ±0.5% 크기 버튼도 제공합니다. 저장하면 해당 homography와 전체 preview가 즉시 갱신됩니다. 어떤 카메라가 `grid`, `feature`, `manual`, `bev_tuned` 중 어느 방식으로 맞춰졌는지도 메인 표에서 확인할 수 있습니다.

## 주요 기능

- 체커보드 내부 격자점 자동 검출 및 공통 BEV 좌표로 직접 정렬
- 전체 격자를 못 보는 카메라는 겹치는 카메라와 SIFT 특징점 자동 매칭 후 RANSAC 연결
- 자동 연결 실패 시에만 두 영상의 같은 점을 번호 순서대로 최소 4개 지정하는 GUI
- 어긋난 카메라 한 대만 선택해 다시 맞추는 간단한 보정 GUI
- feather blending, 간단한 노출 보상, 중앙 차량 영역 가리기
- 카메라별 planar homography를 YAML로 저장하고 다음 실행부터 즉시 재사용
- 저장 이미지 offline 합성과 ROS2 동기화 구독/발행 모드
- 제공된 FLIR intrinsic txt 파싱 및 입력 해상도에 맞춘 자동 스케일링
- ROS topic 전체에서 timestamp가 맞는 calibration 프레임 자동 촬영
- 설치·config·빌드·실행 아이콘을 준비하는 차량용 자동 설치 스크립트
- 카메라별 영상 품질, topic, timestamp, calibration 상태와 해결 조치를 출력하는 doctor
- 출력→원본 one-pass remap과 정규화 feather weight 캐시를 이용한 실시간 최적화

## 보정 흐름

```text
intrinsic 왜곡 보정
        ↓
체커보드 9×6 내부점 자동 검출 ── 성공 ──> 공통 BEV homography
        │
        └─ 실패 ──> 이미 보정된 이웃 영상과 SIFT/RANSAC 자동 연결
                          │
                          └─ 실패한 카메라만 최소 수동 대응점 GUI
                                            ↓
                                  즉시 합성 preview + YAML 저장
```

반복 무늬의 잘못된 대응을 줄이기 위해 `findChessboardCornersSB`와 고전 체커보드 검출을 우선 사용합니다. 완전한 격자를 보는 카메라가 적어도 한 대는 있어야 BEV 좌표계가 정해집니다. 다른 카메라는 전체 격자를 보지 않아도 이미 보정된 카메라와 바닥 특징이 충분히 겹치면 자동으로 연결됩니다.

## 설치

Ubuntu 22.04와 ROS2 Humble 기준입니다.

위의 `scripts/install_vehicle.sh`가 아래 과정을 모두 자동 수행합니다. 수동 설치가 필요한 경우에만 다음 명령을 사용합니다.

```bash
sudo apt update
sudo apt install -y \
  ros-humble-cv-bridge \
  ros-humble-message-filters \
  python3-opencv \
  python3-yaml \
  python3-pytest \
  python3-tk

mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Choihyunseok1/ros2-flir-surround-view.git
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select surround_view
source install/setup.bash
```

ROS가 없는 PC에서 sample/offline 기능만 확인할 때는 다음으로 충분합니다.

```bash
python3 -m pip install -r requirements.txt
python3 -m pip install -e .
```

## 차량 설정

[`config/vehicle.yaml`](config/vehicle.yaml)을 복사해 사용합니다. 평소 바꿀 항목은 카메라의 `name`, `topic`, 저장 영상 `path`, 그리고 `output.size` 정도입니다.

자동 설치 후 실제 사용자 설정은 `~/.config/surround_view/config/vehicle.yaml`에 있으며, git pull이나 재설치가 기존 설정을 덮어쓰지 않습니다. UI의 **간편 설정**을 쓰는 것이 가장 빠릅니다.

```yaml
intrinsic_file: ../flir_intrinsic_calibration.txt
calibration_file: ~/.ros/surround_view/calibration.yaml

cameras:
  - {name: front, topic: /flir/front/image_raw, path: ~/surround_capture/front.png, intrinsic: 0}
  # 같은 형식으로 필요한 카메라 수만큼 나열

output:
  size: [1024, 1024]
  topic: /surround_view/image
  car_mask: [[400, 376], [624, 376], [624, 648], [400, 648]]
```

제공된 `flir_intrinsic_calibration.txt`에는 1920×1200 calibration 3개가 있습니다. 현재 차량 설정은 동일 모델 카메라라는 전제에 따라 7대 모두 `Camera 0`의 K/D를 사용합니다. 모든 `intrinsic: 0`을 그대로 두면 됩니다. 실제로 렌즈 편차를 따로 측정한 뒤에는 serial 또는 0/1/2 인덱스를 카메라별로 지정할 수도 있습니다.

카메라 수를 변경할 때는 `cameras`와 `calibration.manual_pairs`만 같이 수정합니다. `manual_pairs`는 자동 연결이 실패했을 때 실제 영상이 겹치는 이웃 순서입니다.

## 자동 calibration

### 1. 바닥 격자 준비와 촬영

기본값은 내부 교차점 9×6, 즉 검정/흰색 사각형 10×7인 체커보드입니다. 가능한 한 크게 인쇄하거나 테이프로 만들고 평평한 바닥에 둡니다. 대칭 격자의 180° 방향 모호성을 자동 제거하려면 `origin_px`에 대응할 기준 모서리 바깥쪽에 빨간 테이프나 빨간 원 하나를 붙입니다. 프로그램이 각 영상에서 이 빨간 방향 마커와 가장 가까운 내부점을 공통 BEV 원점으로 사용합니다.

- `inner_corners`: 내부 교차점 개수
- `square_size_m`: 한 칸의 실제 변 길이
- `pixels_per_meter`: 결과 BEV에서 1 m를 표현할 픽셀 수
- `origin_px`: 첫 내부 교차점이 놓일 결과 픽셀 좌표
- `orientation_marker: red`: 빨간 기준 마커 자동 검출. 마커가 없으면 격자 보정은 계속하지만 preview에서 뒤집힘 확인 경고

모든 카메라가 전체 격자를 볼 필요는 없지만, 적어도 한 대는 9×6 내부점을 모두 보아야 합니다. 이웃 카메라끼리는 체커보드 테두리, 바닥 얼룩, 테이프 표시처럼 구별 가능한 부분이 겹치게 설치하는 것이 좋습니다.

UI의 **1. 카메라 촬영**은 모든 ROS Image topic에서 최신 프레임을 모으고 timestamp 차이가 `runtime.sync_slop_sec` 이내일 때만 각 `cameras[].path`에 원자적으로 저장합니다. topic을 못 받거나 timestamp가 안 맞으면 실패한 카메라 이름, 실제 시간 차이와 조치를 표시합니다. CLI는 다음과 같습니다.

```bash
ros2 run surround_view surround-capture \
  --config ~/.config/surround_view/config/vehicle.yaml
```

### 2. 자동 실행

```bash
ros2 run surround_view surround-calibrate \
  --config ~/ros2_ws/src/ros2-flir-surround-view/config/vehicle.yaml
```

성공하면 즉시 합성 창이 열리고 다음 파일이 생깁니다.

- `~/.ros/surround_view/calibration.yaml`: 카메라별 homography와 검출 방식/오차
- `~/.ros/surround_view/preview.jpg`: 전체 합성 결과

모니터가 없는 차량 PC에서는 `--no-gui`를 붙입니다. preview 파일은 그대로 생성됩니다.

통합 UI에서 실행하면 preview 파일을 저장한 뒤 같은 화면 오른쪽에 자동 표시합니다. 격자 검출이 실패하면 카메라별 밝기, 대비, 선명도와 예상 원인이 로그에 표시됩니다.

## 최소 수동 보정

자동 특징점 연결에 실패한 카메라가 있을 때만 `--manual`을 붙여 다시 실행합니다.

```bash
ros2 run surround_view surround-calibrate \
  --config ~/ros2_ws/src/ros2-flir-surround-view/config/vehicle.yaml \
  --manual
```

GUI 왼쪽 영상에서 바닥점을 클릭하고 오른쪽 영상에서 같은 점을 클릭하면 양쪽에 같은 번호가 표시됩니다. 최소 4쌍을 넓게 퍼뜨려 지정한 뒤 Enter를 누릅니다. `U`는 마지막 점 취소, `Esc`는 중단입니다. 모든 격자점을 찍거나 좌표/extrinsic 값을 입력할 필요가 없습니다.

전체 preview에서 특정 카메라 경계만 어긋났다면 그 카메라만 이웃 기준으로 다시 맞춥니다.

가장 직관적인 방법은 통합 UI의 **BEV에서 카메라 맞추기**입니다. 선택 레이어를 55% 강조한 상태에서 바닥 선을 직접 맞추고, 카메라별 자동값 복원과 마지막 조작 취소를 사용할 수 있습니다. CLI로 편집기를 직접 열 수도 있습니다.

```bash
ros2 run surround_view surround-bev-tune \
  --config ~/.config/surround_view/config/vehicle.yaml
```

두 원본 영상의 같은 점을 번호로 지정하는 방식이 더 편할 때는 기존 `surround-refine`을 사용합니다.

```bash
ros2 run surround_view surround-refine \
  --config ~/ros2_ws/src/ros2-flir-surround-view/config/vehicle.yaml \
  --pair right_rear,rear
```

첫 번째 이름이 수정할 카메라, 두 번째 이름이 기준 카메라입니다. 저장된 calibration과 preview가 바로 갱신됩니다.

## Offline 실행

config의 각 `path`에 저장된 영상을 읽어, calibration을 다시 하지 않고 한 장의 BEV를 만듭니다.

```bash
ros2 run surround_view surround-offline \
  --config ~/ros2_ws/src/ros2-flir-surround-view/config/vehicle.yaml \
  --output ~/surround_result.jpg \
  --show
```

창이 필요 없으면 `--show`를 생략합니다.

## ROS2 실시간 실행

저장된 calibration이 있는 상태에서 실행합니다.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch surround_view surround_view.launch.py \
  config:=~/ros2_ws/src/ros2-flir-surround-view/config/vehicle.yaml
```

노드는 config에 나열된 모든 `sensor_msgs/msg/Image` topic을 약 120 ms 범위에서 동기화하고 `/surround_view/image`로 `bgr8` 결과를 발행합니다.

```bash
ros2 run rqt_image_view rqt_image_view /surround_view/image
```

카메라 topic에 `header.stamp`가 없거나 서로 다른 PC 시간을 사용하면 동기화 callback이 실행되지 않습니다. FLIR 드라이버에서 같은 차량 PC 시간을 넣거나 시간 동기화를 먼저 맞춰야 합니다.

## 진단과 성능 확인

UI의 **전체 진단**은 config, 동일 intrinsic, 저장 영상과 품질, calibration 무결성, 예상 캐시 메모리, 실제 ROS topic/type을 한 번에 검사합니다. `[FAIL]` 또는 `[WARN]` 줄의 `조치:`를 따르면 됩니다.

```bash
ros2 run surround_view surround-doctor \
  --config ~/.config/surround_view/config/vehicle.yaml \
  --ros

ros2 run surround_view surround-benchmark \
  --config ~/.config/surround_view/config/vehicle.yaml \
  --frames 30
```

실시간 합성은 calibration 때의 undistorted 좌표를 그대로 유지하면서, 최초 프레임에 출력 픽셀에서 원본 왜곡 영상으로 가는 고정 remap을 계산합니다. feather alpha도 전체 카메라에 대해 미리 정규화합니다. 이후에는 카메라당 `cv2.remap` 한 번과 OpenCV C++ 누산만 수행하며 distance transform, homography 계산, 전체 입력 undistort를 반복하지 않습니다. committed 7-camera 1280×960 sample은 현재 개발 환경에서 캐시 생성 약 0.7~0.9초, 캐시 약 82 MiB, 반복 실행 시 약 6~9 FPS 중앙값이 확인됐습니다. 실제 FPS는 차량 CPU 부하와 출력 크기에 따라 달라집니다.

## Synthetic sample과 테스트

저장소에는 7-camera 입력, 계산된 calibration, ground truth, 결과 preview가 `sample_data/`에 포함되어 있습니다. 새로 생성해 전체 과정을 재검증할 수 있습니다.

```bash
surround-generate-sample --output /tmp/surround_sample --cameras 7
surround-offline \
  --config /tmp/surround_sample/sample.yaml \
  --output /tmp/surround_sample/offline.jpg
python3 -m pytest -q
```

현재 sample의 7대 격자 재투영 오차는 카메라별 약 0.11–0.32 px입니다. 테스트는 다음을 확인합니다.

- 제공된 FLIR intrinsic txt 파싱과 동일 intrinsic 재사용
- 7대 자동 격자 calibration 및 feather 합성
- 한 대의 격자 검출이 실패한 경우 특징점 폴백 연결
- calibration YAML 저장/재로딩
- offline CLI 출력 및 중앙 차량 마스크
- remap/feather 캐시 재사용과 one-pass intrinsic distortion mapping
- doctor의 설정·영상·calibration 진단

ROS가 설치된 셸과 Conda Python을 섞어 pytest 플러그인 충돌이 나면 다음처럼 프로젝트 Python으로 실행합니다.

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q
```

## 범위와 주의사항

- 바닥을 하나의 평면으로 가정하므로 연석, 경사, 사람/차량처럼 바닥에서 솟은 물체는 카메라 경계에서 이중으로 보일 수 있습니다.
- 카메라 위치나 렌즈 초점을 바꾼 뒤에는 다시 calibration해야 합니다.
- 반복 격자만 꽉 차게 찍으면 특징점 매칭이 모호할 수 있습니다. 체커보드 주변의 비대칭 마커나 바닥 특징을 함께 보이게 하면 자동 폴백이 안정적입니다.
- 수업용 시각화 MVP이며 거리 측정, 충돌 판정, 자율주차 제어 입력으로 사용하면 안 됩니다.

## 라이선스

MIT
