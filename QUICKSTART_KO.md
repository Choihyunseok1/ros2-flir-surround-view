# 실차 3분 시작

차량 PC에서 코드를 다시 작성할 필요가 없습니다.

화면과 예시를 보며 진행하려면 [상세 실차 가이드북 PDF](docs/guidebook/ROS2_FLIR_Surround_View_실차_가이드북.pdf)를 먼저 여세요.

## 최초 한 번

```bash
cd ~/ros2_ws/src/ros2-flir-surround-view
./scripts/install_vehicle.sh
```

의존성 설치, ROS2 빌드, 사용자 config, 촬영 폴더, 바탕화면 앱 항목까지 자동 준비합니다. 기존 사용자 config는 덮어쓰지 않습니다.

## 매번 실행

앱 메뉴의 **FLIR Surround View**를 열거나 다음 한 줄만 실행합니다.

```bash
~/.local/bin/surround-view-ui
```

UI에서 다음 순서로 누릅니다.

촬영 전 체커보드의 기준 모서리 바깥쪽에 빨간 테이프/원 하나를 붙이면 반대 방향 카메라의 180° 뒤집힘까지 자동 통일됩니다.

1. **간편 설정**: 카메라 대수와 이름/topic/path/출력 크기를 표에서 확인하고 저장
2. **1. 카메라 촬영**: 모든 topic에서 시간 맞는 한 프레임 자동 저장
3. **2. 자동 보정**: 격자→겹침 특징점 순으로 자동 정렬, 즉시 preview 표시
4. **3. 실시간 시작**: 저장된 homography로 바로 publish하고 오른쪽에서 실시간 BEV 확인

촬영 뒤 **전체 카메라 화면 확인**을 누르면 모든 카메라의 실제 화면과 topic/path/보정 방식을 한 화면에서 확인할 수 있습니다.

자동 보정이 실패할 때만 **자동 실패 시 최소 수동 보정**을 누릅니다. 왼쪽 점과 오른쪽 같은 점을 차례로 4쌍 이상 클릭하고 Enter를 누릅니다.

자동 preview의 일부 경계만 어긋나면 **BEV에서 카메라 맞추기**를 누릅니다. 카메라 레이어를 선택하고 BEV에서 직접 드래그하거나 노란 모서리를 옮긴 뒤 저장합니다. 메인 카메라 표에서 각 카메라가 `grid`/`feature`/`manual`/`bev_tuned` 중 어떻게 설정됐는지 바로 볼 수 있습니다.

이유를 모르겠으면 **전체 진단**을 누릅니다. 각 `[FAIL]` 뒤의 `조치:`만 따르면 됩니다. 상세 표는 [`docs/FAILURE_GUIDE_KO.md`](docs/FAILURE_GUIDE_KO.md)에 있습니다.

## 코드 갱신

```bash
cd ~/ros2_ws/src/ros2-flir-surround-view
./scripts/update_vehicle.sh
```

`git pull --ff-only`, 재빌드, smoke test를 수행하고 기존 차량 config/calibration은 보존합니다.
