# 실차 3분 시작

차량 PC에서 코드를 다시 작성할 필요가 없습니다.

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

UI에서 다음만 합니다.

1. 카메라 대수와 필요한 수치를 입력합니다.
2. 탑뷰의 카메라를 드래그하고 휠로 대략적인 방향을 맞춥니다.
3. **캘리브레이션 시작**을 누릅니다.

`ROS topic에서 새 프레임 자동 촬영`이 켜져 있으면 촬영부터 BEV preview까지 한 번에 끝납니다. 자동 결과 일부만 어긋나면 **BEV 미세조정**, 자동이 실패할 때만 **고급 화면**을 누릅니다.

이유를 모르겠으면 **고급 화면 → 전체 진단**을 누릅니다. 각 `[FAIL]` 뒤의 `조치:`만 따르면 됩니다. 상세 표는 [`docs/FAILURE_GUIDE_KO.md`](docs/FAILURE_GUIDE_KO.md)에 있습니다.

## 코드 갱신

```bash
cd ~/ros2_ws/src/ros2-flir-surround-view
./scripts/update_vehicle.sh
```

`git pull --ff-only`, 재빌드, smoke test를 수행하고 기존 차량 config/calibration은 보존합니다.
