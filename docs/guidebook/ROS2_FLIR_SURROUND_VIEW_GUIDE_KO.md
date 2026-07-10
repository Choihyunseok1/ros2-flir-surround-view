<div class="cover">
  <div class="eyebrow">ROS2 HUMBLE · FLIR MULTI-CAMERA · VEHICLE FIELD GUIDE</div>
  <h1>주차 Surround View<br>실차 설치·보정 가이드북</h1>
  <div class="subtitle">카메라 7대 기준 — 동기 촬영부터 자동 calibration, BEV 직접 미세 조정, 실시간 실행과 현장 문제 해결까지</div>
  <div class="cover-image"><img src="assets/bev_aligned.png" alt="7-camera BEV result"></div>
  <div class="meta">
    <div><strong>대상</strong>수업용 차량 PC · ROS2 Humble · 동일 모델 FLIR</div>
    <div><strong>소프트웨어</strong>ros2-flir-surround-view v0.2</div>
    <div><strong>기본 흐름</strong>촬영 → 자동 보정 → BEV 확인 → 실시간 시작</div>
    <div><strong>문서 버전</strong>2026-07 · Choihyunseok1</div>
  </div>
</div>

# 이 가이드북을 쓰는 법

이 문서는 차량 PC에서 코드를 다시 작성하지 않고, 제공된 UI만으로 주차 surround view를 완성하기 위한 **현장 작업서**입니다. 정상적인 경우 1장부터 순서대로 진행하고, 문제가 생기면 13장 실패 진단표에서 화면의 문구를 찾아 바로 조치하면 됩니다.

<div class="success"><span class="callout-title">가장 짧은 성공 경로</span>
<strong>간편 설정 → 전체 진단 → 1. 카메라 촬영 → 전체 카메라 화면 확인 → 2. 자동 보정 → BEV preview 확인 → 3. 실시간 시작</strong>. 자동 결과의 특정 경계만 어긋날 때만 <strong>BEV에서 카메라 맞추기</strong>를 엽니다.
</div>

## 목차

1. [목표와 범위](#목표와-범위)
2. [시스템이 자동으로 하는 일](#시스템이-자동으로-하는-일)
3. [실차 장착 전 체크](#실차-장착-전-체크)
4. [카메라 배치와 겹침 설계](#카메라-배치와-겹침-설계)
5. [바닥 격자와 빨간 방향 마커](#바닥-격자와-빨간-방향-마커)
6. [최초 설치와 실행](#최초-설치와-실행)
7. [UI에서 7대 설정 확인](#ui에서-7대-설정-확인)
8. [예제 데이터로 5분 연습](#예제-데이터로-5분-연습)
9. [실차 동기 촬영](#실차-동기-촬영)
10. [자동 calibration](#자동-calibration)
11. [BEV에서 직접 미세 조정](#bev에서-직접-미세-조정)
12. [최소 수동 대응점](#최소-수동-대응점)
13. [실시간·offline 실행](#실시간offline-실행)
14. [실패 원인과 즉시 조치](#실패-원인과-즉시-조치)
15. [성능 최적화](#성능-최적화)
16. [결과 파일·백업·업데이트](#결과-파일백업업데이트)
17. [현장 운영 체크리스트](#현장-운영-체크리스트)
18. [명령어 치트시트](#명령어-치트시트)
19. [부록: config와 calibration 읽기](#부록-config와-calibration-읽기)

## 10분 작업 순서

<div class="three-col">
<div class="card step-card"><span class="metric">01</span><strong>설치</strong><br><code>./scripts/install_vehicle.sh</code></div>
<div class="card step-card"><span class="metric">02</span><strong>UI 실행</strong><br><code>./scripts/run_ui.sh</code></div>
<div class="card step-card"><span class="metric">03</span><strong>전체 진단</strong><br>topic과 파일 상태 확인</div>
<div class="card step-card"><span class="metric">04</span><strong>동기 촬영</strong><br>timestamp 차이 확인</div>
<div class="card step-card"><span class="metric">05</span><strong>자동 보정</strong><br>마커와 오차 확인</div>
<div class="card step-card"><span class="metric">06</span><strong>실시간 시작</strong><br>UI에서 BEV 확인</div>
</div>

<div class="warning"><span class="callout-title">중요</span>이 프로그램은 평평한 바닥을 하나의 평면으로 가정합니다. 수업용 주차 시각화에는 적합하지만 거리 계측, 충돌 판정, 자율주차 제어 입력으로 사용하면 안 됩니다.</div>

# 목표와 범위

## 이 프로젝트가 해결하는 것

- 동일 모델 FLIR 카메라 여러 대의 렌즈 왜곡을 공통 intrinsic으로 보정합니다.
- 큰 체커보드 바닥의 격자점을 자동 검출해 공통 BEV 좌표로 투영합니다.
- 전체 격자를 보지 못한 카메라는 이웃 영상의 SIFT 특징점과 RANSAC으로 자동 연결합니다.
- 자동 연결이 부족할 때만 같은 바닥점 4쌍 이상을 사용합니다.
- 카메라별 planar homography를 저장해 이후 실행에는 calibration을 반복하지 않습니다.
- 겹침 영역은 feather blending과 노출 보상으로 자연스럽게 합칩니다.
- 차량 중앙은 지정 polygon으로 가려 카메라 사각지대와 차체 왜곡을 숨깁니다.
- 저장 영상 offline 모드와 ROS2 Image topic 실시간 모드를 모두 제공합니다.

## 의도적으로 하지 않는 것

| 하지 않는 기능 | 이유 |
|---|---|
| 3D point cloud 또는 다중 카메라 bundle adjustment | 수업용 평면 BEV에는 과도하며 설치·유지 난도가 급증 |
| 물체 높이 보정 | 평면 homography 범위를 벗어남 |
| 자동주차 경로·조향 제어 | 안전 등급과 목표 범위가 다름 |
| 프레임마다 calibration | 고정 카메라는 저장 homography 재사용이 더 빠르고 안정적 |
| 사용자의 extrinsic 숫자 입력 | 실수 가능성이 크며 자동 검출 목표와 맞지 않음 |

<div class="tip"><span class="callout-title">FIELD TIP</span>카메라 위치나 렌즈 초점을 한 번이라도 바꾸면 기존 homography는 더 이상 정확하지 않습니다. 다시 촬영하고 자동 보정하세요. 반대로 장착이 그대로라면 차량 PC를 재부팅해도 calibration 파일을 그대로 사용합니다.</div>

# 시스템이 자동으로 하는 일

<figure class="clean hero">
  <img src="assets/system_flow.svg" alt="시스템 운영 흐름">
  <figcaption>그림 1. 정상 경로는 세 버튼이며, 수동 작업은 자동 결과가 부족한 경우에만 내려갑니다.</figcaption>
</figure>

## Calibration 알고리즘

1. **Intrinsic 보정** — 제공된 1920×1200 K/D를 실제 입력 해상도에 맞춰 자동 스케일합니다.
2. **격자 자동 검출** — `findChessboardCornersSB`를 우선 사용하고 고전 검출을 폴백으로 사용합니다.
3. **방향 통일** — 빨간 마커와 가장 가까운 내부 모서리를 BEV 원점으로 잡아 180° 대칭 모호성을 제거합니다.
4. **직접 homography** — 검출된 내부점을 `origin_px`, `square_size_m`, `pixels_per_meter`로 정의된 BEV 점에 RANSAC으로 맞춥니다.
5. **특징점 폴백** — 격자를 온전히 못 보는 카메라는 이미 보정된 이웃과 SIFT descriptor를 한 번만 추출해 연결합니다.
6. **최소 수동 폴백** — 자동으로 해결하지 못한 카메라에만 번호가 같은 바닥점을 받습니다.
7. **저장·미리보기** — 모든 homography를 YAML로 저장하고 전체 BEV를 바로 표시합니다.

## 실시간 합성 최적화

Calibration homography는 **왜곡이 제거된 이미지 좌표 → BEV**를 뜻합니다. 런타임은 이 두 작업을 매 프레임 따로 하지 않습니다.

- 최초 프레임에 **BEV 출력 픽셀 → 원본 왜곡 영상 픽셀**의 one-pass remap을 계산합니다.
- 카메라 경계 distance transform과 정규화 feather alpha도 최초 한 번만 만듭니다.
- 이후 카메라당 `cv2.remap` 한 번과 OpenCV C++ 누산만 실행합니다.
- 입력 해상도가 고정이면 remap과 alpha를 계속 재사용합니다.

<div class="note"><span class="callout-title">용어</span><strong>Homography</strong>는 같은 평면을 서로 다른 시점에서 본 두 영상 사이의 3×3 투영 행렬입니다. 이 프로젝트에서는 바닥 평면만 정확히 맞습니다. 사람, 연석, 벽처럼 바닥 위로 솟은 물체는 카메라 경계에서 이중으로 보일 수 있습니다.</div>

# 실차 장착 전 체크

## 필요한 하드웨어

<ul class="checklist">
<li>ROS2 Humble 차량 PC와 충분한 USB/GigE 대역폭</li>
<li>동일 모델 FLIR 카메라 7대 및 고정 브래킷</li>
<li>카메라 전원과 데이터 케이블의 진동 방지 고정</li>
<li>큰 10×7 칸 체커보드 또는 바닥 테이프 격자</li>
<li>기준 모서리용 무광 빨간 테이프/원</li>
<li>노출을 일정하게 만들 보조 조명 또는 균일한 실내 조명</li>
<li>카메라 이름과 serial/topic 대응표</li>
</ul>

## 장착 품질 기준

| 항목 | 권장 | 피해야 할 상태 |
|---|---|---|
| 카메라 고정 | 손으로 밀어도 움직이지 않음 | 흡착판·느슨한 조인트 |
| 바닥 시야 | 각 카메라에 넓은 바닥 면적 | 차체만 크게 보이거나 수평선 포함 |
| 이웃 겹침 | 바닥 기준 20~30% 이상 | 경계가 거의 닿기만 함 |
| 노출 | 흑백 격자 모두 계조 유지 | 흰 칸 포화, 검은 칸 뭉개짐 |
| 초점 | 격자 모서리와 바닥 무늬가 선명 | 자동초점이 매 프레임 변함 |
| 진동 | 주차 속도에서 영상 안정 | 엔진 진동으로 모서리 흔들림 |

<div class="tip"><span class="callout-title">MOUNTING TIP</span>카메라를 최대한 넓게 벌리는 것보다 <strong>이웃 카메라가 같은 바닥 특징을 충분히 보는 것</strong>이 중요합니다. 특징점 폴백과 blending 모두 겹침을 사용합니다.</div>

# 카메라 배치와 겹침 설계

<figure class="clean hero">
  <img src="assets/vehicle_layout.svg" alt="7-camera vehicle layout">
  <figcaption>그림 2. 7대 예시 배치. 이름은 실제 장착 위치가 바로 떠오르도록 정합니다.</figcaption>
</figure>

## 이름과 topic을 정하는 원칙

- `cam_0`보다 `front`, `front_right`, `rear`처럼 위치가 보이는 이름이 현장에서 유리합니다.
- topic은 실제 `sensor_msgs/msg/Image` raw topic을 사용합니다.
- compressed topic만 있다면 드라이버에서 raw Image를 추가로 발행하는 편이 단순합니다.
- 같은 카메라 이름을 중복하면 config 로드 단계에서 바로 실패합니다.
- 카메라 수는 2대 이상이면 자유롭게 증감할 수 있습니다.

## 겹침을 확인하는 간단한 방법

1. 바닥에 비대칭 물체나 컬러 테이프를 놓습니다.
2. UI에서 **1. 카메라 촬영**을 누릅니다.
3. **전체 카메라 화면 확인**을 엽니다.
4. 이웃 두 카드에서 같은 표시가 모두 보이는지 확인합니다.
5. 표시가 한쪽에서만 보이면 카메라 각도나 높이를 조정합니다.

<div class="warning"><span class="callout-title">반복 격자 주의</span>체커보드만 화면 가득 보이면 서로 비슷한 코너가 많아 특징점 폴백이 모호할 수 있습니다. 격자 주변의 바닥 얼룩, 테이프, 컬러 마커처럼 비대칭 특징도 함께 보이게 촬영하세요.</div>

# 바닥 격자와 빨간 방향 마커

<figure class="clean hero">
  <img src="assets/grid_setup.svg" alt="Checkerboard and red marker setup">
  <figcaption>그림 3. 기본 9×6 내부점은 10×7 칸입니다. 빨간 마커가 있는 모서리가 공통 BEV 원점입니다.</figcaption>
</figure>

## 제작 규칙

- `inner_corners: [9, 6]`이면 검정/흰색 칸은 **10×7**입니다.
- 한 칸은 실차에서 충분히 크게 보이도록 30~50 cm를 권장합니다.
- `square_size_m`에는 실제 측정한 한 칸 변 길이를 적습니다.
- 무광 인쇄물 또는 무광 테이프가 반사를 줄입니다.
- 격자 전체가 같은 평면에 밀착되어야 합니다.
- 빨간 방향 마커는 첫 내부점의 바깥 모서리에 놓습니다.
- 빨간 표시는 작은 스티커보다 A4 크기 종이 또는 굵은 테이프가 안정적입니다.

## 빨간 마커가 필요한 이유

대칭 체커보드는 180° 돌려도 같은 모양입니다. 차량의 앞·뒤 카메라는 서로 반대 방향을 보기 때문에 격자점만으로는 원점 방향이 뒤집힐 수 있습니다. 빨간 마커가 물리적인 기준 모서리를 알려 주어 모든 카메라를 같은 방향으로 통일합니다.

<div class="tip"><span class="callout-title">MARKER TIP</span>마커는 격자에 붙여 검정/흰색 칸을 가리지 말고, 기준 모서리 <strong>바깥쪽</strong>에 둡니다. 빨간 차량 부품이나 작업복이 가까이 있으면 치우고 촬영하세요.</div>

## BEV 스케일 결정

예를 들어 `square_size_m: 0.40`, `pixels_per_meter: 160`이면 한 칸은 결과에서 64 px입니다.

```text
BEV 한 칸 픽셀 = square_size_m × pixels_per_meter
                 = 0.40 × 160
                 = 64 px
```

`origin_px`는 첫 내부점이 놓일 결과 좌표입니다. 사용자가 직접 계산할 필요는 거의 없습니다. UI에서 출력 크기를 바꾸면 격자 원점과 차량 마스크를 비율에 맞춰 갱신합니다. 단, 출력 크기를 바꾼 뒤에는 반드시 다시 calibration해야 합니다.

# 최초 설치와 실행

## 저장소 준비

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Choihyunseok1/ros2-flir-surround-view.git
cd ros2-flir-surround-view
```

## 자동 설치

```bash
./scripts/install_vehicle.sh
```

설치 스크립트는 다음을 수행합니다.

1. `cv_bridge`, `message_filters`, OpenCV, YAML, Tk 의존성 설치
2. ROS dependency 확인
3. `colcon build --symlink-install`
4. `~/.config/surround_view/config/vehicle.yaml` 생성
5. `~/surround_capture`, `~/.ros/surround_view` 폴더 생성
6. 앱 메뉴의 **FLIR Surround View**와 `~/.local/bin/surround-view-ui` 준비

<div class="success"><span class="callout-title">기존 설정 보호</span>이미 사용자 config가 있으면 설치 스크립트가 덮어쓰지 않습니다. git pull과 코드 업데이트는 홈 폴더의 차량 설정과 저장 calibration을 보존합니다.</div>

## UI 실행

```bash
./scripts/run_ui.sh
```

또는:

```bash
~/.local/bin/surround-view-ui
```

## 설치 확인

```bash
./scripts/vehicle_smoke_test.sh
```

정상이라면 Python 테스트, sample doctor, benchmark, offline 합성이 모두 `[OK]`로 끝납니다.

<div class="danger"><span class="callout-title">실패 시</span>`ROS2 humble가 없습니다`, `빌드 결과가 없습니다`, `설정 파일이 없습니다` 중 하나가 나오면 문구에 표시된 설치 스크립트를 다시 실행합니다. 차량에서 별도 Python 가상환경과 ROS 시스템 Python을 섞지 않는 것이 안전합니다.</div>

# UI에서 7대 설정 확인

<figure class="hero">
  <img src="assets/ui_main.png" alt="Main UI">
  <figcaption>그림 4. 메인 UI. 왼쪽은 카메라/로그, 오른쪽은 calibration 및 실시간 BEV입니다.</figcaption>
</figure>

## 메인 화면 읽기

| 영역 | 확인할 내용 |
|---|---|
| 상단 설정 경로 | 실제 사용자 config를 읽고 있는지 |
| `간편 설정` | 대수, 이름, topic, path, 출력 크기 |
| `전체 카메라 화면 확인` | 7대 최신 화면과 보정 방식 |
| 큰 1·2·3 버튼 | 정상 운영 순서 |
| 카메라 상태 표 | 촬영 파일 존재와 `grid/feature/manual/bev_tuned` |
| 작업 로그 | 실패 원인과 `조치:` 문구 |
| 합성 Preview | 저장 결과 또는 약 3 FPS 실시간 결과 |

## 간편 설정

<figure class="hero">
  <img src="assets/ui_settings.png" alt="Simple camera settings UI">
  <figcaption>그림 5. 카메라 대수를 증감하고 이름/topic/path를 표에서 수정합니다.</figcaption>
</figure>

### 사용자가 바꿀 값

- 출력 너비/높이
- 카메라 이름
- ROS Image topic
- calibration 촬영 이미지가 저장될 경로

동일 FLIR 모델이라는 현재 차량 조건에서는 모든 행에 intrinsic `0`이 자동 적용됩니다. 복잡한 K/D, extrinsic, homography 숫자는 입력하지 않습니다.

<div class="tip"><span class="callout-title">NAMING TIP</span>topic 이름을 복사할 때 공백이 들어가지 않게 하고, 카메라를 추가·삭제한 뒤에는 자동 보정을 다시 실행하세요. 카메라 이름이나 출력 크기가 저장 calibration과 다르면 UI가 실시간 시작을 막고 재보정을 안내합니다.</div>

## 전체 카메라 화면 확인

<figure class="hero">
  <img src="assets/ui_camera_overview.png" alt="All camera overview">
  <figcaption>그림 6. 모든 입력을 한 화면에서 비교해 렌즈 가림, topic 뒤바뀜, 초점과 노출을 잡습니다.</figcaption>
</figure>

다음 네 가지를 촬영 직후 확인합니다.

1. 카드 수가 실제 카메라 수와 같은가?
2. 카드 이름과 실제 방향이 같은가?
3. 어느 한 카메라도 검거나 멈춰 있지 않은가?
4. 이웃 카메라 카드에서 같은 바닥 특징이 보이는가?

# 예제 데이터로 5분 연습

실차에 가기 전에 committed `sample_data/`로 UI와 알고리즘을 한 번 연습하면 현장에서 버튼 의미를 바로 이해할 수 있습니다.

## Sample 재생성

```bash
source ~/ros2_ws/install/setup.bash
ros2 run surround_view surround-generate-sample \
  --output /tmp/surround_sample \
  --cameras 7
```

생성되는 파일:

```text
/tmp/surround_sample/
├── cam_0.png ... cam_6.png
├── sample.yaml
├── calibration.yaml
├── ground_truth.yaml
├── expected_bev.png
└── result_preview.jpg
```

## 자동 보정 연습

```bash
ros2 run surround_view surround-calibrate \
  --config /tmp/surround_sample/sample.yaml \
  --no-gui
```

정상 기준:

- 7대 모두 `격자 자동 검출`
- 7대 모두 `빨간 방향 마커 확인`
- 재투영 오차 약 0.11~0.32 px
- `calibration.yaml`과 `result_preview.jpg` 생성

## Offline 연습

```bash
ros2 run surround_view surround-offline \
  --config /tmp/surround_sample/sample.yaml \
  --output /tmp/surround_sample/offline.jpg
```

<div class="note"><span class="callout-title">예시 과정 파일</span>정상 로그와 차량 config 전체 예시는 `docs/guidebook/examples/`에 단계별로 있습니다. 현장 출력과 옆에 놓고 비교하세요.</div>

# 실차 동기 촬영

## 촬영 전 준비

<ul class="checklist">
<li>차량과 바닥 격자가 움직이지 않음</li>
<li>카메라 브래킷과 렌즈 초점이 고정됨</li>
<li>빨간 방향 마커가 적어도 기준 카메라에 보임</li>
<li>사람과 다른 차량이 격자 위에서 빠짐</li>
<li>모든 FLIR 드라이버가 Image topic을 발행함</li>
<li>각 message의 `header.stamp`가 같은 clock 기준임</li>
</ul>

## UI 촬영

메인 화면에서 **1. 카메라 촬영**을 누릅니다. 프로그램은 각 topic의 가장 최근 프레임만 저장하는 것이 아니라, 전체 timestamp 차이가 `sync_slop_sec` 이내인 세트를 기다립니다.

정상 로그:

```text
카메라 7대 동기 프레임 대기 중 (허용 차이 120 ms, 제한 15.0 s)
[OK] front: /home/user/surround_capture/front.png
...
동기 촬영 완료: timestamp 차이 18.4 ms
```

## Timestamp 차이를 해석하는 법

| 실제 차이 | 판단 | 조치 |
|---:|---|---|
| 0~40 ms | 매우 좋음 | 그대로 진행 |
| 40~120 ms | 기본 허용 범위 | 주차 수업에는 보통 충분 |
| 120~200 ms | 경계 | clock/프레임률 먼저 확인 |
| 200 ms 초과 | 실패 권장 | 설정값을 무작정 늘리지 말고 원인 수정 |

<div class="warning"><span class="callout-title">SYNC TIP</span>`sync_slop_sec`를 크게 하면 촬영은 쉽게 성공하지만 움직이는 사람·차량의 위치가 카메라마다 달라집니다. 먼저 같은 clock과 FLIR frame rate를 맞추고, 정상적인 하드웨어 편차가 조금 넘을 때만 값을 늘리세요.</div>

## 영상 품질 예시

<figure class="hero">
  <img src="assets/quality_examples.png" alt="Good, dark, blurred and overexposed images">
  <figcaption>그림 7. 좋은 입력, 저노출, 초점 불량, 과노출. 프로그램은 평균 밝기와 Laplacian 선명도를 함께 보고 원인을 설명합니다.</figcaption>
</figure>

# 자동 calibration

## 검출이 실제로 보이는 모습

<figure>
  <img src="assets/grid_detection.png" alt="Detected checkerboard corners and red marker">
  <figcaption>그림 8. 내부점 자동 검출과 빨간 방향 마커. 빨간 표시가 기준 모서리를 확정합니다.</figcaption>
</figure>

메인 화면에서 **2. 자동 보정**을 누릅니다. 각 카메라 로그는 다음 중 하나가 됩니다.

| 방식 | 의미 | 사용자가 할 일 |
|---|---|---|
| `grid` | 전체 내부점과 방향이 직접 검출됨 | preview 확인 |
| `feature:이웃` | 전체 격자는 없지만 이웃 특징점으로 연결됨 | 해당 경계를 조금 더 주의 깊게 확인 |
| `manual:이웃` | 자동 실패 후 사용자가 대응점 지정 | 결과 경계 확인 |
| `bev_tuned` | BEV 편집기로 후처리 | 저장 preview 확인 |

## 특징점 자동 폴백

<figure class="hero">
  <img src="assets/feature_matches.png" alt="Feature correspondences between overlapping cameras">
  <figcaption>그림 9. 이웃 카메라의 공통 특징점 예시. ratio test와 RANSAC을 통과한 대응으로 상대 homography를 연결합니다.</figcaption>
</figure>

특징점 폴백이 잘 되려면 다음 조건이 필요합니다.

- 같은 바닥 영역이 충분히 겹침
- 반복 격자 외에 구별 가능한 무늬가 있음
- 초점과 노출이 비슷함
- 사람·차량 같은 움직이는 물체보다 정적인 바닥 특징이 많음

## 재투영 오차 읽기

- **0~1 px**: 매우 좋음
- **1~2 px**: 수업용 BEV에 대체로 충분, preview 확인
- **2~4 px**: 초점·격자 평탄도·검출 방향을 점검
- **4 px 초과**: 재촬영 권장

오차가 낮아도 카메라 전체가 뒤집혔다면 빨간 방향 마커가 검출되지 않은 것입니다. 로그와 preview를 같이 봐야 합니다.

## 정상 BEV와 의도적으로 틀어진 BEV

<div class="two-col">
<figure><img src="assets/bev_aligned.png" alt="Aligned BEV"><figcaption>정상: 격자선과 파란 선이 카메라 경계에서 이어짐</figcaption></figure>
<figure><img src="assets/bev_misaligned.png" alt="Misaligned BEV"><figcaption>불량: 한 레이어를 24 px 이동·2° 회전한 예시</figcaption></figure>
</div>

<div class="tip"><span class="callout-title">PREVIEW TIP</span>검정/흰색 칸의 중앙보다 <strong>긴 직선이 카메라 경계를 통과하는 부분</strong>을 보세요. 작은 회전 오차는 긴 선에서 가장 빨리 드러납니다.</div>

# BEV에서 직접 미세 조정

자동 결과에서 특정 경계만 어긋났다면 메인 화면의 **BEV에서 카메라 맞추기**를 엽니다. 전체 calibration을 버리지 않고 선택한 카메라만 수정합니다.

<figure class="hero">
  <img src="assets/ui_bev_tuner.png" alt="BEV tuning UI">
  <figcaption>그림 10. 선택 카메라의 투영 경계와 네 모서리를 노란색으로 표시합니다.</figcaption>
</figure>

## 조작 방법

| 조작 | 효과 | 권장 상황 |
|---|---|---|
| 레이어 안쪽 드래그 | 평행 이동 | 선이 일정 거리만큼 나란히 어긋남 |
| 노란 1~4 모서리 드래그 | perspective 변경 | 한쪽은 맞고 반대쪽으로 갈수록 벌어짐 |
| 마우스 휠 | 0.25° 회전 | 긴 선의 각도가 다름 |
| ±0.5% 버튼 | 중심 기준 스케일 | 중앙은 맞지만 바깥으로 갈수록 균일하게 벌어짐 |
| 1 px/5 px 버튼 | 정밀 이동 | 마지막 미세 조정 |
| 마지막 조작 취소 | undo | 직전 조작이 나쁨 |
| 자동값으로 복원 | 선택 카메라 reset | 조정 방향을 잃음 |

## 가장 안전한 조정 순서

1. `선택 레이어 55% 강조`를 켭니다.
2. 수정할 카메라와 실제로 겹치는 기준 카메라 경계를 찾습니다.
3. 먼저 회전으로 긴 선의 각도를 맞춥니다.
4. 평행 이동으로 선을 겹칩니다.
5. 필요할 때만 스케일을 아주 조금 조정합니다.
6. 한쪽만 벌어질 때 해당 모서리 하나를 드래그합니다.
7. 다른 경계도 나빠지지 않았는지 전체를 확인합니다.
8. **저장하고 전체 Preview 갱신**을 누릅니다.

<div class="danger"><span class="callout-title">기준점 금지</span>사람의 발, 차량 범퍼, 벽, 연석 윗면처럼 바닥보다 높은 물체를 맞추지 마세요. 평면 homography는 높이가 다른 물체를 동시에 맞출 수 없습니다.</div>

<div class="tip"><span class="callout-title">TUNING TIP</span>크게 틀어진 레이어를 BEV 편집기로 억지로 맞추기보다 자동값으로 복원하고 촬영 조건을 고치는 편이 빠릅니다. BEV 편집은 수 px, 수 도 이내의 잔여 오차를 고치는 도구입니다.</div>

# 최소 수동 대응점

자동 특징점 연결 자체가 실패한 카메라에는 **자동 실패 시 최소 수동 보정**을 사용합니다.

## 클릭 순서

1. 왼쪽 수정 카메라에서 바닥점을 클릭합니다.
2. 오른쪽 기준 카메라에서 같은 바닥점을 클릭합니다.
3. 두 점에 같은 번호가 표시되는지 봅니다.
4. 화면 전체에 퍼지도록 4쌍 이상 반복합니다.
5. <span class="kbd">Enter</span>로 적용합니다.

키:

- <span class="kbd">U</span>: 마지막 점 취소
- <span class="kbd">Enter</span>: 적용
- <span class="kbd">Esc</span>: 취소

## 좋은 대응점

- 격자 모서리
- 테이프 선 교차점
- 바닥 균열의 끝
- 페인트 표시의 뾰족한 모서리

## 나쁜 대응점

- 한 직선 위에 몰린 네 점
- 반복되는 검정/흰색 칸 중앙
- 그림자 가장자리
- 움직이는 사람·차량
- 벽이나 차체 표면

<div class="tip"><span class="callout-title">POINT TIP</span>정확한 4쌍이 부정확한 15쌍보다 낫습니다. 가능하면 6~8쌍을 화면 가장자리까지 넓게 퍼뜨리고, 같은 번호가 정말 같은 물리점인지 다시 확인하세요.</div>

# 실시간·offline 실행

## UI 실시간 실행

**3. 실시간 시작**을 누르면 저장 calibration을 읽고 config의 모든 topic을 동기화해 `/surround_view/image`를 발행합니다. 오른쪽 preview는 CPU를 과점유하지 않도록 약 3 FPS로 결과를 표시하며, 실제 ROS topic은 가능한 합성 속도로 계속 발행됩니다.

정상 로그:

```text
Ready: 7 cameras -> /surround_view/image
First BEV published in 935 ms; remap cache 82.0 MiB
```

## ROS CLI 실행

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch surround_view surround_view.launch.py \
  config:=~/.config/surround_view/config/vehicle.yaml
```

확인:

```bash
ros2 topic hz /surround_view/image
ros2 topic echo /surround_view/image --field width --once
```

## Offline 합성

저장된 각 카메라 이미지를 calibration 없이 다시 합칩니다.

```bash
ros2 run surround_view surround-offline \
  --config ~/.config/surround_view/config/vehicle.yaml \
  --output ~/surround_result.jpg
```

Offline이 성공하고 실시간만 실패한다면 homography가 아니라 topic 또는 timestamp 문제일 가능성이 큽니다.

# 실패 원인과 즉시 조치

## 먼저 누를 버튼

원인을 모르면 메인 UI의 **전체 진단**을 누릅니다. `[FAIL]`과 `[WARN]` 뒤에 표시되는 `조치:`를 먼저 수행합니다.

```bash
ros2 run surround_view surround-doctor \
  --config ~/.config/surround_view/config/vehicle.yaml \
  --ros
```

## 촬영·topic 문제

| 메시지 | 가능한 원인 | 바로 할 조치 |
|---|---|---|
| `ROS topic 없음` | 이름 오타, 드라이버 미실행 | `ros2 topic list`와 간편 설정 비교 |
| `topic type이 Image가 아님` | compressed 또는 다른 message | raw `sensor_msgs/msg/Image` 지정 |
| `수신 0장` | publisher 정지, QoS 불일치 | FLIR 드라이버와 topic info 확인 |
| `timestamp 차이 초과` | 서로 다른 clock, 프레임 시점 차이 | clock 통일 후 필요할 때만 slop 조정 |
| `영상 저장 실패` | path 권한·디스크 | 상위 폴더 권한과 용량 확인 |

## 영상 품질 문제

| 메시지 | 의미 | 조치 |
|---|---|---|
| `너무 어두움` | 평균 밝기 < 약 30 | 노출·조명 증가 |
| `과노출` | 평균 밝기 > 약 230 | 노출 감소, 반사 제거 |
| `대비 부족` | 흑백 경계가 약함 | 무광 격자·조명 방향 수정 |
| `초점/흔들림 의심` | Laplacian 선명도 낮음 | 수동 초점·셔터·브래킷 확인 |

## Calibration 문제

| 메시지 | 의미 | 조치 |
|---|---|---|
| `9x6 내부점 전체가 안 보임` | 패턴 일부 가림 또는 설정 불일치 | 적어도 한 대에 전체 패턴 확보 |
| `방향 마커 미검출` | 빨간 표시가 작음·가림 | 기준 모서리 바깥에 크게 부착 |
| `자동 연결 실패` | 격자도 없고 이웃 특징도 부족 | 겹침 재촬영 또는 최소 수동 보정 |
| `누락 카메라` | 목록 변경 후 옛 calibration | 새 목록으로 재보정 |
| `출력 크기와 다름` | output.size 변경 | 새 크기로 재보정 |

## 실시간 문제

| 메시지/현상 | 원인 | 조치 |
|---|---|---|
| `No synchronized BEV frame ... 3 s` | topic 또는 timestamp 세트 없음 | 촬영 버튼이 성공하는지 먼저 확인 |
| 첫 프레임 후 멈춤 | FLIR publisher stall | 각 topic rate 확인 |
| `cv_bridge 변환 실패` | encoding 불일치 | raw Image encoding 수정 |
| preview는 좋고 물체가 이중 | 물체가 바닥 평면 위에 높음 | 정상 한계, 바닥 선으로 판단 |

<div class="warning"><span class="callout-title">문제 해결 순서</span><strong>코드 수정 전에</strong> ① 전체 진단 ② 전체 카메라 화면 ③ 촬영 timestamp ④ 빨간 마커 ⑤ 자동 보정 로그 ⑥ BEV 편집 순으로 확인합니다.</div>

# 성능 최적화

## Benchmark 실행

```bash
ros2 run surround_view surround-benchmark \
  --config ~/.config/surround_view/config/vehicle.yaml \
  --frames 30
```

예시:

```text
최초 remap/feather 캐시 생성 포함: 640.9 ms
캐시 메모리: 82.0 MiB
합성 중앙값: 106.6 ms (9.4 FPS), p95 109.2 ms
```

## 성능 값을 읽는 법

- **최초 캐시 시간**: 실시간 시작 후 첫 화면까지의 준비 시간입니다. 매 프레임 비용이 아닙니다.
- **캐시 메모리**: 카메라 수 × 출력 픽셀에 비례합니다.
- **중앙값**: 평상시 프레임 처리 시간입니다.
- **p95**: 느린 상위 5% 프레임의 지연입니다.

## FPS가 부족할 때 순서

1. `output.size`를 1280에서 1024 또는 896으로 낮춥니다.
2. 출력 크기를 바꿨으므로 다시 calibration합니다.
3. 다른 고CPU 프로세스와 GUI를 정리합니다.
4. `runtime.opencv_threads`를 차량 코어 수에 맞춰 2~4로 시험합니다.
5. FLIR 입력 자체가 필요 이상으로 크면 드라이버 출력 해상도를 낮춥니다.
6. `exposure_compensation`을 끄는 것은 마지막 선택입니다.

<div class="tip"><span class="callout-title">PERFORMANCE TIP</span>7-camera 수업용 화면은 높은 단일 프레임 해상도보다 안정적인 갱신이 중요합니다. 차량 기본값 1024×1024부터 시작하고 CPU 여유가 확인될 때만 올리세요.</div>

## 메모리 대략 계산

고정 remap과 alpha는 출력 픽셀당 카메라당 약 10 byte를 사용합니다.

```text
예상 MiB ≈ 카메라 수 × 출력 너비 × 출력 높이 × 10 / 1024²
```

7대, 1024×1024이면 약 70 MiB 수준입니다. 실제 프로세스 메모리는 영상 버퍼와 ROS message 때문에 더 큽니다.

# 결과 파일·백업·업데이트

## 중요한 파일

| 파일 | 역할 | 잃으면 |
|---|---|---|
| `~/.config/surround_view/config/vehicle.yaml` | 카메라/topic/출력 설정 | UI 설정 다시 필요 |
| `~/.config/surround_view/flir_intrinsic_calibration.txt` | 렌즈 K/D | 왜곡 보정 불가 |
| `~/.ros/surround_view/calibration.yaml` | 카메라별 homography | 다시 calibration 필요 |
| `~/.ros/surround_view/preview.jpg` | 마지막 결과 확인 | 실행에는 영향 없음 |
| `~/surround_capture/*.png` | 마지막 calibration 입력 | 원인 재검토 어려움 |

## 차량 상태가 좋을 때 백업

```bash
mkdir -p ~/surround_backup/good_$(date +%Y%m%d)
cp ~/.config/surround_view/config/vehicle.yaml ~/surround_backup/good_$(date +%Y%m%d)/
cp ~/.ros/surround_view/calibration.yaml ~/surround_backup/good_$(date +%Y%m%d)/
cp ~/.ros/surround_view/preview.jpg ~/surround_backup/good_$(date +%Y%m%d)/
```

## 코드 업데이트

```bash
cd ~/ros2_ws/src/ros2-flir-surround-view
./scripts/update_vehicle.sh
```

이 스크립트는 `git pull --ff-only`, 재빌드, smoke test를 수행하고 홈 폴더 설정과 calibration을 보존합니다.

## Calibration을 다시 해야 하는 변화

- 카메라 위치·각도·높이 변경
- 렌즈 초점 변경
- 입력 crop/해상도 변경
- 출력 크기 변경
- 카메라 목록 또는 이름 변경
- intrinsic 항목 변경

코드 업데이트, PC 재부팅, topic rate 변경만으로는 보통 재보정이 필요하지 않습니다.

# 현장 운영 체크리스트

## 수업 시작 전 3분

<ul class="checklist">
<li>카메라 렌즈 오염·결로 없음</li>
<li>브래킷과 케이블 고정 상태 양호</li>
<li>UI 전체 진단에서 FAIL 0</li>
<li>전체 카메라 카드가 모두 갱신됨</li>
<li>실시간 BEV가 UI 오른쪽에 표시됨</li>
<li>긴 바닥 선이 카메라 경계에서 이어짐</li>
<li>차량 중앙 마스크 위치가 맞음</li>
<li>ROS 출력 topic rate가 수업에 충분함</li>
</ul>

## Calibration 작업 완료 판정

<ul class="checklist">
<li>적어도 한 대 이상 전체 격자와 빨간 마커 검출</li>
<li>모든 카메라 상태가 grid/feature/manual/bev_tuned 중 하나</li>
<li>누락 카메라 없음</li>
<li>격자 직선이 모든 주요 경계에서 연속</li>
<li>blending 경계가 수업 화면에서 과도하게 보이지 않음</li>
<li>차량 중앙이 마스크 안에 들어감</li>
<li>offline과 실시간 결과 방향이 같음</li>
<li>config·calibration·preview 백업 완료</li>
</ul>

## 하지 말아야 할 것

- 이유 없이 `sync_slop_sec`를 크게 올리기
- 전체 격자점을 사용자가 직접 찍기
- homography 숫자를 YAML에서 손으로 수정하기
- 높은 물체를 기준으로 두 카메라를 맞추기
- 카메라를 움직인 뒤 옛 calibration을 계속 쓰기
- 문제 원인을 확인하지 않고 코드를 다시 작성하기

# 명령어 치트시트

## 설치·실행

```bash
./scripts/install_vehicle.sh
./scripts/run_ui.sh
./scripts/vehicle_smoke_test.sh
./scripts/update_vehicle.sh
```

## 진단·촬영

```bash
ros2 run surround_view surround-doctor \
  --config ~/.config/surround_view/config/vehicle.yaml --ros

ros2 run surround_view surround-capture \
  --config ~/.config/surround_view/config/vehicle.yaml
```

## 보정

```bash
ros2 run surround_view surround-calibrate \
  --config ~/.config/surround_view/config/vehicle.yaml

ros2 run surround_view surround-bev-tune \
  --config ~/.config/surround_view/config/vehicle.yaml

ros2 run surround_view surround-calibrate \
  --config ~/.config/surround_view/config/vehicle.yaml --manual
```

## 실행·성능

```bash
ros2 launch surround_view surround_view.launch.py \
  config:=~/.config/surround_view/config/vehicle.yaml

ros2 run surround_view surround-offline \
  --config ~/.config/surround_view/config/vehicle.yaml \
  --output ~/surround_result.jpg

ros2 run surround_view surround-benchmark \
  --config ~/.config/surround_view/config/vehicle.yaml --frames 30
```

# 부록: config와 calibration 읽기

## 사용자가 주로 보는 config 항목

```yaml
intrinsic_file: ~/.config/surround_view/flir_intrinsic_calibration.txt
calibration_file: ~/.ros/surround_view/calibration.yaml

cameras:
  - name: front
    topic: /flir/front/image_raw
    path: ~/surround_capture/front.png
    intrinsic: 0

calibration:
  grid:
    inner_corners: [9, 6]
    square_size_m: 0.40
    pixels_per_meter: 160
    orientation_marker: red
    origin_px: [256, 352]

output:
  size: [1024, 1024]
  topic: /surround_view/image
  feather_px: 55

runtime:
  sync_slop_sec: 0.12
  queue_size: 5
  capture_timeout_sec: 15
```

## Calibration 파일 예시

```yaml
version: 1
created_at: '2026-07-10T12:00:00+00:00'
output_size: [1024, 1024]
cameras:
  front:
    homography:
      - [1.24, -0.08, 182.4]
      - [0.04, 1.31, 96.2]
      - [0.0001, -0.0002, 1.0]
    method: grid
    reprojection_error_px: 0.42
```

### 필드 의미

- `homography`: 프로그램이 자동 생성·수정하는 3×3 행렬. 손으로 편집하지 않습니다.
- `method`: 최종 보정 경로.
- `reprojection_error_px`: 격자점이 목표 BEV 점과 평균 몇 px 차이인지.
- `inliers`: feature/manual RANSAC에서 신뢰한 대응점 수.

## 보정 방식 우선순위

```text
grid
  └─ 실패 → feature:reference
                 └─ 실패 → manual:reference
                                └─ preview 잔여 오차 → bev_tuned
```

## 프로그램 파일을 빠르게 찾는 법

| 목적 | 파일 |
|---|---|
| 통합 UI | `surround_view/ui.py` |
| ROS 동기 촬영 | `surround_view/capture.py` |
| 자동 보정 | `surround_view/calibration.py` |
| BEV 편집 | `surround_view/bev_tuner.py` |
| 실시간 합성 | `surround_view/composer.py`, `ros_node.py` |
| 명확한 진단 | `surround_view/doctor.py` |
| 차량 기본 설정 | `config/vehicle.yaml` |
| 예제 입력/결과 | `sample_data/` |

<div class="success"><span class="callout-title">최종 원칙</span>좋은 결과는 복잡한 수동 숫자 입력이 아니라 <strong>단단한 카메라 장착, 충분한 이웃 겹침, 선명한 격자, 큰 빨간 방향 마커, 정확한 timestamp</strong>에서 나옵니다. 프로그램은 나머지 반복 작업을 자동화합니다.</div>

<div class="footer-note">ROS2 FLIR Parking Surround View · 실차 설치·보정 가이드북 · 예시 파일과 최신 소스: github.com/Choihyunseok1/ros2-flir-surround-view</div>
