# 가이드북 예시 과정 파일

PDF의 실습 흐름과 같은 순서로 정리한 복사 가능한 예시입니다.

1. `01_vehicle_7cam.yaml` — 동일 FLIR intrinsic을 공유하는 7-camera 차량 설정
2. `02_doctor_success.txt` — 모든 사전 점검이 통과한 출력
3. `03_capture_success.txt` — ROS topic 7개에서 동기 프레임을 저장한 출력
4. `04_calibration_success.txt` — 격자와 빨간 방향 마커가 모두 검출된 출력
5. `05_benchmark_success.txt` — one-pass remap 캐시와 합성 성능 출력
6. `06_runtime_success.txt` — 실시간 노드 시작 및 첫 BEV 발행 출력
7. `07_failure_examples.txt` — 현장에서 자주 만나는 실패와 프로그램의 조치 문구

실차에서는 값을 직접 타이핑하기보다 통합 UI의 **간편 설정**, **전체 진단**, **카메라 촬영**을 우선 사용하세요. 이 파일들은 정상 출력과 비교할 때 사용합니다.
