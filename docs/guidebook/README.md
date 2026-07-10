# ROS2 FLIR Surround View 실차 가이드북

완성된 PDF: [ROS2_FLIR_Surround_View_실차_가이드북.pdf](ROS2_FLIR_Surround_View_실차_가이드북.pdf)

## 포함 내용

- 28쪽 A4 한국어 실차 작업서
- 실제 통합 UI, 간편 설정, 7-camera 전체 화면, BEV 편집기 캡처
- 격자/빨간 방향 마커 검출과 특징점 매칭 시각화
- 정상 BEV와 고의로 틀어진 BEV 비교
- 장착·격자 제작·동기 촬영·자동 보정·수동 보정·실시간 실행
- 성능 최적화, 실패 원인별 조치, 현장 팁과 체크리스트
- `examples/`의 복사 가능한 config와 단계별 정상/실패 로그

## PDF 다시 만들기

Committed 이미지와 원고로 PDF만 다시 렌더링할 때:

```bash
./scripts/build_guidebook.sh
```

필요 도구는 `pandoc`, `google-chrome`, `pdfinfo`, `pdftotext`입니다. 빌드 스크립트는 PDF가 A4 20쪽 이상인지, 핵심 한글 본문이 실제로 들어갔는지 자동 검사합니다.

## 실제 화면·CV 그림 갱신

UI가 표시되는 데스크톱 세션에서:

```bash
python3 -m pip install -r docs/guidebook/requirements-docs.txt
python3 scripts/capture_guide_assets.py
./scripts/build_guidebook.sh
```

UI 캡처가 필요 없으면 `--skip-ui`로 검출·매칭·BEV 그림만 갱신할 수 있습니다.

```bash
python3 scripts/capture_guide_assets.py --skip-ui
```

원고는 `ROS2_FLIR_SURROUND_VIEW_GUIDE_KO.md`, 인쇄 스타일은 `guidebook.css`, 사용 이미지와 벡터 도해는 `assets/`에 있습니다.
