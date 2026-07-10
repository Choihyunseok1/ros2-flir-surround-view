#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
GUIDE="$ROOT/docs/guidebook"
SOURCE="$GUIDE/ROS2_FLIR_SURROUND_VIEW_GUIDE_KO.md"
CSS="$GUIDE/guidebook.css"
BUILD="$GUIDE/build"
HTML="$BUILD/guidebook.html"
PDF="$GUIDE/ROS2_FLIR_Surround_View_실차_가이드북.pdf"

for command in pandoc google-chrome pdfinfo pdftotext; do
  if ! command -v "$command" >/dev/null 2>&1; then
    echo "[FAIL] PDF 빌드 도구 없음: $command" >&2
    exit 2
  fi
done

mkdir -p "$BUILD"

echo "[1/3] Markdown + assets → embedded HTML"
pandoc "$SOURCE" \
  --from=gfm+raw_html \
  --to=html5 \
  --standalone \
  --embed-resources \
  --resource-path="$GUIDE:$ROOT" \
  --css="$CSS" \
  --section-divs \
  --metadata=pagetitle:"ROS2 FLIR Surround View 실차 가이드북" \
  --metadata=lang:ko-KR \
  --output="$HTML"

echo "[2/3] Chromium A4 PDF 렌더링"
google-chrome \
  --headless=new \
  --no-sandbox \
  --disable-gpu \
  --disable-dev-shm-usage \
  --allow-file-access-from-files \
  --no-pdf-header-footer \
  --run-all-compositor-stages-before-draw \
  --virtual-time-budget=2500 \
  --print-to-pdf="$PDF" \
  "file://$HTML" >/dev/null 2>&1

echo "[3/3] PDF 구조와 본문 검증"
test -s "$PDF"
pages="$(pdfinfo "$PDF" | awk '/^Pages:/ {print $2}')"
bytes="$(stat -c %s "$PDF")"
pdftotext "$PDF" "$BUILD/guidebook.txt"
grep -q "BEV에서 직접 미세 조정" "$BUILD/guidebook.txt"
grep -q "빨간 방향 마커" "$BUILD/guidebook.txt"
if [[ -z "$pages" || "$pages" -lt 20 || "$bytes" -lt 1000000 ]]; then
  echo "[FAIL] PDF가 예상보다 작습니다: pages=$pages bytes=$bytes" >&2
  exit 2
fi

echo "[OK] $PDF"
echo "[OK] pages=$pages size=$(du -h "$PDF" | cut -f1)"
