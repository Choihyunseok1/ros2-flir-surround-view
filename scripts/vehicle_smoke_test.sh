#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$ROOT"

echo "[1/5] Python 문법"
python3 -m compileall -q surround_view launch
echo "[2/5] 자동 calibration/offline 테스트"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q
echo "[3/5] sample doctor"
python3 -m surround_view.doctor --config sample_data/sample.yaml
echo "[4/5] cached composer benchmark"
python3 -m surround_view.benchmark --config sample_data/sample.yaml --frames 5
echo "[5/5] offline 결과 생성"
python3 -c 'from surround_view.cli import offline_main; raise SystemExit(offline_main(["--config", "sample_data/sample.yaml", "--output", "/tmp/surround-smoke.jpg"]))'
test -s /tmp/surround-smoke.jpg
echo "[OK] smoke test 완료"
