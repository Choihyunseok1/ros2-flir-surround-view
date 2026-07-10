from __future__ import annotations

import argparse
import statistics
import sys
import time

from .calibration import CalibrationError, load_calibration
from .cli import load_images
from .composer import SurroundComposer
from .config import load_config


def benchmark_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Benchmark cached surround-view composition")
    parser.add_argument("--config", required=True)
    parser.add_argument("--frames", type=int, default=20)
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        images = load_images(config)
        composer = SurroundComposer(config, load_calibration(config.calibration_file))
        started = time.perf_counter()
        composer.compose(images)
        warmup = time.perf_counter() - started
        durations = []
        for _ in range(max(1, args.frames)):
            started = time.perf_counter()
            composer.compose(images)
            durations.append(time.perf_counter() - started)
        median = statistics.median(durations)
        p95 = sorted(durations)[min(len(durations) - 1, int(len(durations) * 0.95))]
        print(f"최초 remap/feather 캐시 생성 포함: {warmup * 1000:.1f} ms")
        print(f"캐시 메모리: {composer.cache_memory_bytes / (1024 * 1024):.1f} MiB")
        print(f"합성 중앙값: {median * 1000:.1f} ms ({1.0 / median:.1f} FPS), p95 {p95 * 1000:.1f} ms")
        if median > 0.2:
            print("권장: output.size를 1024 이하로 낮추거나 runtime.opencv_threads를 차량 코어 수에 맞추세요.")
        return 0
    except (CalibrationError, OSError, ValueError, KeyError) as error:
        print(f"ERROR: benchmark 실패: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(benchmark_main())
