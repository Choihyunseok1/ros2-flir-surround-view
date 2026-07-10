from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from .calibration import CalibrationError, ImageQuality, load_calibration
from .config import AppConfig, load_config
from .intrinsics import load_intrinsics


@dataclass(frozen=True)
class Check:
    level: str
    subject: str
    message: str
    action: str = ""

    def render(self) -> str:
        suffix = f" | 조치: {self.action}" if self.action else ""
        return f"[{self.level}] {self.subject}: {self.message}{suffix}"


def inspect_config(config: AppConfig, ros_topics: dict[str, list[str]] | None = None) -> list[Check]:
    checks: list[Check] = []
    checks.append(Check("OK", "config", f"카메라 {len(config.cameras)}대, 출력 {config.output.size[0]}x{config.output.size[1]}"))

    intrinsic_entries = {}
    if config.intrinsic_file:
        if not config.intrinsic_file.is_file():
            checks.append(Check("FAIL", "intrinsic", f"파일 없음: {config.intrinsic_file}", "intrinsic_file 경로를 수정하세요"))
        else:
            try:
                intrinsic_entries = load_intrinsics(config.intrinsic_file)
                checks.append(Check("OK", "intrinsic", f"{config.intrinsic_file.name} 파싱 성공"))
            except (OSError, ValueError) as error:
                checks.append(Check("FAIL", "intrinsic", str(error), "txt 형식과 권한을 확인하세요"))
    for camera in config.cameras:
        if camera.intrinsic is not None and str(camera.intrinsic) not in intrinsic_entries:
            checks.append(Check("FAIL", camera.name, f"intrinsic '{camera.intrinsic}' 없음", "동일 모델이면 intrinsic: 0을 사용하세요"))
        if not camera.path.is_file():
            checks.append(Check("WARN", camera.name, f"저장 영상 없음: {camera.path}", "UI에서 '1. 카메라 촬영'을 누르세요"))
            continue
        image = cv2.imread(str(camera.path), cv2.IMREAD_COLOR)
        if image is None:
            checks.append(Check("FAIL", camera.name, "영상 파일을 OpenCV가 읽지 못함", "PNG/JPG 파일과 읽기 권한을 확인하세요"))
            continue
        quality = ImageQuality.measure(image)
        message = f"{image.shape[1]}x{image.shape[0]}, 밝기 {quality.brightness:.0f}, 선명도 {quality.sharpness:.0f}"
        if quality.brightness < 30 or quality.brightness > 230 or quality.sharpness < 35:
            checks.append(Check("WARN", camera.name, message, quality.grid_failure_reason(config.grid.inner_corners)))
        else:
            checks.append(Check("OK", camera.name, message))

    if not config.calibration_file.is_file():
        checks.append(Check("WARN", "calibration", f"아직 없음: {config.calibration_file}", "촬영 후 '2. 자동 보정'을 누르세요"))
    else:
        try:
            calibration = load_calibration(config.calibration_file)
            missing = set(config.camera_names) - set(calibration.cameras)
            if missing:
                checks.append(Check("FAIL", "calibration", f"누락 카메라: {sorted(missing)}", "카메라 목록 변경 후에는 다시 보정하세요"))
            elif tuple(calibration.output_size) != tuple(config.output.size):
                checks.append(Check("FAIL", "calibration", "저장 당시 출력 크기와 config가 다름", "출력 크기를 복구하거나 다시 보정하세요"))
            else:
                unstable = [
                    name for name, item in calibration.cameras.items()
                    if not np.isfinite(item.homography).all() or abs(np.linalg.det(item.homography)) < 1e-9
                ]
                if unstable:
                    checks.append(Check("FAIL", "calibration", f"비정상 homography: {unstable}", "다시 보정하세요"))
                else:
                    checks.append(Check("OK", "calibration", f"{len(calibration.cameras)}대 homography 사용 가능"))
        except (CalibrationError, OSError, ValueError, KeyError) as error:
            checks.append(Check("FAIL", "calibration", str(error), "파일을 지우고 다시 보정하세요"))

    output_pixels = config.output.size[0] * config.output.size[1]
    estimated_mib = len(config.cameras) * output_pixels * 10 / (1024 * 1024)
    level = "WARN" if estimated_mib > 350 else "OK"
    action = "출력 크기를 낮추면 메모리와 지연이 줄어듭니다" if level == "WARN" else ""
    checks.append(Check(level, "성능", f"고정 remap/feather 캐시 예상 {estimated_mib:.0f} MiB", action))

    if ros_topics is not None:
        for camera in config.cameras:
            types = ros_topics.get(camera.topic)
            if not types:
                checks.append(Check("FAIL", camera.name, f"ROS topic 없음: {camera.topic}", "FLIR 드라이버 또는 topic 이름을 확인하세요"))
            elif "sensor_msgs/msg/Image" not in types:
                checks.append(Check("FAIL", camera.name, f"topic type이 Image가 아님: {types}", "raw Image topic을 지정하세요"))
            else:
                checks.append(Check("OK", camera.name, f"ROS topic 발견: {camera.topic}"))
    return checks


def discover_ros_topics() -> dict[str, list[str]]:
    try:
        import rclpy
    except ImportError as error:
        raise RuntimeError("ROS2 Python을 찾지 못했습니다. /opt/ros/humble/setup.bash를 source하세요") from error
    rclpy.init()
    node = rclpy.create_node("surround_view_doctor")
    try:
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        return {name: types for name, types in node.get_topic_names_and_types()}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def doctor_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check surround-view readiness with actionable reasons")
    parser.add_argument("--config", required=True)
    parser.add_argument("--ros", action="store_true", help="also inspect live ROS topics")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        topics = discover_ros_topics() if args.ros else None
        checks = inspect_config(config, topics)
        for check in checks:
            print(check.render())
        failures = sum(check.level == "FAIL" for check in checks)
        warnings = sum(check.level == "WARN" for check in checks)
        print(f"요약: FAIL {failures}, WARN {warnings}, OK {len(checks) - failures - warnings}")
        return 2 if failures else 0
    except (OSError, ValueError, RuntimeError) as error:
        print(f"[FAIL] 진단 시작 실패: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(doctor_main())
