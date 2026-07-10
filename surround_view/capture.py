from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import time

import cv2

from .config import load_config


def _atomic_write(path: Path, image) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    suffix = path.suffix if path.suffix.lower() in {".png", ".jpg", ".jpeg", ".bmp"} else ".png"
    temporary = path.with_name(path.stem + ".capture_tmp" + suffix)
    if not cv2.imwrite(str(temporary), image):
        raise OSError(f"영상 저장 실패: {temporary}")
    os.replace(temporary, path)


def capture_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Capture one synchronized frame from every configured ROS Image topic")
    parser.add_argument("--config", required=True)
    parser.add_argument("--timeout", type=float, help="seconds to wait (default: config runtime value)")
    args = parser.parse_args(argv)
    try:
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
    except ImportError as error:
        print("ERROR: ROS2/cv_bridge를 찾지 못했습니다. Humble 환경을 source하고 설치 스크립트를 다시 실행하세요.", file=sys.stderr)
        print(str(error), file=sys.stderr)
        return 2

    try:
        config = load_config(args.config)
    except (OSError, ValueError) as error:
        print(f"ERROR: config 로드 실패: {error}", file=sys.stderr)
        return 2
    timeout = args.timeout or config.runtime.capture_timeout_sec
    bridge = CvBridge()
    latest: dict[str, tuple[float, object]] = {}
    counts = {camera.name: 0 for camera in config.cameras}
    conversion_errors: dict[str, str] = {}

    rclpy.init()
    node = rclpy.create_node("surround_view_capture")
    subscriptions = []

    def callback(message, name: str) -> None:
        counts[name] += 1
        try:
            stamp = float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9
            latest[name] = (stamp, bridge.imgmsg_to_cv2(message, "bgr8"))
        except Exception as error:
            conversion_errors[name] = str(error)

    for camera in config.cameras:
        subscriptions.append(
            node.create_subscription(
                Image,
                camera.topic,
                lambda message, name=camera.name: callback(message, name),
                qos_profile_sensor_data,
            )
        )

    print(f"카메라 {len(config.cameras)}대 동기 프레임 대기 중 (허용 차이 {config.runtime.sync_slop_sec * 1000:.0f} ms, 제한 {timeout:.1f} s)")
    deadline = time.monotonic() + timeout
    saved = False
    last_spread = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(latest) != len(config.cameras):
                continue
            stamps = [latest[camera.name][0] for camera in config.cameras]
            spread = max(stamps) - min(stamps)
            last_spread = spread
            if spread > config.runtime.sync_slop_sec:
                continue
            for camera in config.cameras:
                _atomic_write(camera.path, latest[camera.name][1])
                print(f"[OK] {camera.name}: {camera.path}")
            print(f"동기 촬영 완료: timestamp 차이 {spread * 1000:.1f} ms")
            saved = True
            break
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if saved:
        return 0
    missing = [camera for camera in config.cameras if counts[camera.name] == 0]
    if missing:
        for camera in missing:
            print(f"[FAIL] {camera.name}: 수신 0장 - topic {camera.topic} 없음/드라이버 정지/QoS 불일치", file=sys.stderr)
        print("조치: surround-doctor --ros로 topic 이름과 타입을 확인하세요.", file=sys.stderr)
    if conversion_errors:
        for name, message in conversion_errors.items():
            print(f"[FAIL] {name}: cv_bridge 변환 실패 - {message}", file=sys.stderr)
    if not missing and last_spread is not None:
        oldest = min(latest, key=lambda name: latest[name][0])
        newest = max(latest, key=lambda name: latest[name][0])
        print(
            f"[FAIL] 모두 수신했지만 timestamp 차이 {last_spread * 1000:.1f} ms가 허용값을 초과했습니다 "
            f"(가장 과거 {oldest}, 가장 최근 {newest}).",
            file=sys.stderr,
        )
        print("조치: 카메라 timestamp의 같은 clock 사용 여부를 확인하거나 sync_slop_sec를 조금 늘리세요.", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(capture_main())
