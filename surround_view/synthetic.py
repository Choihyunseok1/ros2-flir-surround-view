from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from .calibration import AutoCalibrator, save_calibration
from .composer import SurroundComposer
from .config import load_config


def make_bev(width: int = 1280, height: int = 960) -> np.ndarray:
    image = np.full((height, width, 3), (68, 72, 70), dtype=np.uint8)
    rng = np.random.default_rng(42)
    noise = rng.normal(0, 6, image.shape[:2]).astype(np.int16)
    image = np.clip(image.astype(np.int16) + noise[..., None], 0, 255).astype(np.uint8)

    origin = (370, 300)
    square = 60
    outer_x, outer_y = origin[0] - square, origin[1] - square
    for row in range(7):
        for column in range(10):
            color = (235, 235, 235) if (row + column) % 2 == 0 else (25, 25, 25)
            top_left = (outer_x + column * square, outer_y + row * square)
            bottom_right = (top_left[0] + square, top_left[1] + square)
            cv2.rectangle(image, top_left, bottom_right, color, -1)
    cv2.rectangle(
        image,
        (outer_x - 6, outer_y - 6),
        (outer_x + 10 * square + 6, outer_y + 7 * square + 6),
        (245, 245, 245),
        6,
    )
    # Asymmetric red orientation mark: nearest inner corner becomes the common BEV origin.
    cv2.circle(image, (outer_x - 25, outer_y - 25), 18, (20, 20, 245), -1, cv2.LINE_AA)

    for index, point in enumerate(((150, 180), (1080, 180), (1120, 760), (180, 790))):
        cv2.circle(image, point, 30 + 4 * index, (40 + 40 * index, 210, 220 - 35 * index), -1)
        cv2.putText(
            image,
            f"P{index + 1}",
            (point[0] - 26, point[1] + 7),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (10, 10, 10),
            2,
            cv2.LINE_AA,
        )
    cv2.line(image, (80, 80), (1200, 880), (190, 110, 40), 8, cv2.LINE_AA)
    cv2.putText(
        image,
        "SYNTHETIC PARKING GRID",
        (365, 875),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.0,
        (245, 210, 80),
        2,
        cv2.LINE_AA,
    )
    return image


def _camera_quads() -> list[np.ndarray]:
    return [
        np.float32([[130, 140], [1140, 120], [1190, 830], [100, 810]]),
        np.float32([[80, 190], [1050, 80], [1220, 750], [190, 880]]),
        np.float32([[250, 80], [1210, 190], [1040, 880], [90, 720]]),
        np.float32([[180, 100], [1090, 100], [1240, 850], [40, 850]]),
        np.float32([[100, 120], [1180, 180], [1110, 840], [150, 800]]),
        np.float32([[220, 130], [1160, 100], [1190, 760], [80, 870]]),
        np.float32([[60, 100], [1100, 160], [1230, 870], [170, 760]]),
        np.float32([[170, 70], [1180, 230], [1080, 890], [100, 700]]),
    ]


def generate_dataset(
    destination: str | Path,
    camera_count: int = 7,
    calibrate: bool = True,
) -> Path:
    if camera_count < 2 or camera_count > len(_camera_quads()):
        raise ValueError(f"camera_count must be between 2 and {len(_camera_quads())}")
    root = Path(destination).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    bev = make_bev()
    cv2.imwrite(str(root / "expected_bev.png"), bev)

    camera_corners = np.float32([[0, 0], [639, 0], [639, 479], [0, 479]])
    cameras = []
    ground_truth = {}
    for index, quad in enumerate(_camera_quads()[:camera_count]):
        name = f"cam_{index}"
        camera_to_bev = cv2.getPerspectiveTransform(camera_corners, quad)
        camera_image = cv2.warpPerspective(
            bev,
            np.linalg.inv(camera_to_bev),
            (640, 480),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(35, 35, 35),
        )
        gain = 0.82 + index * 0.055
        camera_image = np.clip(camera_image.astype(np.float32) * gain, 0, 255).astype(np.uint8)
        image_name = f"{name}.png"
        cv2.imwrite(str(root / image_name), camera_image)
        cameras.append(
            {
                "name": name,
                "topic": f"/{name}/image_raw",
                "path": image_name,
                "intrinsic": None,
                "layout": {
                    "x": round(0.5 + 0.4 * math.cos(-math.pi / 2 + 2 * math.pi * index / camera_count), 3),
                    "y": round(0.5 + 0.4 * math.sin(-math.pi / 2 + 2 * math.pi * index / camera_count), 3),
                    "yaw_deg": round(-90 + 360 * index / camera_count, 1),
                },
            }
        )
        ground_truth[name] = camera_to_bev.tolist()

    config = {
        "intrinsic_file": None,
        "calibration_file": "calibration.yaml",
        "cameras": cameras,
        "calibration": {
            "grid": {
                "inner_corners": [9, 6],
                "square_size_m": 0.4,
                "pixels_per_meter": 150,
                "origin_px": [370, 300],
                "orientation_marker": "red",
            },
            "feature_fallback": {
                "enabled": True,
                "max_features": 4000,
                "ratio_test": 0.72,
                "min_matches": 16,
                "ransac_threshold_px": 3.0,
            },
            "manual_pairs": [
                [f"cam_{index}", f"cam_{(index + 1) % camera_count}"]
                for index in range(camera_count)
            ],
        },
        "output": {
            "size": [1280, 960],
            "topic": "/surround_view/image",
            "frame_id": "base_link",
            "preview_path": "result_preview.jpg",
            "feather_px": 50,
            "exposure_compensation": True,
            "car_mask": [[535, 390], [745, 390], [745, 570], [535, 570]],
            "car_mask_color": [42, 42, 46],
        },
        "runtime": {
            "sync_slop_sec": 0.12,
            "queue_size": 5,
            "capture_timeout_sec": 15,
            "opencv_threads": 0,
        },
    }
    config_path = root / "sample.yaml"
    with config_path.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(config, stream, sort_keys=False)
    with (root / "ground_truth.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump({"homographies": ground_truth}, stream, sort_keys=False)

    if calibrate:
        loaded = load_config(config_path)
        images = {
            camera.name: cv2.imread(str(camera.path), cv2.IMREAD_COLOR)
            for camera in loaded.cameras
        }
        engine = AutoCalibrator(loaded)
        result, prepared = engine.calibrate(images)
        save_calibration(result, loaded.calibration_file)
        preview = SurroundComposer(loaded, result, engine.undistorter).compose(
            prepared, already_undistorted=True
        )
        cv2.imwrite(str(loaded.output.preview_path), preview)
    return config_path


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Generate and calibrate a synthetic data set")
    parser.add_argument("--output", default="sample_data", help="output directory")
    parser.add_argument("--cameras", type=int, default=7, help="number of cameras (2-8)")
    parser.add_argument("--no-calibrate", action="store_true")
    args = parser.parse_args(argv)
    path = generate_dataset(args.output, args.cameras, not args.no_calibrate)
    print(f"Synthetic config: {path}")
    if not args.no_calibrate:
        print(f"Calibration: {path.parent / 'calibration.yaml'}")
        print(f"Preview: {path.parent / 'result_preview.jpg'}")


if __name__ == "__main__":
    main()
