from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys

import cv2

from .calibration import (
    AutoCalibrator,
    CalibrationError,
    load_calibration,
    refine_camera,
    save_calibration,
)
from .composer import SurroundComposer
from .config import AppConfig, load_config
from .manual_ui import collect_correspondences


def load_images(config: AppConfig) -> dict[str, object]:
    images = {}
    for camera in config.cameras:
        image = cv2.imread(str(camera.path), cv2.IMREAD_COLOR)
        if image is None:
            raise CalibrationError(
                f"{camera.name} 영상을 읽을 수 없습니다: {camera.path}\n"
                "조치: UI의 '1. 카메라 촬영'을 누르거나 config의 path와 파일 권한을 확인하세요."
            )
        images[camera.name] = image
    return images


def _show_preview(image, title: str) -> None:
    if not os.environ.get("DISPLAY") and sys.platform != "win32":
        print("GUI display is unavailable; preview was saved to disk.")
        return
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.imshow(title, image)
    print("Preview window: press any key to close.")
    cv2.waitKey(0)
    cv2.destroyWindow(title)


def _write_preview(path: Path, image) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), image):
        raise CalibrationError(f"failed to write preview: {path}")


def calibrate_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Automatically calibrate planar surround-view cameras"
    )
    parser.add_argument("--config", required=True, help="vehicle YAML config")
    parser.add_argument(
        "--manual",
        action="store_true",
        help="open minimal point-pair GUI only for cameras automatic calibration cannot connect",
    )
    parser.add_argument("--no-gui", action="store_true", help="save preview without showing it")
    parser.add_argument("--preview", help="override preview output path")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        images = load_images(config)
        calibrator = AutoCalibrator(config)
        result, prepared = calibrator.calibrate(
            images, collect_correspondences if args.manual else None
        )
        for message in calibrator.messages:
            print(message)
        save_calibration(result, config.calibration_file)
        composer = SurroundComposer(config, result, calibrator.undistorter)
        preview = composer.compose(prepared, already_undistorted=True)
        preview_path = Path(args.preview).expanduser().resolve() if args.preview else config.output.preview_path
        _write_preview(preview_path, preview)
        print(f"Calibration saved: {config.calibration_file}")
        for name in config.camera_names:
            item = result.cameras[name]
            details = f", error={item.error_px:.3f}px" if item.error_px is not None else ""
            print(f"  {name}: {item.method}{details}")
        print(f"Preview saved: {preview_path}")
        if not args.no_gui:
            _show_preview(preview, "surround-view calibration preview")
        return 0
    except (CalibrationError, ValueError, KeyError, OSError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

def offline_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Compose saved camera images into a BEV")
    parser.add_argument("--config", required=True, help="vehicle YAML config")
    parser.add_argument("--output", help="output image path (default: preview_path in config)")
    parser.add_argument("--show", action="store_true", help="show the composed image")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        calibration = load_calibration(config.calibration_file)
        images = load_images(config)
        output = SurroundComposer(config, calibration).compose(images)
        output_path = Path(args.output).expanduser().resolve() if args.output else config.output.preview_path
        _write_preview(output_path, output)
        print(f"Surround view saved: {output_path}")
        if args.show:
            _show_preview(output, "offline surround view")
        return 0
    except (CalibrationError, ValueError, KeyError, OSError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2


def refine_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Correct one misaligned camera with numbered shared points"
    )
    parser.add_argument("--config", required=True, help="vehicle YAML config")
    parser.add_argument(
        "--pair",
        required=True,
        help="camera to adjust and reference camera, for example rear_left,rear",
    )
    parser.add_argument("--no-gui", action="store_true", help="do not show final preview")
    args = parser.parse_args(argv)
    try:
        source_name, reference_name = [value.strip() for value in args.pair.split(",", 1)]
        config = load_config(args.config)
        if source_name not in config.camera_names or reference_name not in config.camera_names:
            raise ValueError("--pair must contain two camera names from the config")
        result = load_calibration(config.calibration_file)
        images = load_images(config)
        calibrator = AutoCalibrator(config)
        prepared = calibrator.prepare_images(images)
        points = collect_correspondences(
            prepared[source_name], prepared[reference_name], source_name, reference_name
        )
        if points is None:
            print("Refinement cancelled.")
            return 1
        refine_camera(result, source_name, reference_name, *points)
        save_calibration(result, config.calibration_file)
        preview = SurroundComposer(config, result, calibrator.undistorter).compose(
            prepared, already_undistorted=True
        )
        _write_preview(config.output.preview_path, preview)
        print(f"Updated {source_name} against {reference_name}: {config.calibration_file}")
        print(f"Preview saved: {config.output.preview_path}")
        if not args.no_gui:
            _show_preview(preview, "refined surround view")
        return 0
    except (CalibrationError, ValueError, KeyError, OSError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2
