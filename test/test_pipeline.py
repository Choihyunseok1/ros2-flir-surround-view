from pathlib import Path

import cv2
import numpy as np

import surround_view.calibration as calibration_module
from surround_view.calibration import AutoCalibrator, load_calibration, save_calibration
from surround_view.cli import offline_main
from surround_view.composer import SurroundComposer
from surround_view.config import load_config
from surround_view.synthetic import generate_dataset


def _images(config):
    return {
        camera.name: cv2.imread(str(camera.path), cv2.IMREAD_COLOR)
        for camera in config.cameras
    }


def test_seven_camera_auto_calibration_compose_and_reload(tmp_path: Path):
    config_path = generate_dataset(tmp_path / "sample", camera_count=7, calibrate=False)
    config = load_config(config_path)
    engine = AutoCalibrator(config)
    result, prepared = engine.calibrate(_images(config))

    assert len(result.cameras) == 7
    assert all(item.method == "grid" for item in result.cameras.values())
    assert max(item.error_px or 0.0 for item in result.cameras.values()) < 0.6

    save_calibration(result, config.calibration_file)
    reloaded = load_calibration(config.calibration_file)
    output = SurroundComposer(config, reloaded, engine.undistorter).compose(
        prepared, already_undistorted=True
    )
    assert output.shape == (960, 1280, 3)
    assert output.mean() > 35
    center = output[420:540, 570:710]
    assert np.all(np.median(center.reshape(-1, 3), axis=0) == [42, 42, 46])


def test_feature_fallback_connects_camera_without_grid_detection(tmp_path: Path, monkeypatch):
    config_path = generate_dataset(tmp_path / "fallback", camera_count=7, calibrate=False)
    config = load_config(config_path)
    original = calibration_module.detect_grid_homography
    call_count = 0

    def miss_last_camera(image, current_config):
        nonlocal call_count
        call_count += 1
        if call_count == 7:
            return None
        return original(image, current_config)

    monkeypatch.setattr(calibration_module, "detect_grid_homography", miss_last_camera)
    result, _ = AutoCalibrator(config).calibrate(_images(config))
    assert result.cameras["cam_6"].method.startswith("feature:")
    assert (result.cameras["cam_6"].inliers or 0) >= 10


def test_offline_cli_uses_saved_homographies(tmp_path: Path):
    config_path = generate_dataset(tmp_path / "offline", camera_count=3, calibrate=True)
    output_path = tmp_path / "offline_result.png"
    assert offline_main(
        ["--config", str(config_path), "--output", str(output_path)]
    ) == 0
    output = cv2.imread(str(output_path), cv2.IMREAD_COLOR)
    assert output is not None
    assert output.shape == (960, 1280, 3)
