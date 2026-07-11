from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

import surround_view.calibration as calibration_module
from surround_view.calibration import (
    AutoCalibrator,
    CalibrationResult,
    CalibrationError,
    CameraCalibration,
    load_calibration,
    save_calibration,
)
from surround_view.cli import offline_main
from surround_view.composer import SurroundComposer
from surround_view.config import load_config
from surround_view.doctor import inspect_config
from surround_view.intrinsics import build_undistorter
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
    assert sum("빨간 방향 마커 확인" in message for message in engine.messages) == 7

    save_calibration(result, config.calibration_file)
    reloaded = load_calibration(config.calibration_file)
    composer = SurroundComposer(config, reloaded, engine.undistorter)
    output = composer.compose(
        prepared, already_undistorted=True
    )
    assert output.shape == (960, 1280, 3)
    assert output.mean() > 35
    center = output[420:540, 570:710]
    assert np.all(np.median(center.reshape(-1, 3), axis=0) == [42, 42, 46])
    cache_memory = composer.cache_memory_bytes
    cache_keys = tuple(composer._plans)
    composer.compose(prepared, already_undistorted=True)
    assert composer.cache_memory_bytes == cache_memory
    assert tuple(composer._plans) == cache_keys


def test_feature_fallback_connects_camera_without_grid_detection(tmp_path: Path, monkeypatch):
    config_path = generate_dataset(tmp_path / "fallback", camera_count=7, calibrate=False)
    config = load_config(config_path)
    original = calibration_module.detect_grid_homography
    original_extract = calibration_module.extract_features
    call_count = 0
    extract_count = 0

    def miss_last_camera(image, current_config):
        nonlocal call_count
        call_count += 1
        if call_count == 7:
            return None
        return original(image, current_config)

    def count_extract(image, current_config):
        nonlocal extract_count
        extract_count += 1
        return original_extract(image, current_config)

    monkeypatch.setattr(calibration_module, "detect_grid_homography", miss_last_camera)
    monkeypatch.setattr(calibration_module, "extract_features", count_extract)
    result, _ = AutoCalibrator(config).calibrate(_images(config))
    assert result.cameras["cam_6"].method.startswith("feature:")
    assert (result.cameras["cam_6"].inliers or 0) >= 10
    assert extract_count == 7


def test_manual_no_overlap_skips_pair_and_tries_another_reference(tmp_path: Path):
    config_path = generate_dataset(tmp_path / "manual_skip", camera_count=3, calibrate=False)
    raw = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    raw["calibration"]["manual_pairs"] = [["cam_0", "cam_1"], ["cam_0", "cam_2"]]
    config_path.write_text(yaml.safe_dump(raw, sort_keys=False), encoding="utf-8")
    config = load_config(config_path)
    engine = AutoCalibrator(config)
    result = CalibrationResult(config.output.size)
    result.cameras["cam_0"] = CameraCalibration(np.eye(3), "grid")
    calls = []
    square = np.float32([[10, 10], [110, 10], [110, 110], [10, 110]])

    def linker(_source, _reference, source_name, reference_name):
        calls.append((source_name, reference_name))
        if (source_name, reference_name) == ("cam_1", "cam_0"):
            empty = np.empty((0, 2), dtype=np.float32)
            return empty, empty.copy()
        return square, square.copy()

    images = {name: np.zeros((120, 120, 3), np.uint8) for name in config.camera_names}
    engine._connect_manually(images, result, linker)

    assert set(result.cameras) == set(config.camera_names)
    assert calls[:2] == [("cam_1", "cam_0"), ("cam_2", "cam_0")]
    assert calls[2] == ("cam_1", "cam_2")
    assert any("대응점 없음(N)" in message for message in engine.messages)


def test_offline_cli_uses_saved_homographies(tmp_path: Path):
    config_path = generate_dataset(tmp_path / "offline", camera_count=3, calibrate=True)
    output_path = tmp_path / "offline_result.png"
    assert offline_main(
        ["--config", str(config_path), "--output", str(output_path)]
    ) == 0
    output = cv2.imread(str(output_path), cv2.IMREAD_COLOR)
    assert output is not None
    assert output.shape == (960, 1280, 3)


def test_doctor_accepts_complete_sample(tmp_path: Path):
    config_path = generate_dataset(tmp_path / "doctor", camera_count=4, calibrate=True)
    checks = inspect_config(load_config(config_path))
    assert not [check for check in checks if check.level == "FAIL"]
    assert any(check.subject == "calibration" and check.level == "OK" for check in checks)


def test_one_pass_intrinsic_remap_matches_undistorter(tmp_path: Path):
    root = Path(__file__).parents[1]
    raw = np.zeros((240, 384, 3), dtype=np.uint8)
    raw[..., 0] = np.arange(384, dtype=np.uint16)[None, :] % 256
    raw[..., 1] = np.arange(240, dtype=np.uint16)[:, None] % 256
    cv2.circle(raw, (192, 120), 55, (220, 80, 180), -1, cv2.LINE_AA)
    paths = []
    for name in ("left", "right"):
        path = tmp_path / f"{name}.png"
        cv2.imwrite(str(path), raw)
        paths.append(path)
    config_path = tmp_path / "intrinsic.yaml"
    payload = {
        "intrinsic_file": str(root / "flir_intrinsic_calibration.txt"),
        "calibration_file": str(tmp_path / "calibration.yaml"),
        "cameras": [
            {"name": name, "topic": f"/{name}", "path": str(path), "intrinsic": 0}
            for name, path in zip(("left", "right"), paths)
        ],
        "output": {
            "size": [320, 200],
            "preview_path": str(tmp_path / "preview.png"),
            "exposure_compensation": False,
            "feather_px": 8,
        },
    }
    config_path.write_text(yaml.safe_dump(payload), encoding="utf-8")
    config = load_config(config_path)
    calibration = CalibrationResult((320, 200))
    for name in config.camera_names:
        calibration.cameras[name] = CameraCalibration(np.eye(3), "test")
    undistorter = build_undistorter(config.intrinsic_file)
    output = SurroundComposer(config, calibration, undistorter).compose(
        {"left": raw, "right": raw}
    )
    expected = undistorter.apply(raw, 0)[:200, :320]
    difference = np.abs(output[4:-4, 4:-4].astype(np.int16) - expected[4:-4, 4:-4].astype(np.int16))
    assert float(difference.mean()) < 0.8


def test_calibration_failure_explains_dark_images(tmp_path: Path):
    config_path = generate_dataset(tmp_path / "dark", camera_count=2, calibrate=False)
    config = load_config(config_path)
    dark = {
        camera.name: np.zeros((480, 640, 3), dtype=np.uint8)
        for camera in config.cameras
    }
    with pytest.raises(CalibrationError) as caught:
        AutoCalibrator(config).calibrate(dark)
    message = str(caught.value)
    assert "너무 어두움" in message
    assert "조치:" in message
