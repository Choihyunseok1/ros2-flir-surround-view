#!/usr/bin/env python3
"""Generate real screenshots and computer-vision figures used by the Korean guidebook."""

from __future__ import annotations

import argparse
import copy
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from surround_view.bev_tuner import BevTuner
from surround_view.calibration import AutoCalibrator, extract_features, load_calibration
from surround_view.cli import load_images
from surround_view.composer import SurroundComposer
from surround_view.config import load_config
from surround_view.ui import CameraOverviewDialog, SettingsDialog, SurroundUI

DEFAULT_OUTPUT = ROOT / "docs" / "guidebook" / "assets"


def _mask_shift_and_bits(mask: int) -> tuple[int, int]:
    if mask == 0:
        return 0, 1
    shift = (mask & -mask).bit_length() - 1
    bits = (mask >> shift).bit_length()
    return shift, (1 << bits) - 1


def read_xwd(path: Path) -> Image.Image:
    """Read the common 24/32-bit TrueColor XWD emitted by XWayland."""
    data = path.read_bytes()
    if len(data) < 100:
        raise RuntimeError("XWD capture is incomplete")
    header = struct.unpack(">25I", data[:100])
    (
        header_size,
        version,
        pixmap_format,
        _depth,
        width,
        height,
        _xoffset,
        byte_order,
        _bitmap_unit,
        _bitmap_bit_order,
        _bitmap_pad,
        bits_per_pixel,
        bytes_per_line,
        _visual_class,
        red_mask,
        green_mask,
        blue_mask,
        _bits_per_rgb,
        _colormap_entries,
        color_count,
        *_window_fields,
    ) = header
    if version != 7 or pixmap_format != 2 or bits_per_pixel not in (24, 32):
        raise RuntimeError(
            f"Unsupported XWD: version={version}, format={pixmap_format}, bpp={bits_per_pixel}"
        )
    offset = header_size + color_count * 12
    raw = memoryview(data)[offset : offset + bytes_per_line * height]
    if bits_per_pixel == 32:
        rows = np.frombuffer(raw, dtype=np.uint8).reshape(height, bytes_per_line)
        pixels = rows[:, : width * 4].copy().view("<u4" if byte_order == 0 else ">u4").reshape(height, width)
    else:
        rows = np.frombuffer(raw, dtype=np.uint8).reshape(height, bytes_per_line)
        triples = rows[:, : width * 3].reshape(height, width, 3).astype(np.uint32)
        if byte_order == 0:
            pixels = triples[..., 0] | triples[..., 1] << 8 | triples[..., 2] << 16
        else:
            pixels = triples[..., 2] | triples[..., 1] << 8 | triples[..., 0] << 16
    channels = []
    for mask in (red_mask, green_mask, blue_mask):
        shift, maximum = _mask_shift_and_bits(mask)
        channels.append((((pixels & mask) >> shift) * 255 // maximum).astype(np.uint8))
    return Image.fromarray(np.dstack(channels), "RGB")


def capture_widget(widget, destination: Path) -> None:
    widget.update_idletasks()
    widget.update()
    widget.lift()
    time.sleep(0.45)
    widget.update()
    with tempfile.NamedTemporaryFile(suffix=".xwd", delete=False) as temporary:
        xwd_path = Path(temporary.name)
    try:
        subprocess.run(
            ["xwd", "-silent", "-id", hex(widget.winfo_id()), "-out", str(xwd_path)],
            check=True,
        )
        read_xwd(xwd_path).save(destination, optimize=True)
    finally:
        xwd_path.unlink(missing_ok=True)


def capture_tk_screens(config_path: Path, output: Path) -> None:
    if not os.environ.get("DISPLAY"):
        raise RuntimeError("DISPLAY is required to refresh UI screenshots")
    import tkinter as tk

    root = tk.Tk()
    root.geometry("1500x930+40+40")
    app = SurroundUI(root, config_path)
    app.state_text.set("자동 calibration 완료 · 카메라 7대 · 실시간 준비")
    app.append_log("[OK] config: 카메라 7대, 출력 1280x960")
    app.append_log("[OK] cam_0 ~ cam_6: 격자 자동 검출, 빨간 방향 마커 확인")
    app.append_log("[OK] calibration: 재투영 오차 0.11~0.32 px")
    app.append_log("[OK] 성능: one-pass remap 캐시 82 MiB")
    capture_widget(root, output / "ui_main.png")

    settings = SettingsDialog(root, config_path, lambda: None)
    settings.window.geometry("1180x720+90+80")
    capture_widget(settings.window, output / "ui_settings.png")
    settings.window.destroy()

    overview = CameraOverviewDialog(root, app.config)
    overview.window.geometry("1220x860+80+60")
    capture_widget(overview.window, output / "ui_camera_overview.png")
    overview.window.destroy()
    app.close()

    config = load_config(config_path)
    calibration = load_calibration(config.calibration_file)
    root = tk.Tk()
    tuner = BevTuner(root, config, calibration, load_images(config))
    tuner.selected.set("cam_2")
    tuner.render()
    root.geometry(f"{tuner.display_width + 340}x{max(760, tuner.display_height + 60)}+40+30")
    capture_widget(root, output / "ui_bev_tuner.png")
    root.destroy()


def generate_cv_figures(config_path: Path, output: Path) -> None:
    config = load_config(config_path)
    images = load_images(config)
    engine = AutoCalibrator(config)
    prepared = engine.prepare_images(images)

    grid_image = prepared["cam_0"].copy()
    gray = cv2.cvtColor(grid_image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(
        gray,
        config.grid.inner_corners,
        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE,
    )
    if found:
        cv2.drawChessboardCorners(grid_image, config.grid.inner_corners, corners, True)
    hsv = cv2.cvtColor(grid_image, cv2.COLOR_BGR2HSV)
    red = cv2.bitwise_or(
        cv2.inRange(hsv, (0, 100, 70), (12, 255, 255)),
        cv2.inRange(hsv, (168, 100, 70), (180, 255, 255)),
    )
    contours, _ = cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        contour = max(contours, key=cv2.contourArea)
        x, y, width, height = cv2.boundingRect(contour)
        cv2.rectangle(grid_image, (x - 8, y - 8), (x + width + 8, y + height + 8), (0, 255, 255), 3)
    cv2.imwrite(str(output / "grid_detection.png"), grid_image)

    first = extract_features(prepared["cam_0"], config)
    second = extract_features(prepared["cam_1"], config)
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    pairs = matcher.knnMatch(first.descriptors, second.descriptors, k=2)
    matches = [pair[0] for pair in pairs if len(pair) == 2 and pair[0].distance < 0.72 * pair[1].distance]
    matches = sorted(matches, key=lambda item: item.distance)[:45]
    visualization = cv2.drawMatches(
        prepared["cam_0"],
        list(first.keypoints),
        prepared["cam_1"],
        list(second.keypoints),
        matches,
        None,
        flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS,
    )
    cv2.imwrite(str(output / "feature_matches.png"), visualization)

    calibration = load_calibration(config.calibration_file)
    aligned = SurroundComposer(config, calibration, engine.undistorter).compose(
        prepared, already_undistorted=True
    )
    cv2.imwrite(str(output / "bev_aligned.png"), aligned)
    misaligned_calibration = copy.deepcopy(calibration)
    angle = np.deg2rad(2.0)
    center_x, center_y = config.output.size[0] / 2, config.output.size[1] / 2
    cosine, sine = np.cos(angle), np.sin(angle)
    transform = np.array(
        [
            [cosine, -sine, center_x - cosine * center_x + sine * center_y + 24],
            [sine, cosine, center_y - sine * center_x - cosine * center_y - 14],
            [0, 0, 1],
        ],
        dtype=np.float64,
    )
    item = misaligned_calibration.cameras["cam_2"]
    item.homography = transform @ item.homography
    misaligned = SurroundComposer(
        config, misaligned_calibration, engine.undistorter
    ).compose(prepared, already_undistorted=True)
    cv2.imwrite(str(output / "bev_misaligned.png"), misaligned)

    source = prepared["cam_0"]
    panels = [
        ("GOOD", source),
        ("TOO DARK", np.clip(source.astype(np.float32) * 0.22, 0, 255).astype(np.uint8)),
        ("BLURRED", cv2.GaussianBlur(source, (25, 25), 0)),
        ("OVEREXPOSED", np.clip(source.astype(np.float32) * 2.2 + 75, 0, 255).astype(np.uint8)),
    ]
    rendered = []
    for label, panel in panels:
        panel = cv2.resize(panel, (360, 270), interpolation=cv2.INTER_AREA)
        cv2.rectangle(panel, (0, 0), (360, 38), (15, 23, 42), -1)
        cv2.putText(panel, label, (12, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (245, 245, 245), 2, cv2.LINE_AA)
        rendered.append(panel)
    cv2.imwrite(str(output / "quality_examples.png"), cv2.hconcat(rendered))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(ROOT / "sample_data" / "sample.yaml"))
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    parser.add_argument("--skip-ui", action="store_true")
    args = parser.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    config = Path(args.config).resolve()
    generate_cv_figures(config, output)
    if not args.skip_ui:
        capture_tk_screens(config, output)
    print(f"Guide assets: {output}")


if __name__ == "__main__":
    main()
