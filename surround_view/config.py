from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml


@dataclass(frozen=True)
class CameraConfig:
    name: str
    topic: str
    path: Path
    intrinsic: str | int | None = None
    layout: tuple[float, float, float] | None = None


@dataclass(frozen=True)
class GridConfig:
    inner_corners: tuple[int, int] = (9, 6)
    square_size_m: float = 0.4
    pixels_per_meter: float = 150.0
    origin_px: tuple[float, float] = (360.0, 280.0)
    orientation_marker: str = "red"


@dataclass(frozen=True)
class FeatureConfig:
    enabled: bool = True
    max_features: int = 5000
    ratio_test: float = 0.72
    min_matches: int = 18
    ransac_threshold_px: float = 3.0


@dataclass(frozen=True)
class OutputConfig:
    size: tuple[int, int] = (1280, 960)
    topic: str = "/surround_view/image"
    frame_id: str = "base_link"
    preview_path: Path = Path("surround_preview.jpg")
    feather_px: int = 45
    exposure_compensation: bool = True
    car_mask: tuple[tuple[int, int], ...] = ()
    car_mask_color: tuple[int, int, int] = (38, 38, 38)


@dataclass(frozen=True)
class RuntimeConfig:
    sync_slop_sec: float = 0.12
    queue_size: int = 5
    capture_timeout_sec: float = 15.0
    opencv_threads: int = 0


@dataclass(frozen=True)
class AppConfig:
    source_path: Path
    cameras: tuple[CameraConfig, ...]
    grid: GridConfig
    feature: FeatureConfig
    output: OutputConfig
    runtime: RuntimeConfig
    intrinsic_file: Path | None
    calibration_file: Path
    manual_pairs: tuple[tuple[str, str], ...] = field(default_factory=tuple)

    @property
    def camera_names(self) -> tuple[str, ...]:
        return tuple(camera.name for camera in self.cameras)


def _resolve(base: Path, value: str | Path) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else (base / path).resolve()


def _pair(value: Any, name: str, cast: type = float) -> tuple[Any, Any]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f"{name} must contain exactly two values")
    return cast(value[0]), cast(value[1])


def load_config(path: str | Path) -> AppConfig:
    source = Path(path).expanduser().resolve()
    with source.open("r", encoding="utf-8") as stream:
        raw = yaml.safe_load(stream) or {}
    base = source.parent

    camera_rows = raw.get("cameras", [])
    if len(camera_rows) < 2:
        raise ValueError(f"at least two cameras are required, got {len(camera_rows)}")
    cameras_list = []
    for item in camera_rows:
        layout_raw = item.get("layout")
        layout = None
        if layout_raw is not None:
            layout = (
                float(layout_raw.get("x", 0.5)),
                float(layout_raw.get("y", 0.5)),
                float(layout_raw.get("yaw_deg", 0.0)),
            )
            if not 0.0 <= layout[0] <= 1.0 or not 0.0 <= layout[1] <= 1.0:
                raise ValueError(f"camera {item['name']} layout x/y must be between 0 and 1")
        cameras_list.append(
            CameraConfig(
                name=str(item["name"]),
                topic=str(item.get("topic", f"/{item['name']}/image_raw")),
                path=_resolve(base, item.get("path", f"../data/{item['name']}.png")),
                intrinsic=item.get("intrinsic"),
                layout=layout,
            )
        )
    cameras = tuple(cameras_list)
    names = [camera.name for camera in cameras]
    if len(set(names)) != len(names):
        raise ValueError("camera names must be unique")

    grid_raw = raw.get("calibration", {}).get("grid", {})
    grid = GridConfig(
        inner_corners=_pair(grid_raw.get("inner_corners", [9, 6]), "inner_corners", int),
        square_size_m=float(grid_raw.get("square_size_m", 0.4)),
        pixels_per_meter=float(grid_raw.get("pixels_per_meter", 150.0)),
        origin_px=_pair(grid_raw.get("origin_px", [360, 280]), "origin_px", float),
        orientation_marker=str(grid_raw.get("orientation_marker", "red")).lower(),
    )
    if min(grid.inner_corners) < 3 or grid.square_size_m <= 0 or grid.pixels_per_meter <= 0:
        raise ValueError("grid values must be positive and inner_corners must be at least 3x3")

    feature_raw = raw.get("calibration", {}).get("feature_fallback", {})
    feature = FeatureConfig(
        enabled=bool(feature_raw.get("enabled", True)),
        max_features=int(feature_raw.get("max_features", 5000)),
        ratio_test=float(feature_raw.get("ratio_test", 0.72)),
        min_matches=int(feature_raw.get("min_matches", 18)),
        ransac_threshold_px=float(feature_raw.get("ransac_threshold_px", 3.0)),
    )

    output_raw = raw.get("output", {})
    mask = output_raw.get("car_mask", []) or []
    output = OutputConfig(
        size=_pair(output_raw.get("size", [1280, 960]), "output.size", int),
        topic=str(output_raw.get("topic", "/surround_view/image")),
        frame_id=str(output_raw.get("frame_id", "base_link")),
        preview_path=_resolve(base, output_raw.get("preview_path", "../surround_preview.jpg")),
        feather_px=max(1, int(output_raw.get("feather_px", 45))),
        exposure_compensation=bool(output_raw.get("exposure_compensation", True)),
        car_mask=tuple(_pair(point, "car_mask point", int) for point in mask),
        car_mask_color=tuple(int(v) for v in output_raw.get("car_mask_color", [38, 38, 38])),
    )
    if min(output.size) <= 0 or len(output.car_mask_color) != 3:
        raise ValueError("output size and car_mask_color are invalid")

    runtime_raw = raw.get("runtime", {})
    runtime = RuntimeConfig(
        sync_slop_sec=float(runtime_raw.get("sync_slop_sec", 0.12)),
        queue_size=int(runtime_raw.get("queue_size", 5)),
        capture_timeout_sec=float(runtime_raw.get("capture_timeout_sec", 15.0)),
        opencv_threads=int(runtime_raw.get("opencv_threads", 0)),
    )
    if runtime.sync_slop_sec <= 0 or runtime.queue_size < 2 or runtime.capture_timeout_sec <= 0:
        raise ValueError("runtime sync_slop_sec/queue_size/capture_timeout_sec are invalid")

    intrinsic_value = raw.get("intrinsic_file")
    intrinsic_file = _resolve(base, intrinsic_value) if intrinsic_value else None
    calibration_file = _resolve(
        base, raw.get("calibration_file", "~/.ros/surround_view/calibration.yaml")
    )
    pairs = tuple(
        _pair(pair, "manual pair", str)
        for pair in raw.get("calibration", {}).get("manual_pairs", [])
    )
    unknown = {name for pair in pairs for name in pair} - set(names)
    if unknown:
        raise ValueError(f"manual_pairs contains unknown cameras: {sorted(unknown)}")

    return AppConfig(
        source_path=source,
        cameras=cameras,
        grid=grid,
        feature=feature,
        output=output,
        runtime=runtime,
        intrinsic_file=intrinsic_file,
        calibration_file=calibration_file,
        manual_pairs=pairs,
    )
