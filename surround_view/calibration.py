from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

import cv2
import numpy as np
import yaml

from .config import AppConfig
from .intrinsics import Undistorter, build_undistorter


class CalibrationError(RuntimeError):
    pass


@dataclass
class CameraCalibration:
    homography: np.ndarray
    method: str
    error_px: float | None = None
    inliers: int | None = None


@dataclass
class CalibrationResult:
    output_size: tuple[int, int]
    cameras: dict[str, CameraCalibration] = field(default_factory=dict)
    created_at: str = field(
        default_factory=lambda: datetime.now(timezone.utc).isoformat(timespec="seconds")
    )


def target_grid_points(config: AppConfig) -> np.ndarray:
    columns, rows = config.grid.inner_corners
    step = config.grid.square_size_m * config.grid.pixels_per_meter
    origin_x, origin_y = config.grid.origin_px
    return np.array(
        [
            [origin_x + column * step, origin_y + row * step]
            for row in range(rows)
            for column in range(columns)
        ],
        dtype=np.float32,
    )


def detect_grid_homography(
    image: np.ndarray, config: AppConfig
) -> tuple[np.ndarray, float, np.ndarray] | None:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    found, corners = cv2.findChessboardCornersSB(gray, config.grid.inner_corners, flags)
    if not found:
        classic_flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        found, corners = cv2.findChessboardCorners(
            gray, config.grid.inner_corners, classic_flags
        )
        if found and corners is not None:
            corners = cv2.cornerSubPix(
                gray,
                corners,
                (5, 5),
                (-1, -1),
                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01),
            )
    if not found or corners is None:
        return None
    source = corners.reshape(-1, 2).astype(np.float32)
    target = target_grid_points(config)
    homography, mask = cv2.findHomography(source, target, cv2.RANSAC, 2.0)
    if homography is None or mask is None or int(mask.sum()) < 4:
        return None
    projected = cv2.perspectiveTransform(source.reshape(-1, 1, 2), homography).reshape(-1, 2)
    inliers = mask.ravel().astype(bool)
    error = float(np.mean(np.linalg.norm(projected[inliers] - target[inliers], axis=1)))
    return homography, error, source


def match_homography(
    source: np.ndarray, reference: np.ndarray, config: AppConfig
) -> tuple[np.ndarray, int, float] | None:
    feature = config.feature
    detector = cv2.SIFT_create(nfeatures=feature.max_features)
    source_gray = cv2.cvtColor(source, cv2.COLOR_BGR2GRAY)
    reference_gray = cv2.cvtColor(reference, cv2.COLOR_BGR2GRAY)
    key_source, desc_source = detector.detectAndCompute(source_gray, None)
    key_reference, desc_reference = detector.detectAndCompute(reference_gray, None)
    if desc_source is None or desc_reference is None:
        return None

    matcher = cv2.BFMatcher(cv2.NORM_L2)
    forward = matcher.knnMatch(desc_source, desc_reference, k=2)
    reverse = matcher.knnMatch(desc_reference, desc_source, k=2)
    reverse_good = {
        pair[0].queryIdx: pair[0].trainIdx
        for pair in reverse
        if len(pair) == 2 and pair[0].distance < feature.ratio_test * pair[1].distance
    }
    good = [
        pair[0]
        for pair in forward
        if len(pair) == 2
        and pair[0].distance < feature.ratio_test * pair[1].distance
        and reverse_good.get(pair[0].trainIdx) == pair[0].queryIdx
    ]
    if len(good) < feature.min_matches:
        return None
    points_source = np.float32([key_source[item.queryIdx].pt for item in good])
    points_reference = np.float32([key_reference[item.trainIdx].pt for item in good])
    homography, mask = cv2.findHomography(
        points_source,
        points_reference,
        cv2.RANSAC,
        feature.ransac_threshold_px,
    )
    if homography is None or mask is None:
        return None
    inliers = int(mask.sum())
    ratio = inliers / len(good)
    if inliers < max(10, feature.min_matches // 2) or ratio < 0.35:
        return None
    if not np.isfinite(homography).all() or abs(np.linalg.det(homography)) < 1e-9:
        return None
    return homography, inliers, ratio


ManualLinker = Callable[[np.ndarray, np.ndarray, str, str], tuple[np.ndarray, np.ndarray] | None]


class AutoCalibrator:
    def __init__(self, config: AppConfig, undistorter: Undistorter | None = None):
        self.config = config
        self.undistorter = undistorter or build_undistorter(config.intrinsic_file)

    def prepare_images(self, images: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
        prepared: dict[str, np.ndarray] = {}
        for camera in self.config.cameras:
            if camera.name not in images or images[camera.name] is None:
                raise CalibrationError(f"image is missing for camera '{camera.name}'")
            prepared[camera.name] = self.undistorter.apply(images[camera.name], camera.intrinsic)
        return prepared

    def calibrate(
        self,
        images: dict[str, np.ndarray],
        manual_linker: ManualLinker | None = None,
    ) -> tuple[CalibrationResult, dict[str, np.ndarray]]:
        prepared = self.prepare_images(images)
        result = CalibrationResult(self.config.output.size)

        for camera in self.config.cameras:
            detected = detect_grid_homography(prepared[camera.name], self.config)
            if detected is not None:
                homography, error, _ = detected
                result.cameras[camera.name] = CameraCalibration(
                    homography=homography, method="grid", error_px=error
                )

        if not result.cameras:
            raise CalibrationError(
                "No checkerboard grid was detected. At least one camera must see the configured "
                "complete inner-corner pattern to establish the BEV coordinate system."
            )

        if self.config.feature.enabled:
            self._connect_by_features(prepared, result)
        if manual_linker and len(result.cameras) < len(self.config.cameras):
            self._connect_manually(prepared, result, manual_linker)

        missing = [name for name in self.config.camera_names if name not in result.cameras]
        if missing:
            raise CalibrationError(
                "Automatic calibration could not connect: "
                + ", ".join(missing)
                + ". Re-run with --manual and click at least four shared ground points."
            )
        return result, prepared

    def _connect_by_features(
        self, images: dict[str, np.ndarray], result: CalibrationResult
    ) -> None:
        unresolved = set(self.config.camera_names) - set(result.cameras)
        while unresolved:
            candidates: list[tuple[float, str, str, np.ndarray, int]] = []
            for source_name in unresolved:
                for reference_name in result.cameras:
                    matched = match_homography(
                        images[source_name], images[reference_name], self.config
                    )
                    if matched is None:
                        continue
                    relative, inliers, ratio = matched
                    candidates.append(
                        (inliers * ratio, source_name, reference_name, relative, inliers)
                    )
            if not candidates:
                break
            _, source_name, reference_name, relative, inliers = max(
                candidates, key=lambda item: item[0]
            )
            homography = result.cameras[reference_name].homography @ relative
            homography /= homography[2, 2]
            result.cameras[source_name] = CameraCalibration(
                homography=homography,
                method=f"feature:{reference_name}",
                inliers=inliers,
            )
            unresolved.remove(source_name)

    def _connect_manually(
        self,
        images: dict[str, np.ndarray],
        result: CalibrationResult,
        manual_linker: ManualLinker,
    ) -> None:
        pairs = list(self.config.manual_pairs)
        attempted: set[tuple[str, str]] = set()
        while len(result.cameras) < len(self.config.cameras):
            selected: tuple[str, str] | None = None
            for first, second in pairs:
                if (first, second) in attempted:
                    continue
                first_ready = first in result.cameras
                second_ready = second in result.cameras
                if first_ready != second_ready:
                    selected = (second, first) if first_ready else (first, second)
                    break
            if selected is None:
                unresolved = [name for name in self.config.camera_names if name not in result.cameras]
                if not unresolved:
                    return
                selected = unresolved[0], next(iter(result.cameras))
            source_name, reference_name = selected
            attempted.add((source_name, reference_name))
            points = manual_linker(
                images[source_name], images[reference_name], source_name, reference_name
            )
            if points is None:
                break
            source_points, reference_points = points
            relative, mask = cv2.findHomography(source_points, reference_points, cv2.RANSAC, 3.0)
            if relative is None or mask is None or int(mask.sum()) < 4:
                continue
            homography = result.cameras[reference_name].homography @ relative
            homography /= homography[2, 2]
            result.cameras[source_name] = CameraCalibration(
                homography=homography,
                method=f"manual:{reference_name}",
                inliers=int(mask.sum()),
            )


def refine_camera(
    result: CalibrationResult,
    source_name: str,
    reference_name: str,
    source_points: np.ndarray,
    reference_points: np.ndarray,
) -> None:
    if source_name not in result.cameras or reference_name not in result.cameras:
        raise CalibrationError("both cameras must already exist in the calibration")
    relative, mask = cv2.findHomography(source_points, reference_points, cv2.RANSAC, 3.0)
    if relative is None or mask is None or int(mask.sum()) < 4:
        raise CalibrationError("manual refinement needs at least four consistent point pairs")
    homography = result.cameras[reference_name].homography @ relative
    homography /= homography[2, 2]
    result.cameras[source_name] = CameraCalibration(
        homography=homography,
        method=f"refined:{reference_name}",
        inliers=int(mask.sum()),
    )


def save_calibration(result: CalibrationResult, path: str | Path) -> None:
    destination = Path(path).expanduser()
    destination.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "version": 1,
        "created_at": result.created_at,
        "output_size": list(result.output_size),
        "cameras": {
            name: {
                "homography": calibration.homography.tolist(),
                "method": calibration.method,
                **(
                    {"reprojection_error_px": float(calibration.error_px)}
                    if calibration.error_px is not None
                    else {}
                ),
                **({"inliers": calibration.inliers} if calibration.inliers is not None else {}),
            }
            for name, calibration in result.cameras.items()
        },
    }
    with destination.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(payload, stream, allow_unicode=True, sort_keys=False)


def load_calibration(path: str | Path) -> CalibrationResult:
    source = Path(path).expanduser()
    with source.open("r", encoding="utf-8") as stream:
        payload = yaml.safe_load(stream)
    if payload.get("version") != 1:
        raise CalibrationError(f"unsupported calibration version in {source}")
    result = CalibrationResult(
        output_size=tuple(int(value) for value in payload["output_size"]),
        created_at=str(payload.get("created_at", "unknown")),
    )
    for name, item in payload.get("cameras", {}).items():
        matrix = np.asarray(item["homography"], dtype=np.float64)
        if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
            raise CalibrationError(f"invalid homography for camera '{name}'")
        result.cameras[name] = CameraCalibration(
            homography=matrix,
            method=str(item.get("method", "unknown")),
            error_px=(
                float(item["reprojection_error_px"])
                if "reprojection_error_px" in item
                else None
            ),
            inliers=int(item["inliers"]) if "inliers" in item else None,
        )
    return result
