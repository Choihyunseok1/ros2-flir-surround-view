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


@dataclass(frozen=True)
class ImageQuality:
    brightness: float
    contrast: float
    sharpness: float

    @classmethod
    def measure(cls, image: np.ndarray) -> "ImageQuality":
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        return cls(
            brightness=float(gray.mean()),
            contrast=float(gray.std()),
            sharpness=float(cv2.Laplacian(gray, cv2.CV_64F).var()),
        )

    def grid_failure_reason(self, pattern: tuple[int, int]) -> str:
        if self.brightness < 30:
            return f"너무 어두움(평균 {self.brightness:.0f}/255): 노출/조명을 올리세요"
        if self.brightness > 230:
            return f"과노출(평균 {self.brightness:.0f}/255): 노출을 낮추세요"
        if self.contrast < 18:
            return f"대비 부족(표준편차 {self.contrast:.0f}): 흑백 격자와 조명을 확인하세요"
        if self.sharpness < 35:
            return f"초점/흔들림 의심(sharpness {self.sharpness:.0f}): 초점과 셔터를 확인하세요"
        return (
            f"{pattern[0]}x{pattern[1]} 내부점 전체가 안 보이거나 설정과 실제 격자 크기가 다름"
        )


@dataclass(frozen=True)
class FeatureSet:
    keypoints: tuple[cv2.KeyPoint, ...]
    descriptors: np.ndarray | None


def target_grid_points(
    config: AppConfig, flip_x: bool = False, flip_y: bool = False
) -> np.ndarray:
    columns, rows = config.grid.inner_corners
    step = config.grid.square_size_m * config.grid.pixels_per_meter
    origin_x, origin_y = config.grid.origin_px
    return np.array(
        [
            [
                origin_x + (columns - 1 - column if flip_x else column) * step,
                origin_y + (rows - 1 - row if flip_y else row) * step,
            ]
            for row in range(rows)
            for column in range(columns)
        ],
        dtype=np.float32,
    )


def detect_orientation_flips(
    image: np.ndarray, corners: np.ndarray, config: AppConfig
) -> tuple[bool, bool] | None:
    if config.grid.orientation_marker in {"", "none", "off"}:
        return None
    if config.grid.orientation_marker != "red":
        return None
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    lower_red = cv2.inRange(hsv, (0, 100, 70), (12, 255, 255))
    upper_red = cv2.inRange(hsv, (168, 100, 70), (180, 255, 255))
    mask = cv2.bitwise_or(lower_red, upper_red)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    columns, rows = config.grid.inner_corners
    grid = corners.reshape(rows, columns, 2)
    endpoints = np.float32(
        [grid[0, 0], grid[0, -1], grid[-1, 0], grid[-1, -1]]
    )
    horizontal_spacing = np.linalg.norm(grid[:, 1:] - grid[:, :-1], axis=2).mean()
    vertical_spacing = np.linalg.norm(grid[1:] - grid[:-1], axis=2).mean()
    maximum_distance = max(horizontal_spacing, vertical_spacing) * 2.8
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < max(20.0, image.shape[0] * image.shape[1] * 0.00004):
            continue
        moments = cv2.moments(contour)
        if moments["m00"] == 0:
            continue
        center = np.float32(
            [moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]]
        )
        distances = np.linalg.norm(endpoints - center, axis=1)
        endpoint = int(np.argmin(distances))
        candidates.append((float(distances[endpoint]), -area, endpoint))
    if not candidates:
        return None
    distance, _negative_area, endpoint = min(candidates)
    if distance > maximum_distance:
        return None
    # endpoint order: top-left, top-right, bottom-left, bottom-right in detector indexing.
    return endpoint in (1, 3), endpoint in (2, 3)


def detect_grid_homography(
    image: np.ndarray, config: AppConfig
) -> tuple[np.ndarray, float, np.ndarray, bool] | None:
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
    flips = detect_orientation_flips(image, source, config)
    target = target_grid_points(config, *(flips or (False, False)))
    homography, mask = cv2.findHomography(source, target, cv2.RANSAC, 2.0)
    if homography is None or mask is None or int(mask.sum()) < 4:
        return None
    projected = cv2.perspectiveTransform(source.reshape(-1, 1, 2), homography).reshape(-1, 2)
    inliers = mask.ravel().astype(bool)
    error = float(np.mean(np.linalg.norm(projected[inliers] - target[inliers], axis=1)))
    return homography, error, source, flips is not None


def extract_features(image: np.ndarray, config: AppConfig) -> FeatureSet:
    detector = cv2.SIFT_create(nfeatures=config.feature.max_features)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    keypoints, descriptors = detector.detectAndCompute(gray, None)
    return FeatureSet(tuple(keypoints), descriptors)


def match_feature_sets(
    source: FeatureSet, reference: FeatureSet, config: AppConfig
) -> tuple[np.ndarray, int, float] | None:
    feature = config.feature
    if source.descriptors is None or reference.descriptors is None:
        return None

    matcher = cv2.BFMatcher(cv2.NORM_L2)
    forward = matcher.knnMatch(source.descriptors, reference.descriptors, k=2)
    reverse = matcher.knnMatch(reference.descriptors, source.descriptors, k=2)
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
    points_source = np.float32([source.keypoints[item.queryIdx].pt for item in good])
    points_reference = np.float32([reference.keypoints[item.trainIdx].pt for item in good])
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


def match_homography(
    source: np.ndarray, reference: np.ndarray, config: AppConfig
) -> tuple[np.ndarray, int, float] | None:
    return match_feature_sets(
        extract_features(source, config), extract_features(reference, config), config
    )


ManualLinker = Callable[[np.ndarray, np.ndarray, str, str], tuple[np.ndarray, np.ndarray] | None]


class AutoCalibrator:
    def __init__(self, config: AppConfig, undistorter: Undistorter | None = None):
        self.config = config
        self.undistorter = undistorter or build_undistorter(config.intrinsic_file)
        self.messages: list[str] = []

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
        self.messages = []
        grid_detections: dict[str, tuple[np.ndarray, float, bool]] = {}

        for camera in self.config.cameras:
            image = prepared[camera.name]
            quality = ImageQuality.measure(image)
            detected = detect_grid_homography(image, self.config)
            if detected is not None:
                homography, error, _, marker_found = detected
                grid_detections[camera.name] = homography, error, marker_found
            else:
                self.messages.append(
                    f"[대기] {camera.name}: 격자 미검출 - "
                    + quality.grid_failure_reason(self.config.grid.inner_corners)
                )

        any_marker = any(item[2] for item in grid_detections.values())
        for name, (homography, error, marker_found) in grid_detections.items():
            if any_marker and not marker_found:
                self.messages.append(
                    f"[대기] {name}: 격자는 검출했지만 빨간 방향 마커가 안 보여 "
                    "방향이 확정된 이웃 카메라와 특징점으로 연결 시도"
                )
                continue
            result.cameras[name] = CameraCalibration(
                homography=homography, method="grid", error_px=error
            )
            self.messages.append(
                f"[OK] {name}: 격자 자동 검출, 재투영 오차 {error:.2f}px, "
                + (
                    "빨간 방향 마커 확인"
                    if marker_found
                    else "모든 카메라에서 방향 마커 미검출(대칭 뒤집힘을 preview에서 확인)"
                )
            )

        if not result.cameras:
            raise CalibrationError(
                "BEV 기준을 만들 카메라가 없습니다. 적어도 한 대에서 설정된 체커보드 내부점 "
                "전체가 보여야 합니다.\n"
                + "\n".join(self.messages)
                + "\n조치: 격자를 크게/밝게 촬영하거나 inner_corners 설정을 실제 격자와 맞추세요."
            )

        if self.config.feature.enabled:
            self._connect_by_features(prepared, result)
        if manual_linker and len(result.cameras) < len(self.config.cameras):
            self._connect_manually(prepared, result, manual_linker)

        missing = [name for name in self.config.camera_names if name not in result.cameras]
        if missing:
            raise CalibrationError(
                "자동 연결 실패: "
                + ", ".join(missing)
                + "\n원인: 전체 격자가 보이지 않고, 보정된 이웃 영상과 신뢰할 특징점도 부족합니다."
                + "\n조치: 이웃 영상의 겹침/초점/노출을 확인한 뒤 --manual로 같은 바닥점 4개 이상을 지정하세요."
                + "\n" + "\n".join(self.messages)
            )
        return result, prepared

    def _connect_by_features(
        self, images: dict[str, np.ndarray], result: CalibrationResult
    ) -> None:
        unresolved = set(self.config.camera_names) - set(result.cameras)
        if not unresolved:
            return
        neighbor_edges = {
            frozenset(pair) for pair in self.config.manual_pairs
        }
        feature_sets = {
            name: extract_features(image, self.config) for name, image in images.items()
        }
        while unresolved:
            candidates: list[tuple[float, str, str, np.ndarray, int]] = []
            for source_name in unresolved:
                for reference_name in result.cameras:
                    matched = match_feature_sets(
                        feature_sets[source_name], feature_sets[reference_name], self.config
                    )
                    if matched is None:
                        continue
                    relative, inliers, ratio = matched
                    layout_bonus = (
                        1.25
                        if frozenset((source_name, reference_name)) in neighbor_edges
                        else 1.0
                    )
                    candidates.append(
                        (
                            inliers * ratio * layout_bonus,
                            source_name,
                            reference_name,
                            relative,
                            inliers,
                        )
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
            self.messages.append(
                f"[OK] {source_name}: {reference_name}와 특징점 {inliers}개로 자동 연결"
            )
            unresolved.remove(source_name)

    def _connect_manually(
        self,
        images: dict[str, np.ndarray],
        result: CalibrationResult,
        manual_linker: ManualLinker,
    ) -> None:
        pairs = list(self.config.manual_pairs)
        attempted: set[frozenset[str]] = set()
        while len(result.cameras) < len(self.config.cameras):
            selected: tuple[str, str] | None = None
            for first, second in pairs:
                if frozenset((first, second)) in attempted:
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
                candidates = [
                    (source, reference)
                    for source in unresolved
                    for reference in result.cameras
                    if frozenset((source, reference)) not in attempted
                ]
                if not candidates:
                    return
                selected = candidates[0]
            source_name, reference_name = selected
            attempted.add(frozenset((source_name, reference_name)))
            points = manual_linker(
                images[source_name], images[reference_name], source_name, reference_name
            )
            if points is None:
                self.messages.append(
                    f"[취소] {source_name} ↔ {reference_name}: 수동 calibration 중단"
                )
                break
            source_points, reference_points = points
            if len(source_points) == 0 or len(reference_points) == 0:
                self.messages.append(
                    f"[건너뜀] {source_name} ↔ {reference_name}: 사용자가 대응점 없음(N)으로 지정"
                )
                continue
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
