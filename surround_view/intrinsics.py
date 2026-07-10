from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re

import cv2
import numpy as np


@dataclass(frozen=True)
class IntrinsicCalibration:
    index: int
    serial: str
    camera_matrix: np.ndarray
    distortion: np.ndarray
    image_size: tuple[int, int]


@dataclass(frozen=True)
class ScaledIntrinsic:
    camera_matrix: np.ndarray
    distortion: np.ndarray
    new_camera_matrix: np.ndarray


def load_intrinsics(path: str | Path) -> dict[str, IntrinsicCalibration]:
    text = Path(path).read_text(encoding="utf-8")
    resolution = re.search(r"Resolution:\s*(\d+)\s*x\s*(\d+)", text)
    if not resolution:
        raise ValueError(f"Resolution not found in intrinsic file: {path}")
    image_size = int(resolution.group(1)), int(resolution.group(2))

    header = re.compile(r"\[Camera\s+(\d+)\]\s*\nSerial:\s*([^\s]+)\s*\nK:\s*\n", re.M)
    matches = list(header.finditer(text))
    result: dict[str, IntrinsicCalibration] = {}
    for position, match in enumerate(matches):
        end = matches[position + 1].start() if position + 1 < len(matches) else len(text)
        block = text[match.end() : end]
        rows = re.findall(r"^\[([^\]]+)\]$", block, re.M)
        if len(rows) < 3:
            raise ValueError(f"K matrix is incomplete for Camera {match.group(1)}")
        matrix = np.array(
            [[float(value.strip()) for value in row.split(",")] for row in rows[:3]],
            dtype=np.float64,
        )
        distortion_match = re.search(r"D:\s*\[([^\]]+)\]", block)
        if not distortion_match:
            raise ValueError(f"D vector is missing for Camera {match.group(1)}")
        distortion = np.array(
            [float(value.strip()) for value in distortion_match.group(1).split(",")],
            dtype=np.float64,
        )
        index = int(match.group(1))
        serial = match.group(2)
        item = IntrinsicCalibration(index, serial, matrix, distortion, image_size)
        result[str(index)] = item
        result[serial] = item
    if not result:
        raise ValueError(f"No camera calibration found in: {path}")
    return result


class Undistorter:
    def __init__(self, calibrations: dict[str, IntrinsicCalibration]):
        self.calibrations = calibrations
        self._maps: dict[tuple[str, int, int], tuple[np.ndarray, np.ndarray]] = {}
        self._models: dict[tuple[str, int, int], ScaledIntrinsic] = {}

    def model(self, key: str | int, width: int, height: int) -> ScaledIntrinsic:
        calibration = self.calibrations.get(str(key))
        if calibration is None:
            raise KeyError(f"intrinsic calibration '{key}' was not found")
        cache_key = str(key), width, height
        if cache_key not in self._models:
            scale_x = width / calibration.image_size[0]
            scale_y = height / calibration.image_size[1]
            matrix = calibration.camera_matrix.copy()
            matrix[0, :] *= scale_x
            matrix[1, :] *= scale_y
            new_matrix, _ = cv2.getOptimalNewCameraMatrix(
                matrix, calibration.distortion, (width, height), 0.0, (width, height)
            )
            self._models[cache_key] = ScaledIntrinsic(
                camera_matrix=matrix,
                distortion=calibration.distortion,
                new_camera_matrix=new_matrix,
            )
        return self._models[cache_key]

    def apply(self, image: np.ndarray, key: str | int | None) -> np.ndarray:
        if key is None:
            return image
        height, width = image.shape[:2]
        cache_key = str(key), width, height
        if cache_key not in self._maps:
            model = self.model(key, width, height)
            self._maps[cache_key] = cv2.initUndistortRectifyMap(
                model.camera_matrix,
                model.distortion,
                None,
                model.new_camera_matrix,
                (width, height),
                cv2.CV_32FC1,
            )
        return cv2.remap(image, *self._maps[cache_key], interpolation=cv2.INTER_LINEAR)


def build_undistorter(intrinsic_file: Path | None) -> Undistorter:
    return Undistorter(load_intrinsics(intrinsic_file) if intrinsic_file else {})
