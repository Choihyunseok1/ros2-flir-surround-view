from __future__ import annotations

import cv2
import numpy as np

from .calibration import CalibrationError, CalibrationResult
from .config import AppConfig
from .intrinsics import Undistorter, build_undistorter


class SurroundComposer:
    def __init__(
        self,
        config: AppConfig,
        calibration: CalibrationResult,
        undistorter: Undistorter | None = None,
    ):
        if tuple(calibration.output_size) != tuple(config.output.size):
            raise CalibrationError(
                "calibration output size differs from config; recalibrate or restore the old size"
            )
        missing = set(config.camera_names) - set(calibration.cameras)
        if missing:
            raise CalibrationError(f"calibration is missing cameras: {sorted(missing)}")
        self.config = config
        self.calibration = calibration
        self.undistorter = undistorter or build_undistorter(config.intrinsic_file)

    def compose(self, images: dict[str, np.ndarray], already_undistorted: bool = False) -> np.ndarray:
        width, height = self.config.output.size
        warped_images: list[np.ndarray] = []
        warped_masks: list[np.ndarray] = []
        for camera in self.config.cameras:
            image = images.get(camera.name)
            if image is None:
                raise CalibrationError(f"image is missing for camera '{camera.name}'")
            if not already_undistorted:
                image = self.undistorter.apply(image, camera.intrinsic)
            homography = self.calibration.cameras[camera.name].homography
            warped = cv2.warpPerspective(
                image,
                homography,
                (width, height),
                flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT,
            )
            source_mask = np.full(image.shape[:2], 255, dtype=np.uint8)
            mask = cv2.warpPerspective(
                source_mask,
                homography,
                (width, height),
                flags=cv2.INTER_NEAREST,
                borderMode=cv2.BORDER_CONSTANT,
            )
            warped_images.append(warped)
            warped_masks.append(mask)

        gains = self._exposure_gains(warped_images, warped_masks)
        accumulator = np.zeros((height, width, 3), dtype=np.float32)
        weight_sum = np.zeros((height, width), dtype=np.float32)
        feather = float(self.config.output.feather_px)
        for warped, mask, gain in zip(warped_images, warped_masks, gains):
            padded = cv2.copyMakeBorder(mask, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
            distance = cv2.distanceTransform(padded, cv2.DIST_L2, 3)[1:-1, 1:-1]
            weight = np.minimum(distance / feather, 1.0)
            weight[mask == 0] = 0.0
            accumulator += warped.astype(np.float32) * float(gain) * weight[..., None]
            weight_sum += weight

        result = np.zeros_like(accumulator, dtype=np.uint8)
        valid = weight_sum > 1e-5
        result[valid] = np.clip(
            accumulator[valid] / weight_sum[valid, None], 0, 255
        ).astype(np.uint8)
        if len(self.config.output.car_mask) >= 3:
            polygon = np.asarray(self.config.output.car_mask, dtype=np.int32)
            cv2.fillPoly(result, [polygon], self.config.output.car_mask_color, cv2.LINE_AA)
        return result

    def _exposure_gains(
        self, images: list[np.ndarray], masks: list[np.ndarray]
    ) -> list[float]:
        if not self.config.output.exposure_compensation:
            return [1.0] * len(images)
        means = []
        for image, mask in zip(images, masks):
            valid = mask > 0
            means.append(float(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)[valid].mean()) if valid.any() else 0.0)
        usable = [value for value in means if value > 1.0]
        target = float(np.median(usable)) if usable else 1.0
        return [float(np.clip(target / value, 0.72, 1.28)) if value > 1.0 else 1.0 for value in means]
