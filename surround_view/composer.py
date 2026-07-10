from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .calibration import CalibrationError, CalibrationResult
from .config import AppConfig
from .intrinsics import Undistorter, build_undistorter


@dataclass(frozen=True)
class WarpPlan:
    map1: np.ndarray
    map2: np.ndarray
    weight: np.ndarray

    @property
    def memory_bytes(self) -> int:
        return self.map1.nbytes + self.map2.nbytes + self.weight.nbytes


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
        self._plans: dict[tuple[str, int, int, bool], WarpPlan] = {}
        self._blend_weights: dict[tuple[int, ...], tuple[np.ndarray, ...]] = {}
        if config.runtime.opencv_threads > 0:
            cv2.setNumThreads(config.runtime.opencv_threads)

    @property
    def cache_memory_bytes(self) -> int:
        plan_bytes = sum(plan.memory_bytes for plan in self._plans.values())
        blend_bytes = sum(weight.nbytes for group in self._blend_weights.values() for weight in group)
        return plan_bytes + blend_bytes

    def compose(self, images: dict[str, np.ndarray], already_undistorted: bool = False) -> np.ndarray:
        width, height = self.config.output.size
        warped_images: list[np.ndarray] = []
        plans: list[WarpPlan] = []
        for camera in self.config.cameras:
            image = images.get(camera.name)
            if image is None:
                raise CalibrationError(f"image is missing for camera '{camera.name}'")
            plan = self._get_plan(
                camera.name,
                image.shape[:2],
                camera.intrinsic,
                already_undistorted,
            )
            warped = cv2.remap(
                image,
                plan.map1,
                plan.map2,
                interpolation=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT,
            )
            warped_images.append(warped)
            plans.append(plan)

        gains = self._exposure_gains(warped_images, plans)
        blend_weights = self._normalized_blend_weights(plans)
        accumulator = np.zeros((height, width, 3), dtype=np.float32)
        weighted = np.empty((height, width, 3), dtype=np.float32)
        for warped, blend_weight, gain in zip(warped_images, blend_weights, gains):
            cv2.multiply(
                warped,
                blend_weight,
                weighted,
                scale=float(gain) / 255.0,
                dtype=cv2.CV_32F,
            )
            cv2.add(accumulator, weighted, accumulator)
        result = cv2.convertScaleAbs(accumulator)
        if len(self.config.output.car_mask) >= 3:
            polygon = np.asarray(self.config.output.car_mask, dtype=np.int32)
            cv2.fillPoly(result, [polygon], self.config.output.car_mask_color, cv2.LINE_AA)
        return result

    def _get_plan(
        self,
        camera_name: str,
        image_shape: tuple[int, int],
        intrinsic_key: str | int | None,
        already_undistorted: bool,
    ) -> WarpPlan:
        input_height, input_width = image_shape
        key = camera_name, input_width, input_height, already_undistorted
        if key in self._plans:
            return self._plans[key]
        stale = [
            existing
            for existing in self._plans
            if existing[0] == camera_name and existing[3] == already_undistorted
        ]
        if stale:
            for existing in stale:
                del self._plans[existing]
            self._blend_weights.clear()
        output_width, output_height = self.config.output.size
        grid_y, grid_x = np.indices((output_height, output_width), dtype=np.float64)
        inverse = np.linalg.inv(self.calibration.cameras[camera_name].homography)
        denominator = inverse[2, 0] * grid_x + inverse[2, 1] * grid_y + inverse[2, 2]
        safe = np.abs(denominator) > 1e-9
        undistorted_x = np.full_like(grid_x, -1.0)
        undistorted_y = np.full_like(grid_y, -1.0)
        undistorted_x[safe] = (
            inverse[0, 0] * grid_x[safe]
            + inverse[0, 1] * grid_y[safe]
            + inverse[0, 2]
        ) / denominator[safe]
        undistorted_y[safe] = (
            inverse[1, 0] * grid_x[safe]
            + inverse[1, 1] * grid_y[safe]
            + inverse[1, 2]
        ) / denominator[safe]

        if intrinsic_key is not None and not already_undistorted:
            model = self.undistorter.model(intrinsic_key, input_width, input_height)
            inverse_new = np.linalg.inv(model.new_camera_matrix)
            normalized_x = (
                inverse_new[0, 0] * undistorted_x
                + inverse_new[0, 1] * undistorted_y
                + inverse_new[0, 2]
            )
            normalized_y = (
                inverse_new[1, 0] * undistorted_x
                + inverse_new[1, 1] * undistorted_y
                + inverse_new[1, 2]
            )
            normalized_w = (
                inverse_new[2, 0] * undistorted_x
                + inverse_new[2, 1] * undistorted_y
                + inverse_new[2, 2]
            )
            normalized_x /= normalized_w
            normalized_y /= normalized_w
            coefficients = np.zeros(8, dtype=np.float64)
            coefficients[: min(8, model.distortion.size)] = model.distortion.ravel()[:8]
            k1, k2, p1, p2, k3, k4, k5, k6 = coefficients
            radius2 = normalized_x * normalized_x + normalized_y * normalized_y
            numerator = 1.0 + k1 * radius2 + k2 * radius2**2 + k3 * radius2**3
            denominator_radial = 1.0 + k4 * radius2 + k5 * radius2**2 + k6 * radius2**3
            radial = numerator / denominator_radial
            distorted_x = (
                normalized_x * radial
                + 2.0 * p1 * normalized_x * normalized_y
                + p2 * (radius2 + 2.0 * normalized_x * normalized_x)
            )
            distorted_y = (
                normalized_y * radial
                + p1 * (radius2 + 2.0 * normalized_y * normalized_y)
                + 2.0 * p2 * normalized_x * normalized_y
            )
            matrix = model.camera_matrix
            map_x = matrix[0, 0] * distorted_x + matrix[0, 1] * distorted_y + matrix[0, 2]
            map_y = matrix[1, 1] * distorted_y + matrix[1, 2]
        else:
            map_x, map_y = undistorted_x, undistorted_y

        valid = (
            safe
            & np.isfinite(map_x)
            & np.isfinite(map_y)
            & (map_x >= 0.0)
            & (map_y >= 0.0)
            & (map_x < input_width - 1)
            & (map_y < input_height - 1)
        )
        map_x = np.where(valid, map_x, -1.0).astype(np.float32)
        map_y = np.where(valid, map_y, -1.0).astype(np.float32)
        map1, map2 = cv2.convertMaps(map_x, map_y, cv2.CV_16SC2)
        mask = valid.astype(np.uint8) * 255
        padded = cv2.copyMakeBorder(mask, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
        distance = cv2.distanceTransform(padded, cv2.DIST_L2, 3)[1:-1, 1:-1]
        weight_float = np.minimum(distance / float(self.config.output.feather_px), 1.0)
        weight_float[~valid] = 0.0
        weight = np.rint(weight_float * 255.0).astype(np.uint8)
        plan = WarpPlan(map1=map1, map2=map2, weight=weight)
        self._plans[key] = plan
        return plan

    def _normalized_blend_weights(self, plans: list[WarpPlan]) -> tuple[np.ndarray, ...]:
        key = tuple(id(plan) for plan in plans)
        if key in self._blend_weights:
            return self._blend_weights[key]
        total = np.zeros(plans[0].weight.shape, dtype=np.float32)
        for plan in plans:
            cv2.accumulate(plan.weight, total)
        valid = total > 0
        weights = []
        for plan in plans:
            alpha = np.zeros_like(plan.weight)
            alpha[valid] = np.rint(
                plan.weight[valid].astype(np.float32) * 255.0 / total[valid]
            ).astype(np.uint8)
            weights.append(cv2.merge((alpha, alpha, alpha)))
        result = tuple(weights)
        self._blend_weights[key] = result
        return result

    def _exposure_gains(
        self, images: list[np.ndarray], plans: list[WarpPlan]
    ) -> list[float]:
        if not self.config.output.exposure_compensation:
            return [1.0] * len(images)
        means = []
        for image, plan in zip(images, plans):
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            means.append(float(cv2.mean(gray, mask=plan.weight)[0]) if cv2.countNonZero(plan.weight) else 0.0)
        usable = [value for value in means if value > 1.0]
        target = float(np.median(usable)) if usable else 1.0
        return [float(np.clip(target / value, 0.72, 1.28)) if value > 1.0 else 1.0 for value in means]
