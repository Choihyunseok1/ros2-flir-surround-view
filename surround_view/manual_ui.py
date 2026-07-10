from __future__ import annotations

import cv2
import numpy as np


def collect_correspondences(
    source: np.ndarray,
    reference: np.ndarray,
    source_name: str,
    reference_name: str,
    minimum: int = 4,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Collect numbered source/reference pairs in a single lightweight OpenCV window."""
    max_height = 680
    max_width_each = 900
    scale_source = min(1.0, max_height / source.shape[0], max_width_each / source.shape[1])
    scale_reference = min(
        1.0, max_height / reference.shape[0], max_width_each / reference.shape[1]
    )
    left = cv2.resize(source, None, fx=scale_source, fy=scale_source)
    right = cv2.resize(reference, None, fx=scale_reference, fy=scale_reference)
    canvas_height = max(left.shape[0], right.shape[0])
    left_width = left.shape[1]
    base = np.zeros((canvas_height + 70, left_width + right.shape[1], 3), np.uint8)
    base[: left.shape[0], :left_width] = left
    base[: right.shape[0], left_width:] = right

    source_points: list[tuple[float, float]] = []
    reference_points: list[tuple[float, float]] = []
    partial_source: tuple[float, float] | None = None
    window = f"manual: {source_name} -> {reference_name}"

    def mouse(event: int, x: int, y: int, _flags: int, _param: object) -> None:
        nonlocal partial_source
        if event != cv2.EVENT_LBUTTONDOWN or y >= canvas_height:
            return
        if partial_source is None and x < left_width and y < left.shape[0]:
            partial_source = (x / scale_source, y / scale_source)
        elif partial_source is not None and x >= left_width and y < right.shape[0]:
            source_points.append(partial_source)
            reference_points.append(((x - left_width) / scale_reference, y / scale_reference))
            partial_source = None

    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, mouse)
    try:
        while True:
            frame = base.copy()
            cv2.putText(
                frame,
                f"{source_name}: click first",
                (12, canvas_height + 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (230, 230, 230),
                2,
            )
            cv2.putText(
                frame,
                f"{reference_name}: same point | Enter=apply, U=undo, Esc=cancel",
                (left_width + 12, canvas_height + 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (230, 230, 230),
                2,
            )
            for index, (point_source, point_reference) in enumerate(
                zip(source_points, reference_points), start=1
            ):
                source_display = (
                    int(point_source[0] * scale_source),
                    int(point_source[1] * scale_source),
                )
                reference_display = (
                    left_width + int(point_reference[0] * scale_reference),
                    int(point_reference[1] * scale_reference),
                )
                for point in (source_display, reference_display):
                    cv2.circle(frame, point, 6, (0, 220, 255), -1, cv2.LINE_AA)
                    cv2.putText(
                        frame,
                        str(index),
                        (point[0] + 8, point[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 220, 255),
                        2,
                    )
            if partial_source is not None:
                point = (
                    int(partial_source[0] * scale_source),
                    int(partial_source[1] * scale_source),
                )
                cv2.circle(frame, point, 6, (80, 255, 80), -1, cv2.LINE_AA)
                cv2.putText(
                    frame,
                    str(len(source_points) + 1),
                    (point[0] + 8, point[1] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (80, 255, 80),
                    2,
                )
            cv2.imshow(window, frame)
            key = cv2.waitKey(30) & 0xFF
            if key in (10, 13) and len(source_points) >= minimum:
                return np.float32(source_points), np.float32(reference_points)
            if key in (ord("u"), ord("U")):
                if partial_source is not None:
                    partial_source = None
                elif source_points:
                    source_points.pop()
                    reference_points.pop()
            if key == 27:
                return None
    finally:
        cv2.destroyWindow(window)
