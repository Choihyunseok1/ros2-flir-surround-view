from pathlib import Path

import numpy as np

from surround_view.config import load_config
from surround_view.intrinsics import Undistorter, load_intrinsics


ROOT = Path(__file__).parents[1]


def test_parses_supplied_flir_intrinsics_and_reuses_one_entry():
    calibrations = load_intrinsics(ROOT / "flir_intrinsic_calibration.txt")
    assert calibrations["0"].serial == "25415248"
    assert calibrations["25415255"].camera_matrix.shape == (3, 3)
    assert calibrations["2"].distortion.shape == (5,)

    config = load_config(ROOT / "config" / "vehicle.yaml")
    assert len(config.cameras) == 7
    assert {camera.intrinsic for camera in config.cameras} == {0}


def test_undistorter_scales_intrinsics_for_smaller_input():
    calibrations = load_intrinsics(ROOT / "flir_intrinsic_calibration.txt")
    image = np.full((240, 384, 3), 127, dtype=np.uint8)
    output = Undistorter(calibrations).apply(image, 0)
    assert output.shape == image.shape
    assert output.dtype == np.uint8
