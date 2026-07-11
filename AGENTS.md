# Repository operating guide for AI agents

This repository is already a complete planar parking surround-view MVP. Prefer operating and configuring it over writing replacement code on the vehicle.

## Fixed product decisions

- Camera count is dynamic from `cameras:`; the vehicle default and validation sample use 7 cameras.
- All vehicle cameras intentionally reuse intrinsic entry `0` from `flir_intrinsic_calibration.txt` because the user identified them as the same FLIR model.
- This is a classroom parking visualization. Do not expand it into 3D reconstruction, vehicle control, or autonomous parking.
- Calibration order is full checkerboard detection, cached SIFT/RANSAC overlap linking, then minimal numbered manual pairs only for unresolved cameras.
- `orientation_marker: red` disambiguates symmetric checkerboard orientation. Keep the red-marker detector and warn clearly when it is absent.
- Runtime uses saved planar homographies, one-pass cached undistortion/BEV remaps, normalized feather weights, exposure compensation, and a center vehicle mask.

## Vehicle workflow — do this before editing code

```bash
./scripts/install_vehicle.sh            # first installation only
./scripts/run_ui.sh                     # normal user entry point
./scripts/vehicle_smoke_test.sh          # code/package validation
```

In the UI the normal flow is exactly:

1. Enter camera count, grid size, square size, BEV scale, and output size.
2. Drag cameras around the top-view car and adjust approximate yaw with the wheel/slider.
3. Click `캘리브레이션 시작`; the default UI saves, captures synchronized ROS frames, calibrates, and shows the BEV automatically.

The default `surround-ui` is intentionally simple. `surround-advanced-ui` is only for diagnostics/manual fallback. Read the displayed cause and action before changing code.

## Important files

- `config/vehicle.yaml`: commented 7-camera default; runtime values have safe defaults.
- `surround_view/simple_ui.py`: default one-screen layout/numeric/one-click calibration UI.
- `surround_view/ui.py`: advanced diagnostics/manual/runtime UI.
- `surround_view/bev_tuner.py`: direct BEV layer/corner homography editor; prefer this for local seam correction.
- `surround_view/capture.py`: timestamp-checked ROS snapshot capture.
- `surround_view/calibration.py`: grid, cached feature fallback, quality explanations.
- `surround_view/composer.py`: optimized one-remap-per-camera runtime.
- `surround_view/doctor.py`: actionable readiness diagnostics.
- `docs/FAILURE_GUIDE_KO.md`: operator troubleshooting.
- `docs/guidebook/ROS2_FLIR_Surround_View_실차_가이드북.pdf`: detailed 28-page field guide; rebuild with `scripts/build_guidebook.sh` after guide source or committed assets change.
- `sample_data/`: committed 7-camera end-to-end reference.

## Required checks after code changes

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q
colcon build --symlink-install --packages-select surround_view
colcon test --packages-select surround_view
source install/setup.bash
ros2 run surround_view surround-offline --config sample_data/sample.yaml --output /tmp/surround-check.jpg
```

Do not commit `build/`, `install/`, `log/`, personal config under `~/.config`, or vehicle captures under `~/surround_capture`.
