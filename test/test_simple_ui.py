from surround_view.simple_ui import (
    apply_simple_values,
    layout_neighbor_pairs,
    resize_camera_rows,
)


def test_resize_camera_rows_is_dynamic_and_reuses_common_intrinsic():
    rows = resize_camera_rows([], 7)
    assert len(rows) == 7
    assert {camera["intrinsic"] for camera in rows} == {0}
    assert len({camera["name"] for camera in rows}) == 7
    assert all(0.0 <= camera["layout"]["x"] <= 1.0 for camera in rows)


def test_layout_generates_ring_neighbor_pairs():
    rows = resize_camera_rows([], 4)
    pairs = layout_neighbor_pairs(rows)
    edges = {frozenset(pair) for pair in pairs}
    assert len(pairs) == 4
    assert frozenset(("cam_0", "cam_1")) in edges
    assert frozenset(("cam_0", "cam_3")) in edges


def test_simple_values_update_only_required_calibration_fields():
    raw = {
        "intrinsic_file": "flir_intrinsic_calibration.txt",
        "output": {
            "size": [1000, 800],
            "car_mask": [[400, 300], [600, 300], [600, 500], [400, 500]],
        },
        "calibration": {"grid": {"orientation_marker": "red"}},
    }
    rows = resize_camera_rows([], 3)
    updated = apply_simple_values(
        raw,
        rows,
        inner_corners=(9, 6),
        square_size_m=0.4,
        pixels_per_meter=160,
        output_size=(1200, 1000),
    )
    assert updated["output"]["size"] == [1200, 1000]
    assert updated["output"]["car_mask"][0] == [480, 375]
    assert updated["calibration"]["grid"]["origin_px"] == [344, 340]
    assert len(updated["calibration"]["manual_pairs"]) == 3
    assert {camera["intrinsic"] for camera in updated["cameras"]} == {0}


def test_simple_values_allow_synthetic_images_without_intrinsic_file():
    rows = resize_camera_rows([], 2)
    updated = apply_simple_values(
        {},
        rows,
        inner_corners=(9, 6),
        square_size_m=0.4,
        pixels_per_meter=160,
        output_size=(1024, 1024),
    )
    assert {camera["intrinsic"] for camera in updated["cameras"]} == {None}
