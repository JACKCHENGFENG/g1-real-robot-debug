"""Pure-numpy point cloud tests -- no ROS, no robot, no network."""

from __future__ import annotations

import numpy as np
import pytest

from g1_lidar import cloud

# A PointXYZRTLT-like layout: x, y, z, intensity, tag, line, timestamp.
XYZRTLT_FIELDS = [
    {"name": "x", "offset": 0, "datatype": 7},
    {"name": "y", "offset": 4, "datatype": 7},
    {"name": "z", "offset": 8, "datatype": 7},
    {"name": "intensity", "offset": 12, "datatype": 7},
    {"name": "tag", "offset": 16, "datatype": 2},
    {"name": "line", "offset": 17, "datatype": 2},
    {"name": "timestamp", "offset": 24, "datatype": 8},
]
XYZRTLT_STEP = 32


def _pack(points: np.ndarray, step: int = XYZRTLT_STEP) -> bytes:
    """Pack an (N, 4) x/y/z/intensity array into a PointXYZRTLT-like buffer."""
    dtype = cloud.dtype_from_fields(XYZRTLT_FIELDS, step)
    buffer = np.zeros(len(points), dtype=dtype)
    buffer["x"] = points[:, 0]
    buffer["y"] = points[:, 1]
    buffer["z"] = points[:, 2]
    buffer["intensity"] = points[:, 3]
    return buffer.tobytes()


# ---------------------------------------------------------------------------
# Field parsing
# ---------------------------------------------------------------------------


def test_field_dtype_maps_all_ros_types():
    assert cloud.field_dtype(1) == "i1"
    assert cloud.field_dtype(7) == "f4"
    assert cloud.field_dtype(8) == "f8"


def test_field_dtype_rejects_unknown():
    with pytest.raises(ValueError, match="unsupported"):
        cloud.field_dtype(99)


def test_dtype_from_fields_preserves_padding():
    dtype = cloud.dtype_from_fields(XYZRTLT_FIELDS, XYZRTLT_STEP)
    assert dtype.itemsize == XYZRTLT_STEP
    assert dtype.fields["timestamp"][1] == 24
    assert dtype.fields["line"][1] == 17


def test_dtype_from_fields_rejects_offset_beyond_step():
    with pytest.raises(ValueError, match="offset"):
        cloud.dtype_from_fields([{"name": "x", "offset": 40, "datatype": 7}], 32)


def test_decode_points_roundtrip_with_padding():
    raw = _pack(np.array([[1.0, 2.0, 3.0, 42.0], [4.0, 5.0, 6.0, 7.0]]))
    points = cloud.decode_points(raw, XYZRTLT_FIELDS, XYZRTLT_STEP, 2)
    xyz, intensity = cloud.xyz_intensity(points)
    assert xyz.shape == (2, 3)
    assert xyz[0].tolist() == [1.0, 2.0, 3.0]
    assert intensity.tolist() == [42.0, 7.0]


def test_decode_points_rejects_truncated_buffer():
    with pytest.raises(ValueError, match="truncated"):
        cloud.decode_points(b"\x00" * 10, XYZRTLT_FIELDS, XYZRTLT_STEP, 2)


def test_xyz_intensity_rejects_missing_axis():
    dtype = np.dtype({"names": ["x", "y"], "formats": ["f4", "f4"]})
    points = np.zeros(1, dtype=dtype)
    with pytest.raises(ValueError, match="missing required"):
        cloud.xyz_intensity(points)


def test_xyz_intensity_without_intensity_field_returns_none():
    fields = [
        {"name": "x", "offset": 0, "datatype": 7},
        {"name": "y", "offset": 4, "datatype": 7},
        {"name": "z", "offset": 8, "datatype": 7},
    ]
    raw = np.zeros(1, dtype=cloud.dtype_from_fields(fields, 12)).tobytes()
    points = cloud.decode_points(raw, fields, 12, 1)
    xyz, intensity = cloud.xyz_intensity(points)
    assert xyz.shape == (1, 3)
    assert intensity is None


# ---------------------------------------------------------------------------
# Self-mask and range
# ---------------------------------------------------------------------------


def test_self_filter_mask_drops_near_body_band_only():
    xyz = np.array(
        [
            [0.05, 0.0, 0.0],    # inside -> drop
            [0.0, 0.0, 0.10],    # inside -> drop
            [0.05, 0.0, 0.30],   # above z_half -> keep
            [0.40, 0.0, 0.0],    # beyond radius -> keep
        ]
    )
    keep = cloud.self_filter_mask(xyz, radius=0.30, z_half=0.24)
    assert keep.tolist() == [False, False, True, True]


def test_self_filter_mask_can_be_disabled():
    xyz = np.array([[0.0, 0.0, 0.0]])
    assert cloud.self_filter_mask(xyz, radius=0.0).tolist() == [True]
    assert cloud.self_filter_mask(xyz, z_half=0.0).tolist() == [True]


def test_range_mask_drops_nonfinite_and_out_of_range():
    xyz = np.array(
        [[1.0, 0.0, 0.0], [40.0, 0.0, 0.0], [np.nan, 0.0, 0.0], [np.inf, 0.0, 0.0]]
    )
    keep = cloud.range_mask(xyz, max_range=30.0)
    assert keep.tolist() == [True, False, False, False]


def test_filter_cloud_combines_masks_and_reports_stats():
    xyz = np.array(
        [
            [0.05, 0.0, 0.0],    # self
            [40.0, 0.0, 0.0],    # range
            [np.nan, 0.0, 0.0],  # nonfinite
            [1.0, 0.0, 0.0],     # keep
        ]
    )
    keep, stats = cloud.filter_cloud(xyz)
    assert keep.tolist() == [False, False, False, True]
    assert stats["total"] == 4
    assert stats["kept"] == 1
    assert stats["dropped_self"] == 1
    assert stats["dropped_range_or_nonfinite"] == 2
    assert stats["dropped"] == 3


def test_filter_rows_preserves_layout_and_drops_selected_rows():
    points = np.array(
        [[1.0, 2.0, 3.0, 10.0], [4.0, 5.0, 6.0, 20.0], [7.0, 8.0, 9.0, 30.0]]
    )
    raw = _pack(points)
    kept = cloud.filter_rows(raw, XYZRTLT_STEP, np.array([False, True, True]))
    decoded = cloud.decode_points(kept, XYZRTLT_FIELDS, XYZRTLT_STEP, 2)
    xyz, intensity = cloud.xyz_intensity(decoded)
    assert xyz[0].tolist() == [4.0, 5.0, 6.0]
    assert intensity.tolist() == [20.0, 30.0]


def test_filter_rows_returns_original_bytes_when_all_kept():
    raw = _pack(np.array([[1.0, 2.0, 3.0, 10.0]]))
    assert cloud.filter_rows(raw, XYZRTLT_STEP, np.array([True])) == raw


# ---------------------------------------------------------------------------
# Summary and TF helper
# ---------------------------------------------------------------------------


def test_summarise_cloud_ignores_nonfinite_and_returns_geometry():
    xyz = np.array([[1.0, 0.0, 0.0], [3.0, 0.0, 0.0], [np.nan, 0.0, 0.0]])
    summary = cloud.summarise_cloud(xyz, intensity=np.array([5.0, 15.0, 99.0]))
    assert summary["count"] == 3
    assert summary["finite"] == 2
    assert summary["centroid"] == pytest.approx([2.0, 0.0, 0.0])
    assert summary["min_range_m"] == pytest.approx(1.0)
    assert summary["max_range_m"] == pytest.approx(3.0)
    assert summary["intensity_mean"] == pytest.approx(10.0)


def test_summarise_cloud_all_nan_is_safe():
    xyz = np.full((2, 3), np.nan)
    summary = cloud.summarise_cloud(xyz)
    assert summary["finite"] == 0
    assert summary["centroid"] is None
    assert summary["min_range_m"] is None
    assert summary["intensity_mean"] is None


def test_rpy_to_quaternion_identity_and_unit_norm():
    quat = cloud.rpy_to_quaternion(0.0, 0.0, 0.0)
    assert quat == pytest.approx((0.0, 0.0, 0.0, 1.0))
    assert np.linalg.norm(cloud.rpy_to_quaternion(0.3, -0.7, 1.2)) == pytest.approx(1.0)
