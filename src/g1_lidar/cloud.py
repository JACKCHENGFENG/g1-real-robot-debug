"""Pure-numpy helpers for the Livox MID-360 point cloud interface.

Deliberately free of ROS imports so the parsing, self-masking and statistics
can be unit-tested on a laptop with no DDS, no robot and no ``rclpy``.

Conventions
-----------
* The upstream driver is ``livox_ros_driver2`` (ROS 2 Humble) configured with
  ``xfer_format=0``, which publishes a standard ``sensor_msgs/PointCloud2`` in
  the ``PointXYZRTLT`` layout (x, y, z, intensity, tag, line, timestamp) on
  ``/livox/lidar``, with ``frame_id = livox_frame``.  ``PointXYZI`` is also
  accepted -- only ``x``, ``y``, ``z`` (and optionally ``intensity``) are read.
* Coordinates are in metres, in the LiDAR's own frame: origin at the bottom
  mounting face centre, +X opposite the cable exit, +Z up (right-handed).
* The MID-360 sits inside the G1 head/torso and scans its own body at close
  range.  :func:`self_filter_mask` drops points in a near-radius / low-height
  dead band, using the values recorded from the real robot in
  ``unitree_g1_vibes/notes.txt`` (``LIDAR_SELF_FILTER_RADIUS=0.30``,
  ``LIDAR_SELF_FILTER_Z=0.24``).  Both are configurable; nothing here is
  assumed to be calibrated.
* This module is **read-only**: it never produces commands of any kind.
"""

from __future__ import annotations

from typing import Iterable, Mapping, Optional, Sequence, Tuple

import numpy as np

#: ROS ``sensor_msgs/PointField.datatype`` -> numpy dtype string.
POINT_FIELD_DTYPE: Mapping[int, str] = {
    1: "i1",   # INT8
    2: "u1",   # UINT8
    3: "i2",   # INT16
    4: "u2",   # UINT16
    5: "i4",   # INT32
    6: "u4",   # UINT32
    7: "f4",   # FLOAT32
    8: "f8",   # FLOAT64
}

#: Default self-scan dead band (metres), from the real G1 notes.
DEFAULT_SELF_FILTER_RADIUS = 0.30
DEFAULT_SELF_FILTER_Z = 0.24
DEFAULT_MAX_RANGE = 30.0  # MID-360 nominal range at 90% reflectivity

_REQUIRED_AXES = ("x", "y", "z")


def field_dtype(datatype: int) -> str:
    """Map a ROS ``PointField.datatype`` integer to a numpy dtype string."""
    try:
        return POINT_FIELD_DTYPE[int(datatype)]
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"unsupported PointField datatype {datatype!r}") from exc


def dtype_from_fields(
    fields: Iterable[Mapping[str, object]], point_step: int
) -> np.dtype:
    """Build a structured numpy dtype matching a ``PointCloud2`` field layout.

    ``offsets`` come straight from the message, so padding between fields is
    preserved exactly -- no assumption that the fields are tightly packed.
    """
    names: list[str] = []
    formats: list[str] = []
    offsets: list[int] = []
    for field in fields:
        name = str(field["name"])
        if name in names:
            raise ValueError(f"duplicate PointField name {name!r}")
        names.append(name)
        formats.append(field_dtype(field["datatype"]))
        offsets.append(int(field["offset"]))
    if not names:
        raise ValueError("PointCloud2 has no fields")
    step = int(point_step)
    if step <= 0:
        raise ValueError(f"invalid point_step {step}")
    if max(offsets) >= step:
        raise ValueError("a PointField offset exceeds point_step")
    return np.dtype(
        {"names": names, "formats": formats, "offsets": offsets, "itemsize": step}
    )


def decode_points(
    data: bytes,
    fields: Iterable[Mapping[str, object]],
    point_step: int,
    count: int,
) -> np.ndarray:
    """Decode ``PointCloud2.data`` into a structured (N,) numpy array."""
    dtype = dtype_from_fields(fields, point_step)
    count = int(count)
    if count < 0:
        raise ValueError(f"negative point count {count}")
    expected = count * int(point_step)
    if len(data) < expected:
        raise ValueError(
            f"truncated PointCloud2 data: {len(data)} bytes, expected {expected}"
        )
    return np.frombuffer(data[:expected], dtype=dtype, count=count)


def xyz_intensity(
    points: np.ndarray,
) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """Extract ``(xyz, intensity)`` from a structured point array.

    ``xyz`` is an ``(N, 3)`` float64 array; ``intensity`` is a ``(N,)`` float64
    array or ``None`` when the layout has no ``intensity`` field.  NaN/Inf are
    kept here so callers can see them in :func:`summarise_cloud` and decide how
    to handle them.
    """
    names = set(points.dtype.names or ())
    missing = [axis for axis in _REQUIRED_AXES if axis not in names]
    if missing:
        raise ValueError(f"PointCloud2 missing required field(s): {', '.join(missing)}")
    xyz = np.stack(
        [np.asarray(points[axis], dtype=np.float64) for axis in _REQUIRED_AXES],
        axis=1,
    )
    intensity = (
        np.asarray(points["intensity"], dtype=np.float64)
        if "intensity" in names
        else None
    )
    return xyz, intensity


def self_filter_mask(
    xyz: np.ndarray,
    radius: float = DEFAULT_SELF_FILTER_RADIUS,
    z_half: float = DEFAULT_SELF_FILTER_Z,
) -> np.ndarray:
    """Boolean keep-mask excluding the LiDAR's own body ("self-scan" band).

    A point is dropped when its horizontal radius ``hypot(x, y) < radius`` AND
    ``|z| < z_half``.  This is the dead band used by the existing G1 SLAM notes
    to suppress head/torso reflections; both bounds are inclusive-free so an
    operator can disable the filter with ``radius <= 0`` or ``z_half <= 0``.
    """
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError(f"expected (N, 3) xyz, got shape {xyz.shape}")
    if radius <= 0.0 or z_half <= 0.0:
        return np.ones(len(xyz), dtype=bool)
    r_xy = np.hypot(xyz[:, 0], xyz[:, 1])
    self_scan = (r_xy < radius) & (np.abs(xyz[:, 2]) < z_half)
    return ~self_scan


def range_mask(
    xyz: np.ndarray,
    min_range: float = 0.0,
    max_range: float = DEFAULT_MAX_RANGE,
) -> np.ndarray:
    """Boolean keep-mask on Euclidean distance from the LiDAR origin.

    Non-finite points are always dropped: a NaN or Inf distance cannot be
    trusted for geometry or for a safety decision.
    """
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError(f"expected (N, 3) xyz, got shape {xyz.shape}")
    dist = np.linalg.norm(xyz, axis=1)
    return np.isfinite(dist) & (dist >= min_range) & (dist <= max_range)


def filter_cloud(
    xyz: np.ndarray,
    self_radius: float = DEFAULT_SELF_FILTER_RADIUS,
    self_z_half: float = DEFAULT_SELF_FILTER_Z,
    min_range: float = 0.0,
    max_range: float = DEFAULT_MAX_RANGE,
) -> Tuple[np.ndarray, dict]:
    """Return the combined keep-mask and filter statistics.

    The mask is the intersection of :func:`self_filter_mask` and
    :func:`range_mask` -- never a union, so a self-scan point outside the
    nominal range is still excluded.
    """
    keep_self = self_filter_mask(xyz, self_radius, self_z_half)
    keep_range = range_mask(xyz, min_range, max_range)
    keep = keep_self & keep_range
    stats = {
        "total": int(len(xyz)),
        "kept": int(keep.sum()),
        "dropped_self": int((~keep_self).sum()),
        "dropped_range_or_nonfinite": int((~keep_range).sum()),
        "dropped": int((~keep).sum()),
    }
    return keep, stats


def filter_rows(data: bytes, point_step: int, keep: np.ndarray) -> bytes:
    """Keep only the selected rows of a ``PointCloud2.data`` buffer.

    Working on raw rows preserves the exact field layout, so the filtered
    message can reuse the original ``fields`` / ``point_step`` unchanged.
    """
    step = int(point_step)
    if step <= 0:
        raise ValueError(f"invalid point_step {step}")
    keep = np.asarray(keep, dtype=bool)
    if len(data) < len(keep) * step:
        raise ValueError("truncated PointCloud2 data")
    if keep.all():
        return bytes(data[: len(keep) * step])
    chunks = [bytes(data[i * step : (i + 1) * step]) for i in np.flatnonzero(keep)]
    return b"".join(chunks)


def summarise_cloud(
    xyz: np.ndarray, intensity: Optional[np.ndarray] = None
) -> dict:
    """Small read-only diagnostic dict for logging / status publishing.

    Reports point count, finite count, bounding box, distance range and
    centroid of the *finite* points only.  Empty or all-NaN clouds produce
    ``None`` for geometric quantities instead of raising or fabricating zeros.
    """
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError(f"expected (N, 3) xyz, got shape {xyz.shape}")
    finite = np.isfinite(xyz).all(axis=1)
    n_finite = int(finite.sum())
    out: dict = {"count": int(len(xyz)), "finite": n_finite}
    if n_finite:
        good = xyz[finite]
        dist = np.linalg.norm(good, axis=1)
        out.update(
            {
                "min": [float(v) for v in good.min(axis=0)],
                "max": [float(v) for v in good.max(axis=0)],
                "centroid": [float(v) for v in good.mean(axis=0)],
                "min_range_m": float(dist.min()),
                "max_range_m": float(dist.max()),
            }
        )
    else:
        out.update(
            {
                "min": None,
                "max": None,
                "centroid": None,
                "min_range_m": None,
                "max_range_m": None,
            }
        )
    if intensity is not None:
        values = np.asarray(intensity, dtype=np.float64)[finite]
        values = values[np.isfinite(values)]
        out["intensity_mean"] = float(values.mean()) if len(values) else None
    else:
        out["intensity_mean"] = None
    return out


def rpy_to_quaternion(
    roll: float, pitch: float, yaw: float
) -> Tuple[float, float, float, float]:
    """Fixed-axis roll/pitch/yaw (rad) -> ``(x, y, z, w)`` quaternion.

    Kept here (plain numpy) so the optional static TF can be computed and
    tested without ``g1_camera`` or ``tf_transformations``.
    """
    cr, sr = np.cos(roll / 2.0), np.sin(roll / 2.0)
    cp, sp = np.cos(pitch / 2.0), np.sin(pitch / 2.0)
    cy, sy = np.cos(yaw / 2.0), np.sin(yaw / 2.0)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    norm = float(np.linalg.norm([x, y, z, w]))
    return tuple(float(v / norm) for v in (x, y, z, w))
