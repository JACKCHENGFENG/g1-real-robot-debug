"""Geometry and image helpers for the G1 head camera bridge.

Deliberately free of ROS imports so the maths can be unit-tested on a laptop
with no DDS, no robot and no ``rclpy``. Everything here is plain numpy.

Conventions
-----------
* Images coming off the wire are JPEG; :func:`decode_jpeg` returns HxWx3
  **BGR** because that is what ``cv2.imdecode`` produces (and what the ROS
  ``bgr8`` encoding expects).
* The G1 head unit is a *binocular* camera: the two 640x480 sensors are
  published as a single 1280x480 side-by-side frame, left half first.
  :func:`split_binocular` cuts that apart.
* Frame names follow REP-103: the camera *body* frame has x forward, y left,
  z up; the *optical* frame has x right, y down, z forward. Getting this
  wrong is the classic reason a point cloud ends up mirrored, so the
  conversion lives in one place here.
"""

from __future__ import annotations

from typing import Mapping, Optional, Sequence, Tuple

import numpy as np

try:  # cv2 is only needed for JPEG decode; keep the import message readable
    import cv2
except ImportError as exc:  # pragma: no cover - exercised only on broken hosts
    raise ImportError(
        "g1_camera needs OpenCV for JPEG decoding: sudo apt install python3-opencv"
    ) from exc

#: REP-103 rotation from a camera body frame (x fwd, y left, z up) to the
#: matching optical frame (x right, y down, z fwd), as roll/pitch/yaw.
BODY_TO_OPTICAL_RPY: Tuple[float, float, float] = (-np.pi / 2.0, 0.0, -np.pi / 2.0)


# ---------------------------------------------------------------------------
# Images
# ---------------------------------------------------------------------------

def decode_jpeg(data: bytes) -> np.ndarray:
    """Decode JPEG bytes into an HxWx3 ``uint8`` BGR array.

    Raises:
        ValueError: if the buffer is empty or not a decodable image. The
            message includes the byte count, because a truncated frame
            (the usual symptom of a flaky link) otherwise fails silently.
    """
    if not data:
        raise ValueError("empty JPEG buffer")
    buffer = np.frombuffer(data, dtype=np.uint8)
    frame = cv2.imdecode(buffer, cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError(f"could not decode JPEG ({len(data)} bytes)")
    return frame


def split_binocular(frame: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Split a side-by-side stereo frame into ``(left, right)``.

    Args:
        frame: Hx(2W)x3 array whose left half is the left sensor.

    Raises:
        ValueError: if the width is odd -- that would mean the halves are not
            the same size, i.e. the configured ``image_shape`` is wrong.
    """
    if frame.ndim not in (2, 3):
        raise ValueError(f"expected an image, got shape {frame.shape}")
    width = frame.shape[1]
    if width % 2:
        raise ValueError(
            f"binocular frame width {width} is odd; expected two equal halves"
        )
    half = width // 2
    return frame[:, :half].copy(), frame[:, half:].copy()


def camera_info_fields(
    width: int,
    height: int,
    intrinsics: Optional[Mapping[str, float]] = None,
) -> dict:
    """Build the numeric part of a ``sensor_msgs/CameraInfo`` message.

    Returns a dict with ``width``, ``height``, ``k``, ``p``, ``r``, ``d`` and
    ``calibrated``. When no intrinsics are supplied the matrices are all
    zeros and ``calibrated`` is ``False``: publishing a guess would silently
    corrupt every downstream projection, so leave it obviously unset and fill
    in ``config/camera.yaml`` after a calibration run.
    """
    if width <= 0 or height <= 0:
        raise ValueError(f"bad image size {width}x{height}")

    if intrinsics:
        fx = float(intrinsics["fx"])
        fy = float(intrinsics.get("fy", fx))
        cx = float(intrinsics.get("cx", (width - 1) / 2.0))
        cy = float(intrinsics.get("cy", (height - 1) / 2.0))
        k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        calibrated = True
    else:
        k = [0.0] * 9
        p = [0.0] * 12
        calibrated = False

    return {
        "width": int(width),
        "height": int(height),
        "k": k,
        "p": p,
        "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "d": [0.0, 0.0, 0.0, 0.0, 0.0],
        "calibrated": calibrated,
    }


# ---------------------------------------------------------------------------
# Transforms
# ---------------------------------------------------------------------------

def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Fixed-axis roll/pitch/yaw (rad) -> 3x3 rotation matrix ``Rz*Ry*Rx``."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def matrix_to_quaternion(matrix: np.ndarray) -> Tuple[float, float, float, float]:
    """3x3 rotation matrix -> ``(x, y, z, w)`` unit quaternion.

    Uses the branch on the largest of the four diagonal candidates, which is
    numerically stable for every input (the naive trace formula blows up near
    180 degrees).
    """
    m = np.asarray(matrix, dtype=float)
    if m.shape != (3, 3):
        raise ValueError(f"expected a 3x3 matrix, got {m.shape}")
    trace = m[0, 0] + m[1, 1] + m[2, 2]

    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s

    quat = np.array([x, y, z, w], dtype=float)
    return tuple(float(v) for v in quat / np.linalg.norm(quat))


def optical_pose(
    mount_xyz: Sequence[float],
    mount_rpy: Sequence[float],
    offset_xyz: Sequence[float] = (0.0, 0.0, 0.0),
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Pose of one optical frame, expressed in the camera's parent link.

    ``mount_xyz``/``mount_rpy`` place the camera *body* frame in the parent
    link (typically ``head_link``); ``offset_xyz`` shifts a sensor inside that
    body frame -- for the head unit the stereo baseline, e.g.
    ``(-baseline / 2, 0, 0)`` for the left sensor.

    Returns ``(translation, quaternion)`` ready for a static TF broadcast.
    """
    if len(mount_xyz) != 3 or len(mount_rpy) != 3 or len(offset_xyz) != 3:
        raise ValueError("mount_xyz, mount_rpy and offset_xyz must have 3 elements")

    body_rotation = rpy_to_matrix(*[float(v) for v in mount_rpy])
    translation = np.asarray(mount_xyz, dtype=float) + body_rotation @ np.asarray(
        offset_xyz, dtype=float
    )
    rotation = body_rotation @ rpy_to_matrix(*BODY_TO_OPTICAL_RPY)
    return (
        tuple(float(v) for v in translation),
        matrix_to_quaternion(rotation),
    )


def summarise_frame(frame: np.ndarray) -> dict:
    """Small dict for debug logging (shape, dtype, mean brightness)."""
    if frame.size == 0:
        return {"shape": frame.shape, "dtype": str(frame.dtype)}
    return {
        "shape": frame.shape,
        "dtype": str(frame.dtype),
        "mean": float(np.mean(frame)),
    }


def to_message_payload(frame: np.ndarray) -> Tuple[bytes, int, int]:
    """``(raw bytes, height, width)`` in the layout ``sensor_msgs/Image`` wants."""
    if frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError(f"expected HxWx3 BGR, got {frame.shape}")
    if frame.dtype != np.uint8:
        raise ValueError(f"expected uint8, got {frame.dtype}")
    contiguous = np.ascontiguousarray(frame)
    return contiguous.tobytes(), int(frame.shape[0]), int(frame.shape[1])
