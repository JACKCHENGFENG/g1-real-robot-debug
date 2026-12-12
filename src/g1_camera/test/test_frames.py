"""Pure-numpy geometry and image tests -- no ROS, no robot, no network."""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from g1_camera import frames


def _encode(image: np.ndarray, quality: int = 90) -> bytes:
    ok, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
    assert ok
    return buffer.tobytes()


def _matrix(quaternion):
    """Quaternion -> rotation matrix, so the tests can talk about axes."""
    x, y, z, w = quaternion
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


# ---------------------------------------------------------------------------
# JPEG
# ---------------------------------------------------------------------------

def test_decode_jpeg_roundtrip_preserves_size():
    image = np.zeros((48, 64, 3), dtype=np.uint8)
    image[:24, :32] = (255, 0, 0)
    decoded = frames.decode_jpeg(_encode(image))
    assert decoded.shape == (48, 64, 3)
    assert decoded.dtype == np.uint8


def test_decode_jpeg_rejects_empty_buffer():
    with pytest.raises(ValueError, match="empty"):
        frames.decode_jpeg(b"")


def test_decode_jpeg_rejects_garbage_and_reports_size():
    with pytest.raises(ValueError, match="5 bytes"):
        frames.decode_jpeg(b"hello")


# ---------------------------------------------------------------------------
# Binocular split
# ---------------------------------------------------------------------------

def test_split_binocular_cuts_the_frame_in_two_equal_halves():
    left = np.full((10, 20, 3), 10, dtype=np.uint8)
    right = np.full((10, 20, 3), 200, dtype=np.uint8)
    combined = np.hstack((left, right))
    got_left, got_right = frames.split_binocular(combined)
    assert np.array_equal(got_left, left)
    assert np.array_equal(got_right, right)


def test_split_binocular_rejects_odd_width():
    with pytest.raises(ValueError, match="odd"):
        frames.split_binocular(np.zeros((10, 21, 3), dtype=np.uint8))


def test_split_binocular_returns_copies_not_views():
    combined = np.zeros((4, 8, 3), dtype=np.uint8)
    left, _ = frames.split_binocular(combined)
    left[:] = 255
    assert combined.max() == 0, "halves must not alias the source frame"


# ---------------------------------------------------------------------------
# CameraInfo
# ---------------------------------------------------------------------------

def test_camera_info_without_intrinsics_is_marked_uncalibrated():
    fields = frames.camera_info_fields(640, 480)
    assert fields["calibrated"] is False
    assert fields["k"] == [0.0] * 9
    assert fields["p"] == [0.0] * 12
    assert fields["r"] == [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]


def test_camera_info_with_intrinsics_builds_k_and_p():
    fields = frames.camera_info_fields(640, 480, {"fx": 500.0, "fy": 510.0, "cx": 320.0, "cy": 240.0})
    assert fields["calibrated"] is True
    assert fields["k"] == [500.0, 0.0, 320.0, 0.0, 510.0, 240.0, 0.0, 0.0, 1.0]
    assert fields["p"][:4] == [500.0, 0.0, 320.0, 0.0]


def test_camera_info_defaults_principal_point_to_image_centre():
    fields = frames.camera_info_fields(640, 480, {"fx": 500.0})
    assert fields["k"][2] == pytest.approx(319.5)
    assert fields["k"][5] == pytest.approx(239.5)


def test_camera_info_rejects_degenerate_size():
    with pytest.raises(ValueError):
        frames.camera_info_fields(0, 480)


# ---------------------------------------------------------------------------
# Rotations
# ---------------------------------------------------------------------------

def test_rpy_identity_is_the_identity_matrix():
    assert np.allclose(frames.rpy_to_matrix(0.0, 0.0, 0.0), np.eye(3))


def test_rpy_composes_as_rz_ry_rx():
    roll, pitch, yaw = 0.1, 0.2, 0.3
    got = frames.rpy_to_matrix(roll, pitch, yaw)
    rx = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
    ry = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])
    rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    assert np.allclose(got, rz @ ry @ rx)


@pytest.mark.parametrize(
    "rpy",
    [(0.0, 0.0, 0.0), (0.3, -0.7, 1.2), (np.pi, 0.0, 0.0), (0.0, np.pi, 0.0), (0.0, 0.0, np.pi)],
)
def test_matrix_to_quaternion_is_unit_and_round_trips(rpy):
    matrix = frames.rpy_to_matrix(*rpy)
    quaternion = frames.matrix_to_quaternion(matrix)
    assert np.linalg.norm(quaternion) == pytest.approx(1.0)
    assert np.allclose(_matrix(quaternion), matrix, atol=1e-9)


def test_matrix_to_quaternion_rejects_wrong_shape():
    with pytest.raises(ValueError, match="3x3"):
        frames.matrix_to_quaternion(np.eye(4))


# ---------------------------------------------------------------------------
# Optical frame convention (REP-103)
# ---------------------------------------------------------------------------

def test_optical_frame_axes_follow_rep_103():
    _, quaternion = frames.optical_pose([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    rotation = _matrix(quaternion)
    assert np.allclose(rotation[:, 0], [0.0, -1.0, 0.0], atol=1e-12), "optical x = body -y (right)"
    assert np.allclose(rotation[:, 1], [0.0, 0.0, -1.0], atol=1e-12), "optical y = body -z (down)"
    assert np.allclose(rotation[:, 2], [1.0, 0.0, 0.0], atol=1e-12), "optical z = body +x (forward)"


def test_optical_pose_applies_the_mount_translation():
    translation, _ = frames.optical_pose([0.1, 0.2, 0.3], [0.0, 0.0, 0.0])
    assert translation == pytest.approx((0.1, 0.2, 0.3))


def test_optical_pose_rotates_the_sensor_offset_with_the_mount():
    # A 90 deg yaw turns a body-frame +y offset into a -x offset in the parent.
    translation, _ = frames.optical_pose([0.0, 0.0, 0.0], [0.0, 0.0, np.pi / 2], [0.0, 0.5, 0.0])
    assert translation == pytest.approx((-0.5, 0.0, 0.0), abs=1e-12)


def test_optical_pose_rejects_short_vectors():
    with pytest.raises(ValueError, match="3 elements"):
        frames.optical_pose([0.0, 0.0], [0.0, 0.0, 0.0])


# ---------------------------------------------------------------------------
# Message payload
# ---------------------------------------------------------------------------

def test_to_message_payload_matches_layout():
    image = np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3)
    payload, height, width = frames.to_message_payload(image)
    assert (height, width) == (4, 6)
    assert len(payload) == 4 * 6 * 3
    assert payload == image.tobytes()


def test_to_message_payload_makes_non_contiguous_arrays_contiguous():
    image = np.zeros((4, 12, 3), dtype=np.uint8)[:, ::2]
    assert not image.flags["C_CONTIGUOUS"]
    payload, _, width = frames.to_message_payload(image)
    assert width == 6
    assert len(payload) == 4 * 6 * 3


def test_to_message_payload_rejects_wrong_channel_count():
    with pytest.raises(ValueError, match="HxWx3"):
        frames.to_message_payload(np.zeros((4, 6), dtype=np.uint8))


def test_summarise_frame_reports_shape_and_mean():
    summary = frames.summarise_frame(np.full((2, 2, 3), 7, dtype=np.uint8))
    assert summary["shape"] == (2, 2, 3)
    assert summary["mean"] == pytest.approx(7.0)
