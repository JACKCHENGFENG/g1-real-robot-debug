"""Tests for the LowState -> JointState bridge.

None of these need ROS 2 or a robot: the node class is built lazily, and the
conversion helpers are plain functions.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from g1_moveit import state_bridge as bridge

WORKSPACE = Path(__file__).resolve().parents[3]
URDF = WORKSPACE / "third_party/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf"


# --------------------------------------------------------------------------
# Joint mapping
# --------------------------------------------------------------------------

def test_urdf_joint_names_cover_29_motors():
    assert len(bridge.URDF_JOINT_NAMES) == bridge.NUM_G1_MOTORS == 29
    assert len(set(bridge.URDF_JOINT_NAMES)) == 29


def test_dof23_subset_is_exactly_23_joints():
    idx = bridge.active_indices(23)
    assert len(idx) == 23
    assert idx[0] == 0
    # 23-DoF has no waist roll/pitch and no wrist pitch/yaw.
    assert 13 not in idx and 14 not in idx
    assert 20 not in idx and 21 not in idx
    assert 27 not in idx and 28 not in idx


def test_dof29_is_all_29():
    assert bridge.active_indices(29) == tuple(range(29))


def test_invalid_dof_rejected():
    with pytest.raises(ValueError):
        bridge.active_indices(31)


def test_active_joint_names_order_matches_motors():
    names = bridge.active_joint_names(29)
    assert names[0] == "left_hip_pitch_joint"
    assert names[12] == "waist_yaw_joint"
    assert names[28] == "right_wrist_yaw_joint"


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_joint_names_exist_in_urdf():
    root = ET.parse(URDF).getroot()
    urdf_joints = {j.get("name") for j in root.findall("joint")}
    missing = [n for n in bridge.URDF_JOINT_NAMES if n not in urdf_joints]
    assert not missing, f"joints not in the URDF: {missing}"


# --------------------------------------------------------------------------
# build_joint_state
# --------------------------------------------------------------------------

def test_build_joint_state_maps_the_right_slots():
    motor_q = np.arange(35, dtype=float)
    sample = bridge.build_joint_state(motor_q)
    assert len(sample) == 29
    assert sample.names[0] == "left_hip_pitch_joint"
    # Slot 15 is the left shoulder pitch, not slot 15 of a compacted array.
    assert sample.position[15] == pytest.approx(15.0)
    assert sample.position[-1] == pytest.approx(28.0)


def test_build_joint_state_respects_dof():
    motor_q = np.arange(35, dtype=float)
    sample = bridge.build_joint_state(motor_q, dof=23)
    assert len(sample) == 23
    assert "waist_roll_joint" not in sample.names
    assert "left_wrist_pitch_joint" not in sample.names
    assert sample.names[-1] == "right_wrist_roll_joint"


def test_build_joint_state_passes_through_velocity_and_effort():
    q = np.zeros(35)
    dq = np.full(35, 0.5)
    tau = np.full(35, 2.0)
    sample = bridge.build_joint_state(q, dq, tau)
    assert np.allclose(sample.velocity, 0.5)
    assert np.allclose(sample.effort, 2.0)


def test_build_joint_state_defaults_velocity_to_zero():
    sample = bridge.build_joint_state(np.zeros(35))
    assert np.allclose(sample.velocity, 0.0)
    assert np.allclose(sample.effort, 0.0)


def test_build_joint_state_rejects_short_arrays():
    with pytest.raises(ValueError):
        bridge.build_joint_state(np.zeros(20))


# --------------------------------------------------------------------------
# IMU
# --------------------------------------------------------------------------

def _fake_state(quat=(1.0, 0.0, 0.0, 0.0), gyro=(0.1, 0.2, 0.3), acc=(0.0, 0.0, 9.81)):
    return SimpleNamespace(
        imu_state=SimpleNamespace(
            quaternion=quat, gyroscope=gyro, accelerometer=acc, rpy=(0.0, 0.0, 0.0)
        )
    )


def test_build_imu_reads_the_imu_block():
    sample = bridge.build_imu(_fake_state())
    assert sample.quaternion == (1.0, 0.0, 0.0, 0.0)
    assert sample.gyroscope == pytest.approx((0.1, 0.2, 0.3))
    assert sample.accelerometer[2] == pytest.approx(9.81)


def test_build_imu_without_imu_state_returns_identity():
    sample = bridge.build_imu(SimpleNamespace())
    assert sample.quaternion == (1.0, 0.0, 0.0, 0.0)
    assert sample.gyroscope == (0.0, 0.0, 0.0)


def test_rpy_to_quaternion_identity():
    assert bridge.rpy_to_quaternion(0.0, 0.0, 0.0) == pytest.approx((0.0, 0.0, 0.0, 1.0))


def test_rpy_to_quaternion_is_normalised():
    x, y, z, w = bridge.rpy_to_quaternion(0.3, -0.4, 1.2)
    assert math.sqrt(x * x + y * y + z * z + w * w) == pytest.approx(1.0)


def test_rpy_to_quaternion_pure_yaw():
    x, y, z, w = bridge.rpy_to_quaternion(0.0, 0.0, math.pi / 2)
    assert w == pytest.approx(math.cos(math.pi / 4))
    assert z == pytest.approx(math.sin(math.pi / 4))
    assert x == pytest.approx(0.0, abs=1e-12)
    assert y == pytest.approx(0.0, abs=1e-12)
