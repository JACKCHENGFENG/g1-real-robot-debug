"""Tests for the pre-flight validation in execute_plan.py.

The validator is the gate between "MoveIt planned something" and "the robot
moves", so it is worth testing far more carefully than the happy path.

These need ROS 2 importable because ``execute_plan`` imports rclpy at module
level; the validator itself does not touch ROS.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy", reason="ROS 2 not sourced")
pytest.importorskip("moveit_msgs", reason="MoveIt messages not installed")

from g1_moveit import execute_plan as ep
from g1_moveit import trajectory as tj


def _point(sec, positions):
    return SimpleNamespace(
        positions=list(positions),
        time_from_start=SimpleNamespace(sec=int(sec), nanosec=int((sec % 1) * 1e9)),
    )


def _msg(names, rows, times):
    return SimpleNamespace(joint_names=list(names), points=[_point(t, r) for t, r in zip(times, rows)])


def _measured(names, values):
    return dict(zip(names, values))


NAMES = ["left_elbow_joint"]
START = 0.9


def _good():
    return _msg(NAMES, [[START], [START + 0.05], [START + 0.10]], [0.0, 0.5, 1.0])


def _validate(msg, measured=None, **kw):
    return ep.validate_plan(
        msg, measured if measured is not None else _measured(NAMES, [START]), **kw
    )


# --------------------------------------------------------------------------
# Happy path
# --------------------------------------------------------------------------

def test_valid_plan_reports_its_statistics():
    info = _validate(_good())
    assert info["points"] == 3
    assert info["duration"] == pytest.approx(1.0)
    assert info["joints"] == NAMES
    assert info["start_deviation"] == pytest.approx(0.0)
    assert info["peak_velocity"] == pytest.approx(0.10, abs=1e-6)


# --------------------------------------------------------------------------
# Rejections
# --------------------------------------------------------------------------

def test_rejects_a_leg_joint():
    """The whole point: /arm_sdk must never drive a leg."""
    msg = _msg(["left_knee_joint"], [[0.6], [0.65]], [0.0, 1.0])
    with pytest.raises(ep.PlanRejected, match="outside /arm_sdk"):
        _validate(msg, _measured(["left_knee_joint"], [0.6]))


def test_rejects_empty_joint_list():
    with pytest.raises(ep.PlanRejected, match="no joint names"):
        _validate(SimpleNamespace(joint_names=[], points=[]))


def test_rejects_a_single_point_plan():
    msg = _msg(NAMES, [[START]], [0.0])
    with pytest.raises(ep.PlanRejected, match="need at least 2"):
        _validate(msg)


def test_rejects_out_of_limits_waypoint():
    # left_elbow upper limit is 2.0944
    msg = _msg(NAMES, [[START], [2.5]], [0.0, 1.0])
    with pytest.raises(ep.PlanRejected, match="outside"):
        _validate(msg)


def test_rejects_non_increasing_timestamps():
    msg = _msg(NAMES, [[START], [START + 0.1]], [1.0, 1.0])
    with pytest.raises(ep.PlanRejected, match="strictly increasing"):
        _validate(msg)


def test_rejects_stale_start_state():
    """A plan that starts somewhere else means move_group's state is stale."""
    msg = _msg(NAMES, [[START + 0.5], [START + 0.6]], [0.0, 1.0])
    with pytest.raises(ep.PlanRejected, match="measured pose"):
        _validate(msg)


def test_start_tolerance_is_respected():
    close = _msg(NAMES, [[START + 0.02], [START + 0.1]], [0.0, 1.0])
    _validate(close, start_tolerance=0.03)  # inside
    with pytest.raises(ep.PlanRejected):
        _validate(close, start_tolerance=0.01)  # outside


def test_rejects_excessive_implied_velocity():
    # 0.5 rad in 0.1 s = 5 rad/s
    msg = _msg(NAMES, [[START], [START + 0.5]], [0.0, 0.1])
    with pytest.raises(ep.PlanRejected, match="velocity"):
        _validate(msg)


def test_rejects_overlong_plan():
    msg = _msg(NAMES, [[START], [START + 0.1]], [0.0, 40.0])
    with pytest.raises(ep.PlanRejected, match="cap"):
        _validate(msg, max_duration=20.0)


def test_rejects_mismatched_position_count():
    msg = _msg(["left_elbow_joint", "left_wrist_roll_joint"],
               [[START, 0.0], [START + 0.05]], [0.0, 1.0])
    with pytest.raises(ep.PlanRejected, match="positions for"):
        _validate(msg)


def test_rejects_missing_measurement():
    with pytest.raises(ep.PlanRejected, match="no measured value"):
        _validate(_good(), measured={})


# --------------------------------------------------------------------------
# Bounds of the validator itself
# --------------------------------------------------------------------------

def test_velocity_cap_is_inclusive_of_slow_plans():
    slow = _msg(NAMES, [[START], [START + 0.05]], [0.0, 1.0])
    info = _validate(slow, max_velocity=0.06)
    assert info["peak_velocity"] == pytest.approx(0.05, abs=1e-6)


def test_all_arm_sdk_joints_are_accepted():
    names = [tj.URDF_JOINT_NAMES[i] for i in tj.arm_sdk_joints(29)][:3]
    values = [0.0, 0.0, 0.0]
    msg = _msg(names, [values, values], [0.0, 1.0])
    info = _validate(msg, _measured(names, values))
    assert info["joints"] == names
