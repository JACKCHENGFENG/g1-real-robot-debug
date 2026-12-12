"""Tests for the pure control logic.

No robot, no DDS, no ROS 2: everything here must run on any laptop.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from g1_teleop import core

WORKSPACE = Path(__file__).resolve().parents[3]
URDF = WORKSPACE / "third_party/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf"


# --------------------------------------------------------------------------
# Joint table
# --------------------------------------------------------------------------

def test_joint_table_covers_all_motors():
    assert len(core.JOINTS) == core.NUM_G1_MOTORS
    assert [j.index for j in core.JOINTS] == list(range(core.NUM_G1_MOTORS))
    assert core.LOWER_LIMITS.shape == (core.NUM_G1_MOTORS,)
    assert np.all(core.LOWER_LIMITS < core.UPPER_LIMITS)


def test_joint_names_are_unique():
    assert len(set(core.JOINT_NAMES)) == core.NUM_G1_MOTORS
    assert len(set(core.URDF_JOINT_NAMES)) == core.NUM_G1_MOTORS


def test_motor_order_matches_unitree_layout():
    """Legs 0-11, waist 12-14, left arm 15-21, right arm 22-28."""
    assert core.JOINTS[0].name == "left_hip_pitch"
    assert core.JOINTS[11].name == "right_ankle_roll"
    assert core.JOINTS[12].name == "waist_yaw"
    assert core.JOINTS[14].name == "waist_pitch"
    assert core.JOINTS[15].name == "left_shoulder_pitch"
    assert core.JOINTS[21].name == "left_wrist_yaw"
    assert core.JOINTS[22].name == "right_shoulder_pitch"
    assert core.JOINTS[28].name == "right_wrist_yaw"


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_limits_match_urdf():
    """The hard-coded limits must never drift away from the robot model."""
    root = ET.parse(URDF).getroot()
    by_name = {j.get("name"): j for j in root.findall("joint")}
    for joint in core.JOINTS:
        element = by_name.get(joint.urdf_name)
        assert element is not None, f"{joint.urdf_name} missing from URDF"
        limit = element.find("limit")
        assert limit is not None, f"{joint.urdf_name} has no <limit>"
        assert joint.lower == pytest.approx(float(limit.get("lower")), abs=1e-6)
        assert joint.upper == pytest.approx(float(limit.get("upper")), abs=1e-6)


def test_groups_are_disjoint_and_cover_the_robot():
    seen: set = set()
    for name in ("legs", "waist", "left_arm", "right_arm"):
        idx = set(int(i) for i in core.GROUPS[name])
        assert not (seen & idx), f"group {name} overlaps another group"
        seen |= idx
    assert seen == set(range(core.NUM_G1_MOTORS))


def test_group_indices_sorts_and_deduplicates():
    idx = core.group_indices("right_arm", "left_arm", "waist")
    assert idx.tolist() == list(range(12, 29))
    assert core.group_indices("arms").tolist() == list(range(15, 29))


def test_group_indices_rejects_unknown_group():
    with pytest.raises(KeyError):
        core.group_indices("tail")


# --------------------------------------------------------------------------
# Gains and limits
# --------------------------------------------------------------------------

def test_default_gains_follow_the_grouping():
    kp, kd = core.default_gains()
    assert kp[0] == core.GAINS["legs"][0]
    assert kp[12] == core.GAINS["waist"][0]
    assert kp[15] == core.GAINS["arm"][0]
    assert np.all(kd > 0.0)
    assert np.all(kp > kd)


def test_gains_for_subset():
    idx = core.group_indices("arms")
    kp, kd = core.gains_for(idx)
    assert kp.shape == (len(idx),)
    assert np.all(kp == core.GAINS["arm"][0])


def test_clamp_to_limits_handles_out_of_range_targets():
    q = np.zeros(core.NUM_G1_MOTORS)
    q[0] = 99.0
    q[3] = -99.0
    clamped = core.clamp_to_limits(q)
    assert clamped[0] == pytest.approx(core.UPPER_LIMITS[0])
    assert clamped[3] == pytest.approx(core.LOWER_LIMITS[3])
    # Everything else is untouched.
    assert np.allclose(np.delete(clamped, [0, 3]), np.delete(q, [0, 3]))


def test_clamp_to_limits_rejects_wrong_shape():
    with pytest.raises(ValueError):
        core.clamp_to_limits(np.zeros(7))


def test_clamp_to_limits_subset():
    q = np.full(core.NUM_G1_MOTORS, 99.0)
    out = core.clamp_to_limits(q, indices=core.group_indices("legs"))
    assert np.all(out[:12] <= core.UPPER_LIMITS[:12])
    # The requested subset is clamped, the rest is left alone.
    assert np.all(out[12:] == 99.0)


# --------------------------------------------------------------------------
# Interpolation
# --------------------------------------------------------------------------

def test_smoothstep_endpoints_and_shape():
    assert core.smoothstep(0.0) == 0.0
    assert core.smoothstep(1.0) == 1.0
    assert core.smoothstep(-5.0) == 0.0
    assert core.smoothstep(5.0) == 1.0


def test_smoothstep_is_monotonic_and_symmetric():
    samples = [core.smoothstep(i / 100.0) for i in range(101)]
    assert all(b >= a for a, b in zip(samples, samples[1:]))
    assert core.smoothstep(0.25) == pytest.approx(1.0 - core.smoothstep(0.75))
    assert core.smoothstep(0.5) == pytest.approx(0.5)


def test_interpolate_hits_both_ends_and_midpoint():
    q0 = np.zeros(core.NUM_G1_MOTORS)
    q1 = np.ones(core.NUM_G1_MOTORS)
    assert np.allclose(core.interpolate(q0, q1, 0.0), q0)
    assert np.allclose(core.interpolate(q0, q1, 1.0), q1)
    assert np.allclose(core.interpolate(q0, q1, 0.5), 0.5)


# --------------------------------------------------------------------------
# Poses
# --------------------------------------------------------------------------

def test_stand_pose_is_inside_limits():
    q = core.stand_pose()
    assert q.shape == (core.NUM_G1_MOTORS,)
    assert np.all(q >= core.LOWER_LIMITS)
    assert np.all(q <= core.UPPER_LIMITS)


def test_arms_raised_is_a_small_motion_from_stand():
    stand = core.stand_pose()
    up = core.arms_raised_pose(stand)
    legs = core.group_indices("legs")
    # Legs must not move at all: this is an upper-body demo.
    assert np.allclose(up[legs], stand[legs])
    # The arms do move, but gently.
    assert np.max(np.abs(up - stand)) < 0.6
    assert np.all(up >= core.LOWER_LIMITS)
    assert np.all(up <= core.UPPER_LIMITS)


def test_arms_raised_does_not_mutate_its_argument():
    stand = core.stand_pose()
    original = stand.copy()
    core.arms_raised_pose(stand)
    assert np.allclose(stand, original)


# --------------------------------------------------------------------------
# SafetyLimiter
# --------------------------------------------------------------------------

def test_limiter_rate_limits_toward_target():
    limiter = core.SafetyLimiter(max_velocity=1.0, dt=0.1)
    current = np.zeros(core.NUM_G1_MOTORS)
    target = np.full(core.NUM_G1_MOTORS, 10.0)
    out = limiter.project(target, current)
    assert np.allclose(out, 0.1)  # 1 rad/s * 0.1 s


def test_limiter_stops_at_the_target():
    limiter = core.SafetyLimiter(max_velocity=100.0, dt=0.1)
    current = np.zeros(core.NUM_G1_MOTORS)
    target = np.full(core.NUM_G1_MOTORS, 0.05)
    assert np.allclose(limiter.project(target, current), target)


def test_limiter_never_leaves_joint_limits():
    limiter = core.SafetyLimiter(max_velocity=1e6, dt=1.0)
    current = np.zeros(core.NUM_G1_MOTORS)
    out = limiter.project(np.full(core.NUM_G1_MOTORS, 1e6), current)
    assert np.all(out <= core.UPPER_LIMITS)
    out = limiter.project(np.full(core.NUM_G1_MOTORS, -1e6), current)
    assert np.all(out >= core.LOWER_LIMITS)


def test_limiter_rejects_bad_parameters():
    with pytest.raises(ValueError):
        core.SafetyLimiter(max_velocity=0.0)
    with pytest.raises(ValueError):
        core.SafetyLimiter(dt=0.0)


# --------------------------------------------------------------------------
# Phase / PoseSequencer
# --------------------------------------------------------------------------

def test_phase_samples_both_ends():
    a = np.zeros(core.NUM_G1_MOTORS)
    b = np.ones(core.NUM_G1_MOTORS)
    phase = core.Phase("go", a, b, 2.0)
    assert np.allclose(phase.sample(0.0), a)
    assert np.allclose(phase.sample(1.0), b * 0.5)
    assert np.allclose(phase.sample(2.0), b)
    # Past the end it saturates rather than extrapolating.
    assert np.allclose(phase.sample(5.0), b)


def test_zero_duration_phase_is_a_jump():
    a = np.zeros(core.NUM_G1_MOTORS)
    b = np.ones(core.NUM_G1_MOTORS)
    phase = core.Phase("jump", a, b, 0.0)
    assert np.allclose(phase.sample(0.0), b)


def test_phase_rejects_negative_duration():
    with pytest.raises(ValueError):
        core.Phase("bad", np.zeros(core.NUM_G1_MOTORS), np.zeros(core.NUM_G1_MOTORS), -1.0)


def test_sequencer_visits_phases_in_order():
    seq = core.default_sequence(hold_time=1.0, lift_time=1.0, return_time=1.0, loop=False)
    assert seq.duration == pytest.approx(3.0)
    assert seq.sample(0.5)[0] == "hold"
    assert seq.sample(1.5)[0] == "lift"
    assert seq.sample(2.5)[0] == "return"


def test_sequencer_saturates_at_the_end_when_not_looping():
    seq = core.default_sequence(hold_time=1.0, lift_time=1.0, return_time=1.0, loop=False)
    name, q = seq.sample(99.0)
    assert name == "return"
    assert np.allclose(q, core.stand_pose())
    assert seq.finished(99.0)
    assert not seq.finished(0.0)


def test_sequencer_loops():
    seq = core.default_sequence(hold_time=1.0, lift_time=1.0, return_time=1.0, loop=True)
    a = seq.sample(0.25)
    b = seq.sample(3.25)
    assert a[0] == b[0]
    assert np.allclose(a[1], b[1])
    assert not seq.finished(99.0)


def test_sequencer_rejects_empty_phase_list():
    with pytest.raises(ValueError):
        core.PoseSequencer([])


def test_sequencer_negative_time_is_clamped_to_start():
    seq = core.default_sequence()
    assert np.allclose(seq.sample(-10.0)[1], seq.sample(0.0)[1])


# --------------------------------------------------------------------------
# MotorCommand
# --------------------------------------------------------------------------

def test_motor_command_fills_defaults():
    cmd = core.MotorCommand(q=core.stand_pose())
    assert cmd.q.shape == (core.NUM_G1_MOTORS,)
    assert np.all(cmd.kp > 0.0)
    assert np.all(cmd.dq == 0.0)
    assert np.all(cmd.tau == 0.0)
    assert np.all(cmd.mode == core.MODE_SERVO)


def test_motor_command_held_at_keeps_gains():
    cmd = core.MotorCommand(q=core.stand_pose())
    held = cmd.held_at(np.zeros(core.NUM_G1_MOTORS))
    assert np.allclose(held.kp, cmd.kp)
    assert np.allclose(held.q, 0.0)


# --------------------------------------------------------------------------
# Reporting helpers
# --------------------------------------------------------------------------

def test_rms_error():
    a = np.zeros(core.NUM_G1_MOTORS)
    b = np.zeros(core.NUM_G1_MOTORS)
    assert core.rms_error(a, b) == 0.0
    b[:] = 2.0
    assert core.rms_error(a, b) == pytest.approx(2.0)


def test_tracking_report_flags_tolerance():
    target = np.zeros(core.NUM_G1_MOTORS)
    measured = np.zeros(core.NUM_G1_MOTORS)
    assert core.tracking_report(target, measured)["within_tolerance"] is True
    measured[0] = 0.5
    report = core.tracking_report(target, measured)
    assert report["within_tolerance"] is False
    assert report["max_abs"] == pytest.approx(0.5)


def test_wrap_to_pi():
    assert core.wrap_to_pi(0.0) == pytest.approx(0.0)
    # Odd multiples of pi land on the half-open lower edge.
    assert abs(core.wrap_to_pi(3 * math.pi)) == pytest.approx(math.pi)
    assert abs(core.wrap_to_pi(-3 * math.pi)) == pytest.approx(math.pi)
    assert core.wrap_to_pi(math.pi / 2) == pytest.approx(math.pi / 2)
    assert core.wrap_to_pi(math.pi / 2 + 2 * math.pi) == pytest.approx(math.pi / 2)
