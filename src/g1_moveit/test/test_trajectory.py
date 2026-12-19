"""Tests for the /arm_sdk trajectory executor.

Everything here exercises the pure classes (``Trajectory``,
``ArmSdkCommander``, frame builders); no ROS 2, no DDS, no robot.
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from g1_moveit import trajectory as tj


# --------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------

def _traj(names, times, positions, velocities=None):
    return tj.Trajectory(
        joint_names=list(names),
        times=np.asarray(times, dtype=float),
        positions=np.asarray(positions, dtype=float),
        velocities=None if velocities is None else np.asarray(velocities, dtype=float),
    )


def _elbow_traj(duration=2.0, start=0.0, end=1.0):
    """A single-joint trajectory for the left elbow."""
    return _traj(
        ["left_elbow_joint"],
        [0.0, duration],
        [[start], [end]],
    )


def _null_measured():
    return np.zeros(tj.MOTOR_ARRAY_SIZE)


def _advance(commander, t0, duration, step=0.01, measured=None):
    """Tick the commander for ``duration`` seconds, returning the last frame."""
    frames = []
    t = t0
    end = t0 + duration
    while t < end:
        frame = commander.tick(t, measured)
        if frame is not None:
            frames.append(frame)
        t += step
    return frames, t


# --------------------------------------------------------------------------
# Joint selection
# --------------------------------------------------------------------------

def test_arm_sdk_joints_29dof_covers_waist_and_arms():
    joints = tj.arm_sdk_joints(29)
    assert len(joints) == 17
    assert joints[:3] == (12, 13, 14)
    assert 15 in joints and 28 in joints
    assert 0 not in joints  # legs are never ours


def test_arm_sdk_joints_23dof():
    joints = tj.arm_sdk_joints(23)
    assert len(joints) == 11
    assert 13 not in joints and 14 not in joints
    assert 20 not in joints and 21 not in joints
    assert 27 not in joints and 28 not in joints


def test_arm_sdk_joints_rejects_unknown_dof():
    with pytest.raises(ValueError):
        tj.arm_sdk_joints(31)


# --------------------------------------------------------------------------
# Frame construction
# --------------------------------------------------------------------------

def test_hold_frame_sets_gains_only_on_arm_joints():
    frame = tj.build_hold_frame({i: 0.1 for i in tj.arm_sdk_joints(29)}, weight=1.0)
    for idx in tj.arm_sdk_joints(29):
        assert frame.kp[idx] > 0.0
        assert frame.kd[idx] > 0.0
        assert frame.q[idx] == pytest.approx(0.1)
    # Legs untouched: locomotion keeps them.
    for idx in range(12):
        assert frame.kp[idx] == 0.0
        assert frame.mode[idx] == 0


def test_hold_frame_writes_the_weight_channel():
    frame = tj.build_hold_frame({}, weight=0.42)
    assert frame.q[tj.WEIGHT_INDEX] == pytest.approx(0.42)
    assert frame.kp[tj.WEIGHT_INDEX] == 0.0
    assert frame.weight == pytest.approx(0.42)


def test_hold_frame_waist_gains_are_quadrupled():
    frame = tj.build_hold_frame({12: 0.0, 15: 0.0}, weight=1.0)
    assert frame.kp[12] == pytest.approx(4.0 * frame.kp[15])


def test_hold_frame_rejects_leg_joints():
    with pytest.raises(ValueError):
        tj.build_hold_frame({3: 0.5}, weight=1.0)


def test_hold_frame_rejects_wrong_array_length():
    with pytest.raises(ValueError):
        tj.LowCmdFrame(q=np.zeros(29))


def test_is_released():
    released = tj.build_hold_frame({}, weight=0.0)
    assert released.is_released()
    held = tj.build_hold_frame({i: 0.0 for i in tj.arm_sdk_joints(29)}, weight=1.0)
    assert not held.is_released()


def test_clamp_joint_uses_urdf_limits():
    assert tj.clamp_joint(18, 99.0) == pytest.approx(2.0944)
    assert tj.clamp_joint(18, -99.0) == pytest.approx(-1.0472)
    assert tj.clamp_joint(18, 0.1) == pytest.approx(0.1)


# --------------------------------------------------------------------------
# Gravity feed-forward
# --------------------------------------------------------------------------

def test_gravity_feedforward_enters_tau_but_not_position_or_gains():
    frame = tj.build_hold_frame({i: 0.0 for i in tj.arm_sdk_joints(29)}, weight=1.0)
    before_q = frame.q.copy()
    before_kp = frame.kp.copy()
    before_kd = frame.kd.copy()
    applied = tj.apply_gravity_feedforward(
        frame, {22: -6.0, 23: -1.0, 18: -9.0, 12: -2.0}, scale=0.5
    )
    assert applied == {
        22: pytest.approx(-3.0),
        23: pytest.approx(-0.5),
        18: pytest.approx(-4.5),
    }
    assert frame.tau[22] == pytest.approx(-3.0)
    assert frame.tau[23] == pytest.approx(-0.5)
    assert frame.tau[18] == pytest.approx(-4.5)  # left arm is included now
    assert frame.tau[12] == 0.0  # waist is not part of arm gravity FF
    assert np.array_equal(frame.q, before_q)
    assert np.array_equal(frame.kp, before_kp)
    assert np.array_equal(frame.kd, before_kd)


def test_gravity_feedforward_scales_with_handover_weight_and_release():
    held = tj.build_hold_frame({i: 0.0 for i in tj.arm_sdk_joints(29)}, weight=0.25)
    tj.apply_gravity_feedforward(held, {22: -6.0}, scale=1.0)
    assert held.tau[22] == pytest.approx(-1.5)

    released = tj.build_hold_frame({}, weight=0.0)
    applied = tj.apply_gravity_feedforward(released, {22: -6.0}, scale=1.0)
    assert applied == {}
    assert released.tau[22] == 0.0


def test_gravity_feedforward_ignores_inactive_joints():
    frame = tj.LowCmdFrame()
    frame.weight = 1.0  # no kp -> this frame is not driving any arm joint
    applied = tj.apply_gravity_feedforward(frame, {22: -6.0})
    assert applied == {}
    assert frame.tau[22] == 0.0


def test_gravity_feedforward_can_include_the_waist_when_allowed():
    """I-40: optional waist gravity FF; same kp/kd, only tau is added."""
    frame = tj.build_hold_frame({i: 0.0 for i in tj.arm_sdk_joints(29)}, weight=1.0)
    before_kp = frame.kp.copy()
    before_kd = frame.kd.copy()
    applied = tj.apply_gravity_feedforward(
        frame,
        {12: 0.0, 13: 2.04, 14: -6.82, 22: -6.0},
        scale=1.0,
        allowed_joints=tj.arm_sdk_joints(29),
    )
    assert applied[13] == pytest.approx(2.04)
    assert applied[14] == pytest.approx(-6.82)
    assert applied[22] == pytest.approx(-6.0)
    assert frame.tau[14] == pytest.approx(-6.82)
    assert frame.tau[22] == pytest.approx(-6.0)
    assert frame.kp[14] == pytest.approx(240.0)
    assert frame.kd[14] == pytest.approx(6.0)
    assert np.array_equal(frame.kp, before_kp)
    assert np.array_equal(frame.kd, before_kd)


def test_gravity_waist_is_an_explicit_parser_option():
    default = tj.build_parser().parse_args([])
    assert default.gravity_waist is False
    enabled = tj.build_parser().parse_args(["--gravity-ff", "--gravity-waist"])
    assert enabled.gravity_ff is True
    assert enabled.gravity_waist is True


# --------------------------------------------------------------------------
# Trajectory interpolation
# --------------------------------------------------------------------------

def test_trajectory_duration_and_shape():
    traj = _elbow_traj(duration=3.0)
    assert traj.duration == pytest.approx(3.0)
    assert len(traj) == 2
    assert traj.joint_count == 1


def test_trajectory_samples_endpoints():
    traj = _elbow_traj()
    assert traj.sample(-5.0)["left_elbow_joint"] == pytest.approx(0.0)
    assert traj.sample(0.0)["left_elbow_joint"] == pytest.approx(0.0)
    assert traj.sample(99.0)["left_elbow_joint"] == pytest.approx(1.0)


def test_trajectory_linear_midpoint():
    traj = _elbow_traj(duration=2.0)
    assert traj.sample(1.0)["left_elbow_joint"] == pytest.approx(0.5)


def test_trajectory_multi_point_piecewise():
    traj = _traj(
        ["left_elbow_joint"],
        [0.0, 1.0, 2.0],
        [[0.0], [1.0], [0.0]],
    )
    assert traj.sample(0.5)["left_elbow_joint"] == pytest.approx(0.5)
    assert traj.sample(1.5)["left_elbow_joint"] == pytest.approx(0.5)


def test_trajectory_single_point_is_constant():
    traj = _traj(["left_elbow_joint"], [0.0], [[0.7]])
    assert traj.sample(0.0)["left_elbow_joint"] == pytest.approx(0.7)
    assert traj.sample(10.0)["left_elbow_joint"] == pytest.approx(0.7)


def test_hermite_matches_endpoints_when_velocities_present():
    traj = _traj(
        ["left_elbow_joint"],
        [0.0, 2.0],
        [[0.0], [1.0]],
        velocities=[[0.0], [0.0]],
    )
    assert traj.sample(0.0)["left_elbow_joint"] == pytest.approx(0.0)
    assert traj.sample(2.0)["left_elbow_joint"] == pytest.approx(1.0)
    mid = traj.sample(1.0)["left_elbow_joint"]
    assert 0.0 < mid < 1.0


def test_hermite_with_nonzero_velocity_start_is_faster_early():
    traj = _traj(
        ["left_elbow_joint"],
        [0.0, 2.0],
        [[0.0], [1.0]],
        velocities=[[1.0], [0.0]],
    )
    # Starting with a positive velocity overshoots the linear 0.25 at t=0.5.
    assert traj.sample(0.5)["left_elbow_joint"] > 0.25


def test_trajectory_rejects_mismatched_lengths():
    with pytest.raises(ValueError):
        _traj(["a"], [0.0, 1.0], [[0.0]])


def test_trajectory_rejects_decreasing_times():
    with pytest.raises(ValueError):
        _traj(["a"], [1.0, 0.0], [[0.0], [1.0]])


def test_trajectory_rejects_empty():
    with pytest.raises(ValueError):
        tj.Trajectory(joint_names=[], times=np.zeros(0), positions=np.zeros((0, 0)))


def test_subset_keeps_selected_columns():
    traj = _traj(["a", "b"], [0.0, 1.0], [[0.0, 1.0], [2.0, 3.0]])
    sub = traj.subset([1])
    assert sub.joint_names == ["b"]
    assert np.allclose(sub.positions[:, 0], [1.0, 3.0])


# --------------------------------------------------------------------------
# trajectory_msgs conversion
# --------------------------------------------------------------------------

def _fake_point(sec, positions, velocities=()):
    return SimpleNamespace(
        positions=list(positions),
        velocities=list(velocities),
        time_from_start=SimpleNamespace(sec=int(sec), nanosec=int((sec % 1) * 1e9)),
    )


def _fake_msg(names, points):
    return SimpleNamespace(joint_names=list(names), points=list(points))


def test_trajectory_from_joint_trajectory():
    msg = _fake_msg(
        ["left_elbow_joint"],
        [_fake_point(0.0, [0.0]), _fake_point(1.5, [0.8])],
    )
    traj = tj.trajectory_from_joint_trajectory(msg)
    assert traj.joint_names == ["left_elbow_joint"]
    assert traj.duration == pytest.approx(1.5, abs=1e-6)
    assert traj.sample(0.75)["left_elbow_joint"] == pytest.approx(0.4)


def test_trajectory_from_joint_trajectory_keeps_velocities():
    msg = _fake_msg(
        ["left_elbow_joint"],
        [_fake_point(0.0, [0.0], [0.1]), _fake_point(1.0, [0.1], [0.1])],
    )
    assert tj.trajectory_from_joint_trajectory(msg).velocities is not None


def test_trajectory_from_joint_trajectory_drops_missing_velocities():
    msg = _fake_msg(
        ["left_elbow_joint"],
        [_fake_point(0.0, [0.0]), _fake_point(1.0, [0.1])],
    )
    assert tj.trajectory_from_joint_trajectory(msg).velocities is None


def test_trajectory_from_joint_trajectory_rejects_empty():
    with pytest.raises(ValueError):
        tj.trajectory_from_joint_trajectory(_fake_msg([], []))
    with pytest.raises(ValueError):
        tj.trajectory_from_joint_trajectory(_fake_msg(["a"], []))


# --------------------------------------------------------------------------
# Commander state machine
# --------------------------------------------------------------------------

def test_commander_idle_publishes_nothing():
    c = tj.ArmSdkCommander()
    assert c.state == tj.CommandState.IDLE
    assert c.tick(0.0, _null_measured()) is None
    assert not c.is_active


def test_submit_engages_the_weight():
    c = tj.ArmSdkCommander()
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(), now=0.0)
    assert c.state == tj.CommandState.ENGAGING
    frames, t = _advance(c, 0.0, 0.5)
    assert frames
    assert 0.0 < frames[-1].weight < 1.0


def test_weight_reaches_one_and_state_becomes_running():
    c = tj.ArmSdkCommander(weight_rate=0.5)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(), now=0.0)
    frames, t = _advance(c, 0.0, 2.5)
    assert c.state in (tj.CommandState.RUNNING, tj.CommandState.HOLDING)
    assert frames[-1].weight == pytest.approx(1.0)


def test_commander_follows_the_trajectory():
    c = tj.ArmSdkCommander(weight_rate=10.0, max_velocity=10.0)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=1.0, start=0.0, end=0.8), now=0.0)
    _advance(c, 0.0, 1.05)  # engage quickly then run
    frame = c.tick(1.05, _null_measured())
    assert frame is not None
    assert frame.q[18] == pytest.approx(0.8, abs=0.05)  # left elbow index


def test_commander_respects_the_slew_limit():
    c = tj.ArmSdkCommander(weight_rate=100.0, max_velocity=0.2)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=0.01, start=0.0, end=1.0), now=0.0)
    previous = 0.0
    t = 0.0
    step = 0.01
    for _ in range(300):
        frame = c.tick(t, _null_measured())
        t += step
        if frame is None:
            continue
        delta = abs(frame.q[18] - previous)
        assert delta <= 0.2 * step + 1e-6
        previous = frame.q[18]


def test_commander_clamps_targets_to_joint_limits():
    c = tj.ArmSdkCommander(weight_rate=100.0, max_velocity=100.0)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=0.01, start=0.0, end=99.0), now=0.0)
    frames, _ = _advance(c, 0.0, 1.0)
    assert frames[-1].q[18] <= tj.JOINT_LIMITS[18][1]


def test_watchdog_moves_to_holding():
    c = tj.ArmSdkCommander(weight_rate=100.0, trajectory_timeout=0.2)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=0.5), now=0.0)
    _advance(c, 0.0, 2.0)
    assert c.state == tj.CommandState.HOLDING


def test_release_ramps_down_and_returns_to_idle():
    c = tj.ArmSdkCommander(weight_rate=10.0)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(), now=0.0)
    _advance(c, 0.0, 0.5)
    assert c.weight > 0.0
    c.request_release()
    assert c.state == tj.CommandState.RELEASING
    frames, _ = _advance(c, 0.5, 1.0)
    assert c.state == tj.CommandState.IDLE
    assert c.weight == pytest.approx(0.0)
    assert c.tick(1.5, _null_measured()) is None


def test_release_from_idle_is_a_no_op():
    c = tj.ArmSdkCommander()
    c.request_release()
    assert c.state == tj.CommandState.IDLE
    assert c.weight == 0.0


def test_trajectory_without_arm_joints_is_rejected():
    c = tj.ArmSdkCommander()
    c.tick(0.0, _null_measured())
    bad = _traj(["left_knee_joint"], [0.0, 1.0], [[0.0], [1.0]])
    with pytest.raises(ValueError):
        c.submit(bad, now=0.0)


def test_trajectory_is_restricted_to_arm_joints():
    c = tj.ArmSdkCommander()
    c.tick(0.0, _null_measured())
    mixed = _traj(
        ["left_knee_joint", "left_elbow_joint"],
        [0.0, 1.0],
        [[0.0, 0.0], [1.0, 1.0]],
    )
    c.submit(mixed, now=0.0)
    assert c.trajectory.joint_names == ["left_elbow_joint"]


def test_mode_machine_is_echoed_into_the_frame():
    c = tj.ArmSdkCommander()
    c.set_mode_machine(5)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(), now=0.0)
    frames, _ = _advance(c, 0.0, 0.2)
    assert frames[-1].mode_machine == 5


def test_status_reports_state():
    c = tj.ArmSdkCommander()
    status = c.status()
    assert status["state"] == tj.CommandState.IDLE
    assert status["weight"] == 0.0


def test_commander_rejects_bad_parameters():
    with pytest.raises(ValueError):
        tj.ArmSdkCommander(weight_rate=0.0)
    with pytest.raises(ValueError):
        tj.ArmSdkCommander(max_velocity=-1.0)


# --------------------------------------------------------------------------
# Trajectory clock must not start before the arms are ours
# --------------------------------------------------------------------------

def test_trajectory_clock_is_armed_only_after_engage():
    """Regression: the path used to start counting during the weight ramp, so
    the arm skipped its first weight_ramp seconds and slewed to a later point."""
    c = tj.ArmSdkCommander(weight_rate=0.5)  # 2 s to engage
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=3.0), now=0.0)
    assert c.motion_elapsed(0.0) == pytest.approx(0.0)
    assert c.state == tj.CommandState.ENGAGING

    # Still engaging: the path must not have advanced.
    _advance(c, 0.0, 1.5)
    assert c.state == tj.CommandState.ENGAGING
    assert c.motion_elapsed(1.5) == pytest.approx(0.0, abs=1e-9)

    # After the ramp completes the clock is armed.
    _advance(c, 1.5, 1.0)
    assert c.state == tj.CommandState.RUNNING
    assert c.motion_elapsed(3.0) < 1.0  # only just started


def test_path_starts_at_its_first_point_not_midway():
    c = tj.ArmSdkCommander(weight_rate=0.5, max_velocity=10.0)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=2.0, start=0.0, end=1.0), now=0.0)
    _advance(c, 0.0, 2.05)  # engage (2 s) plus a hair
    assert c.state == tj.CommandState.RUNNING
    # Motion has only just begun, so the target is still near the start value.
    assert c._desired[18] < 0.15


def test_engage_hold_does_not_follow_measured_drift():
    """The weight ramp must hold the requested start, not chase the measured
    arm.  Following the measured value let a built-in/gravity drift pull the
    arm_sdk target all the way to the boot pose before the clock even started.
    """
    c = tj.ArmSdkCommander(weight_rate=0.5, max_velocity=10.0)
    measured = _null_measured()
    measured[18] = 0.20
    c.tick(0.0, measured)
    c.submit(_elbow_traj(duration=2.0, start=0.20, end=1.0), now=0.0)
    assert c.state == tj.CommandState.ENGAGING

    drift = _null_measured()
    drift[18] = -0.30  # e.g. the arm is being pulled toward its home pose
    frame = c.tick(0.5, drift)
    assert frame is not None
    assert c.state == tj.CommandState.ENGAGING
    assert frame.q[18] == pytest.approx(0.20)


def test_engage_hold_can_be_replaced_before_the_clock_starts():
    c = tj.ArmSdkCommander(weight_rate=0.5, max_velocity=10.0)
    measured = _null_measured()
    measured[18] = 0.20
    c.tick(0.0, measured)
    c.submit(_elbow_traj(duration=2.0, start=0.20, end=1.0), now=0.0)
    c.tick(0.1, measured)
    # A new goal replaces the path while still ramping.  Its start becomes the
    # new fixed hold pose.
    c.submit(_elbow_traj(duration=2.0, start=0.35, end=1.0), now=0.1)
    drift = _null_measured()
    drift[18] = -0.30
    frame = c.tick(0.3, drift)
    assert c.state == tj.CommandState.ENGAGING
    assert frame.q[18] == pytest.approx(0.35)


def test_request_hold_keeps_authority_and_holds_measured_pose():
    c = tj.ArmSdkCommander(weight_rate=10.0, max_velocity=10.0)
    measured = _null_measured()
    measured[18] = 0.20
    c.tick(0.0, measured)
    c.submit(_elbow_traj(duration=2.0, start=0.20, end=1.0), now=0.0)
    _advance(c, 0.0, 0.2, measured=measured)
    assert c.state == tj.CommandState.RUNNING
    assert c.weight == pytest.approx(1.0)

    drifted = _null_measured()
    drifted[18] = 0.50
    c.set_measured(drifted)
    c.request_hold()
    assert c.state == tj.CommandState.HOLDING
    assert c.weight == pytest.approx(1.0)
    assert c.manual_hold is True
    assert c._desired[18] == pytest.approx(0.50)

    more_drift = _null_measured()
    more_drift[18] = 0.80
    frame = c.tick(0.3, more_drift)
    assert frame is not None
    assert frame.q[18] == pytest.approx(0.50)


def test_request_hold_during_engage_takes_full_weight():
    c = tj.ArmSdkCommander(weight_rate=0.5, max_velocity=10.0)
    measured = _null_measured()
    measured[18] = 0.20
    c.tick(0.0, measured)
    c.submit(_elbow_traj(duration=2.0, start=0.20, end=1.0), now=0.0)
    frame = c.tick(0.2, measured)
    assert frame is not None and 0.0 < c.weight < 1.0

    c.request_hold()
    assert c.state == tj.CommandState.HOLDING
    assert c.weight == pytest.approx(1.0)
    assert c.manual_hold is True
    assert c._target[18] == pytest.approx(0.20)


def test_submit_clears_a_manual_hold_and_resumes():
    c = tj.ArmSdkCommander(weight_rate=10.0, max_velocity=10.0)
    measured = _null_measured()
    measured[18] = 0.20
    c.tick(0.0, measured)
    c.submit(_elbow_traj(duration=2.0, start=0.20, end=1.0), now=0.0)
    _advance(c, 0.0, 0.2, measured=measured)
    c.request_hold()
    assert c.manual_hold is True

    c.submit(_elbow_traj(duration=1.0, start=0.20, end=0.50), now=5.0)
    assert c.manual_hold is False
    assert c.state == tj.CommandState.RUNNING
    assert c._run_start == pytest.approx(5.0)


def test_resubmit_while_running_retimes_from_now():
    c = tj.ArmSdkCommander(weight_rate=100.0)
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=2.0), now=0.0)
    _advance(c, 0.0, 0.5)
    assert c.state == tj.CommandState.RUNNING
    c.submit(_elbow_traj(duration=2.0, start=0.5, end=0.0), now=5.0)
    assert c._run_start == pytest.approx(5.0)
    assert c.motion_elapsed(5.5) == pytest.approx(0.5)


# --------------------------------------------------------------------------
# Resuming from HOLDING (the bug that broke the second goal of a sequence)
# --------------------------------------------------------------------------

def test_submit_while_holding_resumes_running():
    """A goal accepted while HOLDING used to be silently ignored: the FSM stayed
    in HOLDING, kept slewing to the *old* target, and the action reported
    success after the settle timeout without ever moving."""
    c = tj.ArmSdkCommander(weight_rate=100.0, max_velocity=10.0, trajectory_timeout=0.1)
    c.set_measured(_null_measured())
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=0.2, start=0.0, end=0.5), now=0.0)
    _advance(c, 0.0, 0.6)          # run past the path + timeout -> HOLDING
    assert c.state == tj.CommandState.HOLDING

    c.submit(_elbow_traj(duration=1.0, start=0.5, end=0.0), now=10.0)
    assert c.state == tj.CommandState.RUNNING, "HOLDING must resume RUNNING"
    assert c._run_start == pytest.approx(10.0)


def test_resubmitted_path_actually_moves_the_target():
    c = tj.ArmSdkCommander(weight_rate=100.0, max_velocity=10.0, trajectory_timeout=0.1)
    c.set_measured(_null_measured())
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=0.2, start=0.0, end=0.5), now=0.0)
    _advance(c, 0.0, 0.6)
    assert c.state == tj.CommandState.HOLDING
    before = c._desired[18]

    c.submit(_elbow_traj(duration=1.0, start=0.5, end=0.0), now=10.0)
    _advance(c, 10.0, 1.05)
    assert c._desired[18] < before - 0.3, "the new path must be followed"


def test_submit_while_engaging_keeps_the_ramp():
    c = tj.ArmSdkCommander(weight_rate=0.5)   # 2 s ramp
    c.tick(0.0, _null_measured())
    c.submit(_elbow_traj(duration=1.0), now=0.0)
    _advance(c, 0.0, 0.5)
    assert c.state == tj.CommandState.ENGAGING
    c.submit(_elbow_traj(duration=1.0, start=0.0, end=0.2), now=0.5)
    assert c.state == tj.CommandState.ENGAGING, "must not skip the weight ramp"
    assert c._run_start is None, "clock must stay unarmed while ramping"


# --------------------------------------------------------------------------
# Incoming-trajectory guard (protects the RViz Execute button too)
# --------------------------------------------------------------------------

def _measured_from(values, names=None):
    names = names or tj.URDF_JOINT_NAMES
    return dict(zip(names, values))


def test_guard_accepts_a_small_safe_path():
    measured = _measured_from(np.zeros(29))
    traj = _traj(["left_elbow_joint"], [0.0, 1.0], [[0.0], [0.1]])
    info = tj.validate_incoming_trajectory(traj, measured)
    assert info["peak_excursion"] == pytest.approx(0.1)
    assert info["start_deviation"] == pytest.approx(0.0)


def test_guard_rejects_a_stale_start():
    measured = _measured_from(np.zeros(29))
    traj = _traj(["left_elbow_joint"], [0.0, 1.0], [[0.5], [0.6]])
    with pytest.raises(ValueError, match="starts"):
        tj.validate_incoming_trajectory(traj, measured)


def test_guard_rejects_too_much_travel():
    """A 1.5 rad swing is exactly what a careless RViz drag produces."""
    measured = _measured_from(np.zeros(29))
    traj = _traj(["left_elbow_joint"], [0.0, 2.0, 4.0], [[0.0], [1.5], [1.5]])
    with pytest.raises(ValueError, match="would travel"):
        tj.validate_incoming_trajectory(traj, measured)


def test_guard_excursion_limit_is_configurable():
    measured = _measured_from(np.zeros(29))
    traj = _traj(["left_elbow_joint"], [0.0, 4.0], [[0.0], [1.5]])
    # 1.5 rad over 4 s is slow enough, but far.
    tj.validate_incoming_trajectory(traj, measured, max_excursion=2.0)
    with pytest.raises(ValueError):
        tj.validate_incoming_trajectory(traj, measured, max_excursion=1.0)


def test_guard_rejects_a_fast_path():
    measured = _measured_from(np.zeros(29))
    traj = _traj(["left_elbow_joint"], [0.0, 0.1], [[0.0], [0.1]])  # 1 rad/s
    with pytest.raises(ValueError, match="velocity"):
        tj.validate_incoming_trajectory(traj, measured, max_velocity=0.5)


def test_guard_rejects_when_nothing_is_measured():
    traj = _traj(["left_elbow_joint"], [0.0, 1.0], [[0.0], [0.1]])
    with pytest.raises(ValueError, match="no measured"):
        tj.validate_incoming_trajectory(traj, {})


def test_guard_rejects_an_empty_joint_list():
    traj = _traj(["left_elbow_joint"], [0.0, 1.0], [[0.0], [0.0]])
    traj.joint_names = []
    with pytest.raises(ValueError):
        tj.validate_incoming_trajectory(traj, _measured_from(np.zeros(29)))


# --------------------------------------------------------------------------
# Fresh-handover hard gate (I-23)
# --------------------------------------------------------------------------

def _rest_measured():
    measured = _null_measured()
    for idx, value in tj.DEFAULT_HANDOVER_REST_Q.items():
        measured[idx] = value
    return measured


def test_fresh_handover_gate_accepts_the_rest_pose():
    assert tj.handover_rest_violation(
        _rest_measured(), tj.arm_sdk_joints(29)
    ) is None


def test_fresh_handover_gate_rejects_a_lifted_arm():
    measured = _rest_measured()
    measured[25] += 0.29  # right elbow lifted, as in the 2026-12-17 I-23 test
    violation = tj.handover_rest_violation(measured, tj.arm_sdk_joints(29))
    assert violation is not None
    assert violation[0] == 25
    assert violation[1] == pytest.approx(0.29)


def test_fresh_handover_gate_checks_both_arms_and_waist():
    measured = _rest_measured()
    measured[19] += 0.15  # left wrist roll
    violation = tj.handover_rest_violation(measured, tj.arm_sdk_joints(29))
    assert violation is not None and violation[0] == 19

    measured = _rest_measured()
    measured[14] -= 0.15  # waist pitch
    violation = tj.handover_rest_violation(measured, tj.arm_sdk_joints(29))
    assert violation is not None and violation[0] == 14


def test_fresh_handover_gate_tolerance_is_configurable():
    measured = _rest_measured()
    measured[25] -= 0.09
    assert tj.handover_rest_violation(
        measured, tj.arm_sdk_joints(29), tolerance=0.10
    ) is None
    violation = tj.handover_rest_violation(
        measured, tj.arm_sdk_joints(29), tolerance=0.08
    )
    assert violation is not None and violation[0] == 25
