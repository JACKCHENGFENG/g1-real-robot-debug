"""Unit tests for the parts of ``hand_bridge`` that do not need a robot.

The ROS wrapper is thin on purpose: clamping, slewing and the stall test are
plain functions so they can be checked here. Everything that actually touches
``/dex3/*/cmd`` has to be verified on the hardware.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from g1_moveit import hand_bridge as hb
from g1_moveit import model

WORKSPACE = Path(__file__).resolve().parents[3]
URDF = WORKSPACE / "third_party/unitree_ros/robots/g1_description" / model.HAND_URDF


def test_mode_bits_follow_the_vendor_layout():
    # low 4 bits = motor id, bits 4-6 = status (1 = enabled), bit 7 = timeout
    assert hb.mode_bits(0) == 0x10
    assert hb.mode_bits(6) == 0x16
    assert hb.mode_bits(3, status=0) == 0x03
    assert hb.mode_bits(2, timeout=1) == 0x92
    assert all(hb.mode_bits(i) <= 0xFF for i in range(7))


def test_clamp_pins_values_to_the_urdf_limits():
    for side in hb.SIDES:
        assert hb.clamp(hb.OPEN[side], side) == hb.OPEN[side]
        assert hb.clamp((99.0,) * 7, side) == tuple(hi for _, hi in hb.LIMITS[side])
        assert hb.clamp((-99.0,) * 7, side) == tuple(lo for lo, _ in hb.LIMITS[side])
        # the resting closed pose must be reachable, not clipped
        assert hb.clamp(hb.CLOSED[side], side) == pytest.approx(hb.CLOSED[side])


def test_right_hand_limits_mirror_the_left():
    for (lo_l, hi_l), (lo_r, hi_r) in zip(hb.LIMITS["left"], hb.LIMITS["right"]):
        assert lo_r == pytest.approx(-hi_l, abs=1e-9)
        assert hi_r == pytest.approx(-lo_l, abs=1e-9)


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_limits_and_joint_names_match_the_urdf():
    root = ET.fromstring(model.load_robot_description(URDF))
    joints = {j.get("name"): j for j in root.findall("joint")}
    for side in hb.SIDES:
        for i, name in enumerate(hb.JOINT_NAMES[side]):
            limit = joints[name].find("limit")
            lo, hi = hb.LIMITS[side][i]
            assert float(limit.get("lower")) == pytest.approx(lo, abs=1e-9)
            assert float(limit.get("upper")) == pytest.approx(hi, abs=1e-9)


def test_slew_moves_toward_the_target_without_overshooting():
    out = hb.slew((0.0, 0.0), (1.0, -1.0), 0.25)
    assert out == pytest.approx((0.25, -0.25))
    # a joint already within one step lands exactly on target
    assert hb.slew((0.9, -0.9), (1.0, -1.0), 0.25) == (1.0, -1.0)
    # repeated application converges and stays there
    q, target, steps = (0.0,), (1.5,), 0
    while q != target:
        q = hb.slew(q, target, 0.2)
        steps += 1
        assert steps < 100
    assert q == target == (1.5,)


def test_slew_rejects_a_non_positive_step():
    with pytest.raises(ValueError):
        hb.slew((0.0,), (1.0,), 0.0)


def test_stall_needs_both_a_large_error_and_no_motion():
    err_q = (0.30, 0.0)
    assert hb.stalled((1.3, 0.0), (1.0, 0.0), (0.0, 0.0), 0.2, 0.1)
    # still moving: not a stall, even though the error is large
    assert not hb.stalled((1.3, 0.0), (1.0, 0.0), (0.4, 0.0), 0.2, 0.1)
    # close enough to the command: nothing is blocking it
    assert not hb.stalled((1.05, 0.0), (1.0, 0.0), (0.0, 0.0), 0.2, 0.1)
    assert err_q  # keep the fixture obvious


def test_open_is_inside_the_limits():
    for side in hb.SIDES:
        assert hb.clamp(hb.OPEN[side], side) == hb.OPEN[side]


def test_settled_never_fires_before_the_ramp_finishes():
    """Regression: on the first tick commanded == measured, so err is 0.

    An err-only completion test ended every motion in 1 ms without moving, which
    is exactly what happened on the robot the first time this ran.
    """
    assert not hb.settled(
        at_target=False, err=0.0, speed=0.0,
        settle_error=0.06, stall_velocity=0.1, still_for=0.0, still_time=0.3,
    )
    assert not hb.settled(
        at_target=False, err=0.0, speed=0.0,
        settle_error=0.06, stall_velocity=0.1, still_for=99.0, still_time=0.3,
    )


def test_settled_when_the_target_is_reached():
    assert hb.settled(
        at_target=True, err=0.01, speed=0.0,
        settle_error=0.06, stall_velocity=0.1, still_for=0.0, still_time=0.3,
    )


def test_settled_waits_out_a_steady_state_error():
    # kp=1.5 leaves ~0.15 rad on the thumb: the motion is over only once the
    # fingers have been still for still_time.
    kw = dict(at_target=True, err=0.15, speed=0.02,
              settle_error=0.06, stall_velocity=0.1, still_time=0.3)
    assert not hb.settled(still_for=0.0, **kw)
    assert not hb.settled(still_for=0.29, **kw)
    assert hb.settled(still_for=0.31, **kw)
    # still moving: not finished, however long it has been at the target
    assert not hb.settled(at_target=True, err=0.15, speed=0.5,
                          settle_error=0.06, stall_velocity=0.1,
                          still_for=5.0, still_time=0.3)


def test_motor_faults_accepts_a_healthy_hand():
    modes = (1,) * len(hb.FINGERS)
    motorstates = (0,) * len(hb.FINGERS)
    assert hb.motor_faults(modes, motorstates) == ()
    assert hb.format_motor_faults(()) == "none"


def test_motor_faults_reports_disabled_and_faulted_motors():
    # Reproduces the 2026-12-21 right hand: only thumb_2 dropped out.
    modes = [1] * len(hb.FINGERS)
    motorstates = [0] * len(hb.FINGERS)
    modes[2] = 0
    motorstates[2] = 512
    faults = hb.motor_faults(modes, motorstates)
    assert len(faults) == 1
    fault = faults[0]
    assert fault.index == 2
    assert fault.name == "thumb_2"
    assert fault.mode == 0
    assert fault.motorstate == 512
    assert hb.format_motor_faults(faults) == (
        "thumb_2 (index 2) mode=0 motorstate=512"
    )

    # mode=1 with a non-zero motorstate is a fault too.
    modes[2] = 1
    motorstates[2] = 1
    assert [f.name for f in hb.motor_faults(modes, motorstates)] == ["thumb_2"]


def test_motor_faults_rejects_a_state_with_the_wrong_number_of_motors():
    with pytest.raises(ValueError, match="expected 7 hand motors"):
        hb.motor_faults([1] * 6, [0] * 6)
    with pytest.raises(ValueError, match="expected 7 hand motors"):
        hb.motor_faults([1] * 7, [0] * 6)


def test_close_velocity_default_is_gentler_than_opening():
    """I-57: closing defaults to 0.5 rad/s; opening stays at 1.0 rad/s."""
    import inspect

    source = inspect.getsource(hb._ros_main)
    assert 'declare_parameter("max_velocity", 1.0)' in source
    assert 'declare_parameter("close_velocity", 0.5)' in source
    assert 'self.close_velocity if request.data else self.max_velocity' in source
    # I-58: contact-limited lead and backed-off hold preload.
    assert 'declare_parameter("close_max_lead", 0.35)' in source
    assert 'declare_parameter("grasp_hold_preload", 0.25)' in source
    # I-64: staged close holds the thumb back while the fingers close first.
    # Dynamic typing accepts a manual launch with -p close_thumb_delay:=1
    # (INTEGER) instead of dying on the DOUBLE declaration.
    assert (
        'declare_parameter("close_thumb_delay", 0.0, '
        "ParameterDescriptor(dynamic_typing=True))"
    ) in source


def test_stage_close_holds_the_thumb_until_its_delay():
    target = hb.CLOSED["right"]
    # 0.4 s into a close with a 0.8 s thumb delay: fingers moved, thumb held.
    cmd = hb.stage_close_command(
        (0.0,) * 7, target, 0.5, 0.1, elapsed_s=0.4, thumb_delay_s=0.8
    )
    assert cmd[:3] == pytest.approx((0.0, 0.0, 0.0))
    assert all(abs(cmd[i]) > 0.0 for i in (3, 4, 5, 6))
    # Once the delay has passed the thumb follows the same slew.
    cmd = hb.stage_close_command(
        (0.0,) * 7, target, 0.5, 0.1, elapsed_s=0.9, thumb_delay_s=0.8
    )
    assert all(abs(cmd[i]) > 0.0 for i in range(7))
    # Delay zero keeps the original simultaneous close.
    cmd = hb.stage_close_command(
        (0.0,) * 7, target, 0.5, 0.1, elapsed_s=0.0, thumb_delay_s=0.0
    )
    assert all(abs(cmd[i]) > 0.0 for i in range(7))


def test_close_stage_pending_rejects_a_negative_delay():
    assert hb.close_stage_pending(0.4, 0.8)
    assert not hb.close_stage_pending(0.8, 0.8)
    assert not hb.close_stage_pending(0.0, 0.0)
    assert hb.close_stage_pending(1.9, hb.MAX_CLOSE_THUMB_DELAY_S)
    with pytest.raises(ValueError):
        hb.close_stage_pending(0.1, hb.MAX_CLOSE_THUMB_DELAY_S + 0.01)
    with pytest.raises(ValueError):
        hb.close_stage_pending(0.0, -0.1)
    with pytest.raises(ValueError):
        hb.close_stage_pending(0.0, float("nan"))


def test_grip_succeeded_never_counts_a_hand_fault_or_timeout():
    assert hb.grip_succeeded("grasped: fingers stalled 0.42 rad short")
    assert hb.grip_succeeded(
        "grasped: fingers stalled 0.35 rad short of the closed pose; "
        "backing off to contact + 0.25 rad preload"
    )
    assert hb.grip_succeeded("closed without contact (err 0.06 rad)")
    assert hb.grip_succeeded("open (err 0.15 rad)")
    # release-hand: opening is allowed with a pre-existing fault, but the
    # message still carries the fault.
    assert hb.grip_succeeded(
        "open (err 0.15 rad); hand fault present: "
        "thumb_2 (index 2) mode=0 motorstate=512"
    )
    assert not hb.grip_succeeded(
        "hand fault: thumb_2 (index 2) mode=0 motorstate=512"
    )
    assert not hb.grip_succeeded(
        "hand fault: thumb_2 (index 2) mode=0 motorstate=512; "
        "closed the remaining fingers (err 1.47 rad)"
    )
    assert not hb.grip_succeeded("timeout after 8.0s (err 0.20 rad)")
    assert not hb.grip_succeeded("")


def test_limit_lead_caps_the_command_ahead_of_a_blocked_finger():
    side = "right"
    measured = (0.0, 0.0, -0.616, 0.506, 0.835, 0.646, 0.937)
    target = hb.CLOSED["right"]
    commanded = tuple(target)  # full closed target after a long ramp
    limited = hb.limit_lead(commanded, measured, 0.35, side)
    for actual, limited_value, wanted in zip(measured, limited, target):
        if abs(wanted - actual) <= 0.35:
            expected = wanted
        else:
            expected = actual + 0.35 * (1.0 if wanted > actual else -1.0)
        assert limited_value == pytest.approx(expected, abs=1e-6)
    # A command already within the lead is left untouched.
    close_cmd = tuple(m + 0.10 for m in measured)
    assert hb.limit_lead(close_cmd, measured, 0.35, side) == pytest.approx(
        close_cmd
    )
    with pytest.raises(ValueError, match="max_lead"):
        hb.limit_lead(commanded, measured, -0.1, side)
    with pytest.raises(ValueError, match="expected 7 joints"):
        hb.limit_lead(commanded[:6], measured, 0.35, side)


def test_grasp_hold_command_backs_off_to_contact_plus_preload():
    measured = (0.0, 0.0, -0.616, 0.506, 0.835, 0.646, 0.937)
    target = hb.CLOSED["right"]
    hold = hb.grasp_hold_command(measured, target, 0.25, "right")
    for actual, held, wanted in zip(measured, hold, target):
        if abs(wanted - actual) <= 0.25:
            expected = wanted
        else:
            expected = actual + 0.25 * (1.0 if wanted > actual else -1.0)
        assert held == pytest.approx(expected, abs=1e-6)
    # A joint already within the preload goes to the target exactly.
    near = tuple(t - 0.05 if t != 0 else t for t in target)
    assert hb.grasp_hold_command(near, target, 0.25, "right") == pytest.approx(
        target
    )
    # Zero preload relaxes to the measured pose.
    assert hb.grasp_hold_command(measured, target, 0.0, "right") == pytest.approx(
        measured
    )
    with pytest.raises(ValueError, match="preload"):
        hb.grasp_hold_command(measured, target, -0.1, "right")
