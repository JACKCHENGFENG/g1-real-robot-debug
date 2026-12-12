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
