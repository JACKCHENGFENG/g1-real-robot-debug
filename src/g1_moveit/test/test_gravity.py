"""Gravity feed-forward against Unitree's MJCF.

Skipped when MuJoCo or the checked-out MJCF is unavailable.  The expected
torque is the one the simulator used at the same pose (the URDF-translated and
pre-generated models agree to a few mN*m).
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

pytest.importorskip("mujoco", reason="MuJoCo not installed")

from g1_moveit.gravity import (  # noqa: E402
    BOTH_ARMS,
    LEFT_ARM,
    GravityFeedforward,
    default_gravity_xml,
)

WORKSPACE = Path(__file__).resolve().parents[3]
FIXTURES = WORKSPACE / "tools" / "fixtures"


def test_gravity_model_can_be_loaded():
    assert default_gravity_xml().is_file()
    feed = GravityFeedforward()
    assert feed.joints == BOTH_ARMS


def test_gravity_torque_at_the_measured_rest_pose_is_bounded():
    feed = GravityFeedforward()
    # The measured rest pose from the current fixture.
    pose = json.loads((FIXTURES / "current_pose.json").read_text())["q"]
    torques = feed.torques(pose)
    assert set(torques) == set(BOTH_ARMS)
    assert all(abs(v) < 5.0 for v in torques.values())
    assert max(abs(v) for v in torques.values()) > 0.5


def test_left_arm_gravity_torques_are_included():
    """The left arm is now fed forward too, not only the right arm."""
    feed = GravityFeedforward()
    pose = json.loads((FIXTURES / "current_pose.json").read_text())["q"]
    q = list(pose)
    # Fixed 20:06 boot left-arm pose.  Do not take it from the live plan
    # fixture: a later plan may have been generated from a different left-arm
    # resting pose (the 21:19 plan's left arm was already slightly different).
    q[15:22] = [0.2919, 0.2057, -0.0219, 0.9825, 0.0657, 0.0521, -0.0076]
    torques = feed.torques(q)
    assert set(LEFT_ARM).issubset(torques)
    # At the boot left-arm pose the shoulder roll / elbow gravity loads are
    # clearly non-zero, and the shoulder-roll sign mirrors the right arm.
    assert torques[16] == pytest.approx(1.78, abs=0.2)
    assert torques[18] == pytest.approx(-0.93, abs=0.15)


def test_gravity_torque_compensates_the_model_droop_direction():
    """The shoulder-pitch gravity torque is negative at the pre-grasp pose.

    With kp=60 the measured arm droops a little; the feed-forward torque must
    point the other way.  The sign is the safety-relevant part.
    """
    feed = GravityFeedforward()
    plan = json.loads((FIXTURES / "moveit_plan_staged.json").read_text())
    pose = json.loads((FIXTURES / "current_pose.json").read_text())["q"]
    q = list(pose)
    q[22:29] = plan["target"]["q_pre"]
    torques = feed.torques(q)
    assert torques[22] == pytest.approx(-6.65, abs=0.5)
    # The clamp is half the actuator range, so no automatic saturation at q_pre.
    assert torques[22] > -12.5
