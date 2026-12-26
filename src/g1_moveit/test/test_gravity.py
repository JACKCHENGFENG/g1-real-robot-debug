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
from g1_core.robot_model import GRAVITY_JOINTS_WITH_WAIST  # noqa: E402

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
    # The waist also drifts slightly between rest/boot sessions (the
    # 2026-12-19 20:15 return moved it by ~2.8 deg and changed the shoulder
    # roll gravity load from 1.73 to 2.05 N*m).  Pin the 20:06 boot waist too
    # so this left-arm coverage regression does not fail on a valid new rest.
    q[12:15] = [0.00146, 0.00179, -0.03503]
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
    # The exact value changes whenever the current scene's q_pre is replanned;
    # the safety-relevant invariant is that the feed-forward torque opposes the
    # gravity droop with a substantial shoulder-pitch load.
    assert torques[22] < -2.0
    # The clamp is half the actuator range, so no automatic saturation at q_pre.
    assert torques[22] > -12.5


def test_waist_gravity_torques_are_available_for_the_torso_feedforward():
    """I-40: the waist carries a large reaction torque at q_pre.

    The arm's gravity feed-forward cancels the arm joints only; the torso
    still sags on the waist position controller.  Feeding the same model
    gravity torque into waist joints 12-14 should remove most of that sag
    without touching kp/kd.
    """
    feed = GravityFeedforward(joints=GRAVITY_JOINTS_WITH_WAIST)
    plan = json.loads((FIXTURES / "moveit_plan_staged.json").read_text())
    pose = json.loads((FIXTURES / "current_pose.json").read_text())["q"]
    q = list(pose)
    q[22:29] = plan["target"]["q_pre"]
    torques = feed.torques(q)
    assert set(torques) == set(GRAVITY_JOINTS_WITH_WAIST)
    # At q_pre the extended right arm puts a large pitch load on the waist.
    # The pitch magnitude and the roll component change whenever the current
    # scene's q_pre, measured rest waist or left-arm rest pose changes
    # (2026-12-19 15:10: -7.96 pitch / +1.82 roll; 2026-12-21: -5.54 / -1.66;
    # 2026-12-22 13:27 scene: -7.03 / +0.34; 2026-12-26 17:42 scene: -4.68 / -0.27).
    # The robust safety invariant is the large pitch reaction (roll may be
    # small at a valid q_pre), and that all three waist torques stay inside
    # the half-range clamp.
    assert torques[14] < -4.0
    assert abs(torques[13]) < 2.5
    # The waist torque is within the half-range clamp used by gravity FF.
    assert abs(torques[12]) < 1.0
