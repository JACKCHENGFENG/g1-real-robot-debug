"""Tests for the I-47 open-hand descent retraction offsets."""

from __future__ import annotations

import pytest

from g1_moveit.grasp_offsets import (
    APPROACH_STAGING_BACK_M,
    APPROACH_STAGING_RIGHT_M,
    APPROACH_STAGING_UP_M,
    FORWARD_BRANCH_SHOULDER_YAW_WEIGHT,
    FORWARD_BRANCH_WRIST_ROLL_WEIGHT,
    MAX_DESCENT_RETRACT_X_M,
    MAX_PRE_GRASP_RETRACT_X_M,
    MAX_TARGET_RETRACT_X_M,
    approach_staging_target,
    descent_retract_targets,
    forward_branch_comfort,
    resolve_descent_retract,
    resolve_retractions,
    retracted_targets,
)


def test_zero_offsets_keep_the_previous_targets():
    grasp, pre = retracted_targets([0.4106, -0.0573, 0.0616], 0.25)
    assert grasp.tolist() == pytest.approx([0.4106, -0.0573, 0.0616])
    assert pre.tolist() == pytest.approx([0.4106, -0.0573, 0.3116])


def test_target_retraction_defaults_to_a_vertical_descent():
    target, pre_retract = resolve_retractions(0.020)
    assert (target, pre_retract) == (0.020, 0.020)
    grasp, pre = retracted_targets(
        [0.4106, -0.0573, 0.0616], 0.25, target_retract_x=0.020
    )
    assert grasp.tolist() == pytest.approx([0.3906, -0.0573, 0.0616])
    assert pre.tolist() == pytest.approx([0.3906, -0.0573, 0.3116])


def test_pre_grasp_can_be_retracted_further_for_a_diagonal_descent():
    grasp, pre = retracted_targets(
        [0.4106, -0.0573, 0.0616],
        0.25,
        target_retract_x=0.020,
        pre_grasp_retract_x=0.050,
    )
    assert grasp.tolist() == pytest.approx([0.3906, -0.0573, 0.0616])
    assert pre.tolist() == pytest.approx([0.3606, -0.0573, 0.3116])


def test_retraction_is_bounded_and_never_moves_closer_to_the_bottle():
    for bad_target in (-0.001, MAX_TARGET_RETRACT_X_M + 0.001, float("nan")):
        with pytest.raises(ValueError):
            resolve_retractions(bad_target)
    for bad_pre in (-0.001, MAX_PRE_GRASP_RETRACT_X_M + 0.001, float("inf")):
        with pytest.raises(ValueError):
            resolve_retractions(0.0, bad_pre)
    # A pre-grasp closer to the bottle than the grasp pose is rejected.
    with pytest.raises(ValueError):
        resolve_retractions(0.030, 0.020)


def test_invalid_pre_grasp_height_is_rejected():
    with pytest.raises(ValueError):
        retracted_targets([0.4, 0.0, 0.06], 0.0)


def test_descent_retraction_keeps_grasp_target_unretracted():
    grasp, pre, waypoint = descent_retract_targets([0.42, -0.05, 0.06], 0.25, 0.04)
    assert grasp.tolist() == pytest.approx([0.42, -0.05, 0.06])
    assert pre.tolist() == pytest.approx([0.38, -0.05, 0.31])
    assert waypoint.tolist() == pytest.approx([0.38, -0.05, 0.06])
    # The waypoint is directly below the pre-grasp (vertical descent), and
    # the final forward move is back to the un-retracted grasp target.
    assert waypoint[0] == pytest.approx(pre[0])
    assert waypoint[2] == pytest.approx(grasp[2])


def test_descent_retraction_is_bounded_and_mutually_exclusive():
    assert resolve_descent_retract(0.0) == 0.0
    assert resolve_descent_retract(0.04) == 0.04
    for bad in (-0.001, MAX_DESCENT_RETRACT_X_M + 0.001, float("nan")):
        with pytest.raises(ValueError):
            resolve_descent_retract(bad)
    with pytest.raises(ValueError, match="mutually exclusive"):
        resolve_descent_retract(0.04, target_retract_x=0.02)
    with pytest.raises(ValueError, match="mutually exclusive"):
        resolve_descent_retract(0.04, pre_grasp_retract_x=0.05)


def test_approach_staging_is_high_right_and_behind_the_pre_grasp():
    pre = [0.365, -0.069, 0.316]
    stage = approach_staging_target(pre)
    assert stage.tolist() == pytest.approx([
        pre[0] - APPROACH_STAGING_BACK_M,
        pre[1] - APPROACH_STAGING_RIGHT_M,
        pre[2] + APPROACH_STAGING_UP_M,
    ])
    # Right (pelvis -y), up, and back: the hand rises on the robot's right
    # before moving over the table at height.
    assert stage[0] < pre[0]
    assert stage[1] < pre[1]
    assert stage[2] > pre[2]


def test_forward_branch_comfort_keeps_the_wrist_branch_of_q_g():
    """I-62: the 2026-12-23 planner picked a wrist-flipped pre-grasp.

    The candidate list and margins are the actual 2026-12-23 values.  The
    initial q_g IK (seeded from the 2026-12-15 source plan) had wrist roll
    +1.449 and shoulder yaw +1.170.  The old shoulder-roll-only score gave the
    flipped random_55 branch 0.426 and the successful-family random_34 branch
    0.400.  The continuity terms must reverse that ordering.
    """
    q_g = [-1.033, -0.197, 1.170, 0.910, 1.449, 0.108, -0.596]
    current_arm = [0.2944, -0.1993, 0.0307, 0.9826, -0.2107, 0.0402, -0.0015]
    flipped = [-1.383, 0.025, -0.785, 0.415, -1.322, 1.143, 0.920]
    continuous = [-1.258, -0.833, 0.514, 0.480, 1.446, 1.013, -0.546]

    old_flipped = 0.471 - 0.20 * abs(flipped[1] - current_arm[1])
    old_continuous = 0.527 - 0.20 * abs(continuous[1] - current_arm[1])
    assert old_flipped > old_continuous  # what the old score did

    new_flipped = forward_branch_comfort(0.471, flipped, current_arm, q_g)
    new_continuous = forward_branch_comfort(0.527, continuous, current_arm, q_g)
    assert new_continuous > new_flipped
    assert new_continuous > 0.3
    assert new_flipped < 0.0
    # The discontinuity is dominated by the wrist-roll flip.
    assert new_flipped == pytest.approx(
        0.471
        - 0.20 * abs(flipped[1] - current_arm[1])
        - FORWARD_BRANCH_WRIST_ROLL_WEIGHT * abs(flipped[4] - q_g[4])
        - FORWARD_BRANCH_SHOULDER_YAW_WEIGHT * abs(flipped[2] - q_g[2])
    )


def test_forward_branch_comfort_requires_seven_dof_vectors():
    with pytest.raises(ValueError):
        forward_branch_comfort(0.4, [0.0] * 6, [0.0] * 7, [0.0] * 7)
    with pytest.raises(ValueError):
        forward_branch_comfort(0.4, [0.0] * 7, [0.0] * 7, [0.0] * 6)
