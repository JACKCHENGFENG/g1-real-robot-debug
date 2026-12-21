"""Tests for the I-47 open-hand descent retraction offsets."""

from __future__ import annotations

import pytest

from g1_moveit.grasp_offsets import (
    APPROACH_STAGING_BACK_M,
    APPROACH_STAGING_RIGHT_M,
    APPROACH_STAGING_UP_M,
    MAX_DESCENT_RETRACT_X_M,
    MAX_PRE_GRASP_RETRACT_X_M,
    MAX_TARGET_RETRACT_X_M,
    approach_staging_target,
    descent_retract_targets,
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
