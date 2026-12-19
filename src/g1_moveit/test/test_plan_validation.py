"""Pure plan-segment validation shared by the static and live runners."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from g1_moveit import arm_messages
from g1_moveit.plan_validation import (
    PlanRejected,
    SegmentLimits,
    excursion_from_start,
    excursion_vs_measured,
    max_state_deviation,
    validate_arm_segment,
    validate_plan,
)

NAME = "right_elbow_joint"


def _point(t, value):
    return SimpleNamespace(
        positions=[float(value)],
        time_from_start=SimpleNamespace(
            sec=int(t), nanosec=int(round((t - int(t)) * 1e9))
        ),
    )


def _msg(values, times):
    return SimpleNamespace(
        joint_names=[NAME],
        points=[_point(t, value) for t, value in zip(times, values)],
    )


def _limits(**overrides):
    values = dict(
        max_velocity_rad_s=0.6,
        max_duration_s=20.0,
        start_tolerance_rad=0.05,
        max_excursion_rad=0.45,
    )
    values.update(overrides)
    return SegmentLimits(**values)


def test_validate_plan_is_ros_free_and_still_checks_the_joint_set():
    msg = _msg([0.5, 0.55], [0.0, 1.0])
    info = validate_plan(msg, {NAME: 0.5})
    assert info["points"] == 2
    assert info["duration"] == pytest.approx(1.0)
    with pytest.raises(PlanRejected, match="outside /arm_sdk"):
        validate_plan(
            SimpleNamespace(
                joint_names=["left_knee_joint"],
                points=[_point(0.0, 0.0), _point(1.0, 0.1)],
            ),
            {"left_knee_joint": 0.0},
        )


def test_measured_and_start_excursion_modes_preserve_their_old_meaning():
    msg = _msg([0.5, 0.6, 0.65], [0.0, 0.5, 1.0])
    measured = {NAME: 0.48}
    measured_excursion, measured_joint = excursion_vs_measured(msg, measured)
    start_excursion, start_joint = excursion_from_start(msg)
    assert measured_excursion == pytest.approx(0.17)
    assert measured_joint == NAME
    assert start_excursion == pytest.approx(0.15)
    assert start_joint == NAME

    measured_info = validate_arm_segment(
        msg, measured, _limits(max_excursion_rad=0.20),
        excursion_reference="measured",
    )
    assert measured_info["excursion_rad"] == pytest.approx(0.17)
    start_info = validate_arm_segment(
        msg, measured, _limits(max_excursion_rad=0.20),
        excursion_reference="start",
    )
    assert start_info["excursion_rad"] == pytest.approx(0.15)


def test_segment_excursion_limit_is_enforced_before_execution():
    msg = _msg([0.5, 0.75, 1.0], [0.0, 0.5, 1.0])
    with pytest.raises(PlanRejected, match="local limit"):
        validate_arm_segment(
            msg, {NAME: 0.5}, _limits(max_excursion_rad=0.45),
            label="approach_1", excursion_reference="start",
        )
    with pytest.raises(PlanRejected, match="local limit"):
        validate_arm_segment(
            msg, {NAME: 0.5}, _limits(max_excursion_rad=0.45),
            label="approach_1", excursion_reference="measured",
        )


def test_segment_limits_reject_invalid_inputs():
    with pytest.raises(ValueError, match="> 0"):
        validate_arm_segment(
            _msg([0.5, 0.6], [0.0, 1.0]), {NAME: 0.5},
            _limits(max_velocity_rad_s=0.0),
        )
    with pytest.raises(ValueError, match="excursion_reference"):
        validate_arm_segment(
            _msg([0.5, 0.6], [0.0, 1.0]), {NAME: 0.5},
            _limits(), excursion_reference="bogus",
        )


def test_state_deviation_helper_reports_missing_joint_values():
    deviation, joint = max_state_deviation(
        {"a": 0.0, "b": 0.2}, ["a", "b"], [0.0, 0.1]
    )
    assert deviation == pytest.approx(0.1)
    assert joint == "b"
    with pytest.raises(ValueError, match="no live value"):
        max_state_deviation({"a": 0.0}, ["a", "b"], [0.0, 0.0])


def test_message_helpers_accept_real_message_shapes_without_importing_runner():
    point = SimpleNamespace(positions=[1.0, 2.0])
    assert arm_messages.point_positions(point) == [1.0, 2.0]
    assert arm_messages.point_positions([3.0, 4.0]) == [3.0, 4.0]
    assert arm_messages.feedback_errors(
        SimpleNamespace(joint_names=[NAME], error=SimpleNamespace(positions=[0.1])),
        [NAME],
    ) == {NAME: 0.1}
