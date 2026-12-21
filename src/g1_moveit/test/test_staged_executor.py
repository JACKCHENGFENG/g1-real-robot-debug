"""Pure tests for the saved-plan step selection and reverse path."""

from __future__ import annotations

import pytest

from g1_moveit import staged_executor as se


def _points(start, end, duration=1.0):
    return [
        {"t": 0.0, "q": [start]},
        {"t": duration, "q": [end]},
    ]


def _plan():
    return {
        "joint_names": ["right_elbow_joint"],
        "stages": [
            {
                "name": "approach_closed",
                "segments": [
                    {"name": "approach_1", "points": _points(0.0, 0.1)},
                    {"name": "approach_2", "points": _points(0.1, 0.2)},
                ],
            },
            {
                "name": "descend_open",
                "segments": [
                    {"name": "descend_1", "points": _points(0.2, 0.3)},
                ],
            },
        ],
        "hand_actions": [
            {"after": "approach_closed", "side": "right", "action": "open"},
            {"after": "descend_open", "side": "right", "action": "close"},
        ],
    }


def test_steps_keep_hand_actions_between_stages():
    steps = se.build_steps(_plan())
    assert [s["name"] for s in steps] == [
        "approach_1", "approach_2",
        "hand_right_open_after_approach_closed",
        "descend_1",
        "hand_right_close_after_descend_open",
    ]
    assert [s["kind"] for s in steps] == ["arm", "arm", "hand", "arm", "hand"]


def test_selection_through_is_a_prefix():
    steps = se.build_steps(_plan())
    selected = se.select_steps(steps, all_steps=False, through="approach_2")
    assert [s["name"] for s in selected] == ["approach_1", "approach_2"]
    assert se.select_steps(steps, all_steps=True, through=None) == steps
    with pytest.raises(ValueError, match="unknown step"):
        se.select_steps(steps, all_steps=False, through="nope")
    with pytest.raises(ValueError, match="exactly one"):
        se.select_steps(steps, all_steps=True, through="approach_1")


def test_reverse_points_flips_pose_and_retimes():
    points = [
        {"t": 0.0, "q": [0.0]},
        {"t": 0.5, "q": [0.25]},
        {"t": 1.0, "q": [1.0]},
    ]
    rev = se.reverse_points(points)
    assert [p["t"] for p in rev] == [0.0, 0.5, 1.0]
    assert [p["q"] for p in rev] == [[1.0], [0.25], [0.0]]


def test_state_fingerprint_finds_the_worst_joint():
    actual = {"a": 0.0, "b": 0.2, "c": 1.0}
    deviation, joint = se.max_state_deviation(
        actual, ["a", "b", "c"], [0.01, 0.1, 0.9]
    )
    assert joint == "b"
    assert deviation == pytest.approx(0.1)
    with pytest.raises(ValueError, match="no live value"):
        se.max_state_deviation(actual, ["missing"], [0.0])


def test_return_path_reverses_segment_order():
    steps = se.select_steps(se.build_steps(_plan()), all_steps=False,
                            through="approach_2")
    both = se.with_return(steps)
    assert [s["name"] for s in both] == [
        "approach_1", "approach_2", "return_approach_2", "return_approach_1"
    ]
    assert both[-1]["points"][0]["q"] == [0.1]
    assert both[-1]["points"][-1]["q"] == [0.0]


def test_return_refuses_hand_actions():
    steps = se.build_steps(_plan())
    with pytest.raises(ValueError, match="arm-only"):
        se.with_return(steps[:3])


def test_retrace_hand_fault_is_tolerated_but_forward_plan_is_not():
    """I-57: a protected finger must not strand the arm in a non-rest pose."""
    retrace_plan = {"retrace": {"enabled": True}}
    close = {"kind": "hand", "action": "close", "side": "right"}
    open_ = {"kind": "hand", "action": "open", "side": "right"}
    fault = "hand fault: thumb_2 (index 2) mode=0 motorstate=512"
    assert se.hand_fault_tolerable_during_retrace(
        retrace_plan, close, success=False, message=fault
    )
    # A normal object stall is still a failure.
    assert not se.hand_fault_tolerable_during_retrace(
        retrace_plan, close, success=False,
        message="grasped: fingers stalled 0.50 rad short",
    )
    # Only a close: an open failure is not silently skipped.
    assert not se.hand_fault_tolerable_during_retrace(
        retrace_plan, open_, success=False, message=fault
    )
    # A forward plan's close is a grasp attempt and must fail.
    assert not se.hand_fault_tolerable_during_retrace(
        {}, close, success=False, message=fault
    )
    assert not se.hand_fault_tolerable_during_retrace(
        {"retrace": {"enabled": True}}, close, success=True, message=fault
    )
