"""Pure tests for reverse-path construction on failed approaches/descents."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from g1_moveit import live_plan as lp
from g1_moveit import retrace as rt
from g1_moveit.hand_bridge import CLOSED

ARM = list(lp.RIGHT_ARM_JOINTS)
WS = Path(__file__).resolve().parents[3]
REAL_PLAN = WS / "tools" / "fixtures" / "moveit_plan_staged.json"


def _q(value: float) -> list[float]:
    return [value + 0.005 * index for index in range(len(ARM))]


def _points(start: list[float], end: list[float], duration: float = 1.0):
    return [
        {"t": 0.0, "q": list(start)},
        {"t": duration / 2.0, "q": [(a + b) / 2.0 for a, b in zip(start, end)]},
        {"t": duration, "q": list(end)},
    ]


def _plan() -> dict:
    q_start, q_a, q_pre, q_mid, q_g = (
        _q(0.0), _q(0.2), _q(0.4), _q(0.5), _q(0.6)
    )
    hand = list(CLOSED["right"])
    start_names = (
        list(lp.URDF_JOINT_NAMES)
        + list(lp.LEFT_HAND_JOINTS)
        + list(lp.RIGHT_HAND_JOINTS)
    )
    body = [0.0] * len(lp.URDF_JOINT_NAMES)
    for name, value in zip(ARM, q_start):
        body[lp.URDF_JOINT_NAMES.index(name)] = value
    return {
        "joint_names": ARM,
        "target": {
            "q_pre": q_pre,
            "q_g": q_g,
            "grasp_link_position_pelvis": [0.4, -0.05, 0.07],
            "grasp_link_orientation_xyzw": [0.0, 0.866, 0.0, 0.5],
        },
        "hand": {"approach": "right closed", "descent": "right open"},
        "hand_actions": [
            {"after": "approach_closed", "side": "right", "action": "open"},
            {"after": "descend_open", "side": "right", "action": "close"},
        ],
        "stages": [
            {
                "name": "approach_closed",
                "segments": [
                    {"name": "a1", "points": _points(q_start, q_a)},
                    {"name": "a2", "points": _points(q_a, q_pre)},
                ],
            },
            {
                "name": "descend_open",
                "segments": [
                    {"name": "d1", "points": _points(q_pre, q_mid)},
                    {"name": "d2", "points": _points(q_mid, q_g)},
                ],
            },
        ],
        "start_state": {
            "joint_names": start_names,
            "positions": body + [0.0] * len(lp.LEFT_HAND_JOINTS) + hand,
        },
    }


def _rest() -> list[float]:
    return _q(0.01)


def test_q_pre_retraces_approach_in_reverse_and_ends_at_rest():
    plan = _plan()
    q_pre = plan["target"]["q_pre"]
    path = rt.build_retrace_path(
        plan,
        q_pre,
        rest_q=_rest(),
        current_right_hand_q=CLOSED["right"],
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.mode == "approach"
    assert path.bridge_kind == "none"
    assert path.nearest_distance_rad == pytest.approx(0.0)
    assert [stage["name"] for stage in path.stages] == [
        "retrace_approach",
        "return_to_rest",
    ]
    stage = path.stages[0]
    assert [segment["name"] for segment in stage["segments"]] == [
        "retrace_a2_1",
        "retrace_a1_1",
    ]
    # The reverse approach starts at q_pre and replays a2 then a1 backwards.
    assert stage["points"][0]["q"] == pytest.approx(q_pre)
    assert stage["segments"][0]["end_q"] == pytest.approx(_q(0.2))
    assert stage["segments"][1]["end_q"] == pytest.approx(_q(0.0))
    assert path.stages[-1]["points"][-1]["q"] == pytest.approx(_rest())
    assert all(stage["hand_state"] == "closed" for stage in path.stages)
    assert path.hand_actions == [
        {"side": "right", "action": "close", "after": "return_to_rest"}
    ]


def test_q_g_retraces_descent_then_approach():
    plan = _plan()
    q_g = plan["target"]["q_g"]
    path = rt.build_retrace_path(
        plan,
        q_g,
        rest_q=_rest(),
        current_right_hand_q=[0.0] * 7,
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.mode == "descent"
    assert path.bridge_kind == "none"
    assert [stage["name"] for stage in path.stages] == [
        "retrace_descent",
        "retrace_approach",
        "return_to_rest",
    ]
    descent, approach, rest = path.stages
    assert [seg["name"] for seg in descent["segments"]] == [
        "retrace_d2_1",
        "retrace_d1_1",
    ]
    assert descent["hand_state"] == "current"
    assert approach["hand_state"] == "closed"
    assert rest["hand_state"] == "closed"
    assert descent["points"][0]["q"] == pytest.approx(q_g)
    assert descent["points"][-1]["q"] == pytest.approx(plan["target"]["q_pre"])
    assert approach["points"][0]["q"] == pytest.approx(plan["target"]["q_pre"])
    # The hand must be closed after the reverse descent, before the approach
    # path (which was validated with a closed hand) starts.
    assert path.hand_actions == [
        {"side": "right", "action": "close", "after": "retrace_descent"},
        {"side": "right", "action": "close", "after": "return_to_rest"},
    ]


def test_mid_approach_starts_from_nearest_checkpoint():
    plan = _plan()
    q_a = _q(0.2)
    path = rt.build_retrace_path(
        plan,
        q_a,
        rest_q=_rest(),
        current_right_hand_q=CLOSED["right"],
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.mode == "approach"
    assert [stage["name"] for stage in path.stages] == [
        "retrace_approach",
        "return_to_rest",
    ]
    # Only the already-climbed a1 path is reversed; a2 is not replayed.
    assert [seg["name"] for seg in path.stages[0]["segments"]] == [
        "retrace_a1_1"
    ]
    assert path.stages[0]["points"][0]["q"] == pytest.approx(q_a)
    assert path.stages[0]["points"][-1]["q"] == pytest.approx(_q(0.0))


def test_mid_descent_reverses_descent_then_approach():
    plan = _plan()
    q_mid = _q(0.55)  # inside descend d2 (0.5 -> 0.6)
    path = rt.build_retrace_path(
        plan,
        q_mid,
        rest_q=_rest(),
        current_right_hand_q=[0.0] * 7,
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.mode == "descent"
    assert [stage["name"] for stage in path.stages] == [
        "retrace_descent",
        "retrace_approach",
        "return_to_rest",
    ]
    assert [seg["name"] for seg in path.stages[0]["segments"]] == [
        "retrace_d2_1",
        "retrace_d1_1",
    ]
    assert path.stages[0]["points"][0]["q"] == pytest.approx(q_mid)
    assert path.stages[0]["points"][-1]["q"] == pytest.approx(
        plan["target"]["q_pre"]
    )


def test_open_hand_at_q_pre_adds_close_hold_before_retrace():
    plan = _plan()
    path = rt.build_retrace_path(
        plan,
        plan["target"]["q_pre"],
        rest_q=_rest(),
        current_right_hand_q=[0.0] * 7,
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.mode == "approach"
    assert path.hand_is_closed_at_start is False
    assert [stage["name"] for stage in path.stages] == [
        "retrace_prepare",
        "retrace_approach",
        "return_to_rest",
    ]
    assert path.stages[0]["hand_state"] == "current"
    assert path.hand_actions[0] == {
        "side": "right",
        "action": "close",
        "after": "retrace_prepare",
    }
    assert path.hand_actions[-1]["after"] == "return_to_rest"


def test_closed_hand_at_q_g_does_not_open_or_reclose_descent():
    plan = _plan()
    path = rt.build_retrace_path(
        plan,
        plan["target"]["q_g"],
        rest_q=_rest(),
        current_right_hand_q=CLOSED["right"],
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.mode == "descent"
    assert path.hand_is_closed_at_start is True
    assert path.hand_actions == [
        {"side": "right", "action": "close", "after": "return_to_rest"}
    ]


def test_small_offset_uses_linear_bridge_stage():
    plan = _plan()
    off = list(plan["target"]["q_pre"])
    off[0] += 0.02
    path = rt.build_retrace_path(
        plan,
        off,
        rest_q=_rest(),
        current_right_hand_q=CLOSED["right"],
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.bridge_kind == "linear"
    assert path.bridge_delta_rad == pytest.approx(0.02)
    assert path.stages[0]["name"] == "retrace_bridge"
    assert path.stages[0]["hand_state"] == "closed"
    assert path.stages[0]["points"][0]["q"] == pytest.approx(off)
    assert path.stages[0]["points"][-1]["q"] == pytest.approx(
        plan["target"]["q_pre"]
    )
    assert [stage["name"] for stage in path.stages] == [
        "retrace_bridge",
        "retrace_approach",
        "return_to_rest",
    ]


def test_large_offset_requests_moveit_bridge_and_inserts_it_after_prepare():
    plan = _plan()
    # Off the first approach segment's midpoint, far enough (120 mrad) to need
    # an OMPL bridge, without being closer to the descent path.
    off = [(a + b) / 2.0 for a, b in zip(_q(0.0), _q(0.2))]
    off[0] += 0.12
    path = rt.build_retrace_path(
        plan,
        off,
        rest_q=_rest(),
        current_right_hand_q=[0.0] * 7,
        closed_right_hand_q=CLOSED["right"],
    )
    assert path.mode == "approach"
    assert path.bridge_kind == "moveit"
    # The nearest prepared point is the end of approach segment a1 (q_a).
    assert path.bridge_delta_rad == pytest.approx(0.1)
    assert path.bridge_insert_index == 1
    assert [stage["name"] for stage in path.stages] == [
        "retrace_prepare",
        "retrace_approach",
        "return_to_rest",
    ]
    bridge_points = [
        {"t": 0.0, "q": off},
        {"t": 0.25, "q": [(a + b) / 2.0 for a, b in zip(off, path.start_q)]},
        {"t": 0.5, "q": list(path.start_q)},
    ]
    bridge = rt.bridge_stage_from_points(bridge_points, hand_state="closed")
    stages = rt.assemble_stages(path, bridge_stage=bridge)
    assert [stage["name"] for stage in stages] == [
        "retrace_prepare",
        "retrace_bridge",
        "retrace_approach",
        "return_to_rest",
    ]
    assert stages[1]["hand_state"] == "closed"
    assert stages[1]["points"][0]["q"] == pytest.approx(off)


def test_time_scale_stretches_reverse_segments_only():
    plan = _plan()
    fast = rt.build_retrace_path(
        plan, plan["target"]["q_pre"], rest_q=_rest(),
        current_right_hand_q=CLOSED["right"],
    )
    slow = rt.build_retrace_path(
        plan, plan["target"]["q_pre"], rest_q=_rest(),
        current_right_hand_q=CLOSED["right"], time_scale=2.0,
    )
    assert slow.reverse_duration_s == pytest.approx(2.0 * fast.reverse_duration_s)
    assert slow.rest_duration_s == pytest.approx(fast.rest_duration_s)
    assert slow.time_scale == 2.0


def test_rest_pose_with_no_reverse_movement_just_returns_to_rest():
    plan = _plan()
    rest = _rest()
    path = rt.build_retrace_path(
        plan, rest, rest_q=rest,
        current_right_hand_q=CLOSED["right"],
    )
    assert path.stages[0]["name"] == "return_to_rest"
    assert path.bridge_kind == "none"
    assert path.total_duration_s == pytest.approx(rt.REST_MIN_DURATION_S)
    assert path.stages[-1]["points"][-1]["q"] == pytest.approx(rest)


def test_every_retrace_segment_is_within_forward_limits():
    plan = _plan()
    for current in (
        plan["target"]["q_pre"],
        plan["target"]["q_g"],
        _q(0.5),
        _q(0.2),
    ):
        path = rt.build_retrace_path(
            plan, current, rest_q=_rest(),
            current_right_hand_q=[0.0] * 7,
        )
        for stage in path.stages:
            for segment in stage["segments"]:
                assert segment["validation"]["max_excursion_rad"] <= (
                    rt.MAX_SEGMENT_EXCURSION_RAD + 1e-9
                )
                assert segment["duration_s"] <= rt.MAX_SEGMENT_DURATION_S + 1e-9
                times = [point["t"] for point in segment["points"]]
                assert times == sorted(times)
                assert len(set(times)) == len(times)
                assert times[0] == pytest.approx(0.0)


def test_invalid_forward_plan_and_time_scale_fail_closed():
    plan = _plan()
    bad = copy.deepcopy(plan)
    bad["stages"][0]["name"] = "not_the_approach"
    with pytest.raises(rt.RetraceError, match="usable grasp plan"):
        rt.build_retrace_path(bad, plan["target"]["q_pre"])
    with pytest.raises(rt.RetraceError, match="time scale"):
        rt.build_retrace_path(plan, plan["target"]["q_pre"], time_scale=0.0)
    with pytest.raises(rt.RetraceError, match="time scale"):
        rt.build_retrace_path(plan, plan["target"]["q_pre"], time_scale=float("nan"))


def test_real_prepared_plan_retraces_approach_or_descent():
    plan = json.loads(REAL_PLAN.read_text(encoding="utf-8"))
    q_pre = plan["target"]["q_pre"]
    q_g = plan["target"]["q_g"]
    approach = rt.build_retrace_path(
        plan, q_pre, rest_q=rt.DEFAULT_REST_Q,
        current_right_hand_q=CLOSED["right"],
    )
    assert approach.mode == "approach"
    approach_names = [stage["name"] for stage in approach.stages]
    assert approach_names[-2:] == ["retrace_approach", "return_to_rest"]
    assert approach_names[0] in ("retrace_bridge", "retrace_approach")
    plan_approach_s = float(plan["stages"][0]["points"][-1]["t"])
    plan_descent_s = float(plan["stages"][1]["points"][-1]["t"])
    # q_pre's nearest saved point can skip the last tiny endpoint step.
    assert approach.reverse_duration_s == pytest.approx(
        plan_approach_s, abs=0.6
    )
    # First reverse leg is the last approach segment, ending at its previous
    # checkpoint; the final rest target is the built-in handover rest.
    approach_stage = next(
        stage for stage in approach.stages if stage["name"] == "retrace_approach"
    )
    last_approach_segment = plan["stages"][0]["segments"][-1]["name"]
    assert [seg["name"] for seg in approach_stage["segments"]][0].startswith(
        f"retrace_{last_approach_segment}"
    )
    assert approach.stages[-1]["points"][-1]["q"] == pytest.approx(
        rt.DEFAULT_REST_Q
    )
    descent = rt.build_retrace_path(
        plan, q_g, rest_q=rt.DEFAULT_REST_Q,
        current_right_hand_q=[0.0] * 7,
    )
    assert descent.mode == "descent"
    descent_names = [stage["name"] for stage in descent.stages]
    assert descent_names[-3:] == [
        "retrace_descent", "retrace_approach", "return_to_rest",
    ]
    assert descent_names[0] in ("retrace_bridge", "retrace_descent")
    assert descent.reverse_duration_s == pytest.approx(
        plan_approach_s + plan_descent_s, abs=1.0
    )
    assert descent.hand_actions[0]["after"] == "retrace_descent"
    for stage in descent.stages:
        for segment in stage["segments"]:
            assert segment["validation"]["max_excursion_rad"] <= 0.45 + 1e-9
