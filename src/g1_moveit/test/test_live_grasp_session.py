"""The online runner records every arm/hand step in its attached session."""

from __future__ import annotations

import json
import math
import time
from types import SimpleNamespace

import pytest

from g1_core.robot_model import HANDOVER_REST_Q
from g1_core.session import (
    ActionKind,
    ActionState,
    MotionSession,
    RunPhase,
    SessionTransitionError,
)
from g1_moveit.arm_health import ArmHealthGuard, from_lowstate
from g1_moveit import live_grasp
from g1_moveit.runtime_guard import GuardRejected
from g1_moveit.live_grasp import (
    LiveGraspNode,
    LiveGraspError,
    WAIST_NAMES,
    _write_session_report,
    build_parser,
    direct_approach_recipe,
    forward_stage_recipe,
    main as live_grasp_main,
)


def _attached_session() -> MotionSession:
    session = MotionSession()
    session.attach_requested()
    session.attach_verified()
    session.begin_execution()
    return session


def _node() -> LiveGraspNode:
    node = object.__new__(LiveGraspNode)
    node.motion_session = _attached_session()
    return node


def test_arm_segment_wrapper_records_one_action(monkeypatch):
    node = _node()
    seen = []

    def fake_segment(points, label, plan, hint):
        seen.append((points, label, plan, hint))
        return {"duration": 1.0}

    monkeypatch.setattr(node, "_execute_segment", fake_segment)
    assert node.execute_segment([1, 2], "approach checkpoint 1/2", {}, (0, 0, 0.1)) == {
        "duration": 1.0,
    }
    assert seen == [([1, 2], "approach checkpoint 1/2", {}, (0, 0, 0.1))]
    actions = node.motion_session.action_summary()
    assert len(actions) == 1
    assert actions[0]["kind"] == ActionKind.ARM
    assert actions[0]["label"] == "approach checkpoint 1/2"
    assert actions[0]["state"] == ActionState.SUCCEEDED


def test_hand_wrapper_records_open_and_close(monkeypatch):
    node = _node()
    monkeypatch.setattr(node, "_grip", lambda closing: "grasped")
    assert node.grip(True) == "grasped"
    assert node.grip(False) == "grasped"
    actions = node.motion_session.action_summary()
    assert [action["kind"] for action in actions] == [
        ActionKind.HAND, ActionKind.HAND,
    ]
    assert [action["label"] for action in actions] == [
        "right hand close", "right hand open",
    ]
    assert all(action["state"] == ActionState.SUCCEEDED for action in actions)


def test_failed_arm_segment_stops_the_sequence(monkeypatch):
    node = _node()
    seen = []

    def fail_segment(points, label, plan, hint):
        seen.append((points, label))
        raise LiveGraspError("motion guard stopped the arm")

    monkeypatch.setattr(node, "_execute_segment", fail_segment)
    with pytest.raises(LiveGraspError, match="motion guard"):
        node.execute_segment([1, 2], "descent", {}, (0, 0, 0.1))

    assert len(seen) == 1
    assert node.motion_session.phase == RunPhase.HOLDING
    action = node.motion_session.action_summary()[-1]
    assert action["kind"] == ActionKind.ARM
    assert action["state"] == ActionState.FAILED
    assert "motion guard" in (action["detail"] or "")

    # Neither another arm segment nor a hand command may start after failure.
    monkeypatch.setattr(node, "_grip", lambda closing: "should not run")
    with pytest.raises(SessionTransitionError, match="cannot begin"):
        node.grip(True)


def test_session_report_is_written_as_a_verifiable_artifact(tmp_path):
    session = _attached_session()
    with session.action(ActionKind.HAND, "right hand open"):
        pass
    target = tmp_path / "live_session.json"
    _write_session_report(target, session)
    document = json.loads(target.read_text(encoding="utf-8"))
    assert document["kind"] == "motion_session"
    assert document["phase"] == RunPhase.EXECUTING
    assert document["actions"][0]["kind"] == ActionKind.HAND
    assert document["artifact_id"]


def test_parser_accepts_a_session_report_path(tmp_path):
    target = tmp_path / "session.json"
    args = build_parser().parse_args(["--session-report", str(target)])
    assert args.session_report == target


def test_diagnostics_sidecar_is_written_next_to_session_report(tmp_path):
    report = tmp_path / "live_session.json"
    node = _node()
    node.args = build_parser().parse_args(["--session-report", str(report)])
    node._write_diagnostics("predescent", {"arm_q": [0.1] * 7})
    target = tmp_path / "live_session.predescent.json"
    assert target.is_file()
    document = json.loads(target.read_text(encoding="utf-8"))
    assert document["kind"] == "live_diagnostics"
    assert document["arm_q"] == [0.1] * 7
    assert document["artifact_id"]


def test_direct_approach_skips_saved_checkpoints_without_mutating_recipe():
    assert build_parser().parse_args([]).direct_approach is False
    assert build_parser().parse_args([]).forward_stage_checkpoints is False
    assert build_parser().parse_args(["--direct-approach"]).direct_approach is True
    assert build_parser().parse_args(
        ["--forward-stage-checkpoints"]
    ).forward_stage_checkpoints is True
    # I-30: frames=2 frequently lost the orange cap and fell back to a biased
    # body fit; live checks now default to the same 5 frames as prepare.
    assert build_parser().parse_args([]).scene_frames == 5
    base = {
        "approach_checkpoints": [[0.1], [0.2], [0.3]],
        "q_pre": [0.9],
    }
    patched = direct_approach_recipe(base)
    assert patched["approach_checkpoints"] == [[0.9]]
    assert patched["q_pre"] == [0.9]
    assert base["approach_checkpoints"] == [[0.1], [0.2], [0.3]]


def test_forward_stage_recipe_uses_stage_poses_and_q_pre_only():
    base = {
        "approach_checkpoints": [[0.1], [0.2], [0.3], [0.9]],
        "forward_stage_checkpoints": [[0.1], [0.3]],
        "forward_stage_labels": ["wind-up", "rise"],
        "q_pre": [0.9],
    }
    patched = forward_stage_recipe(base)
    assert patched["approach_checkpoints"] == [[0.1], [0.3], [0.9]]
    assert patched["approach_checkpoint_labels"] == ["wind-up", "rise", "q_pre"]
    assert base["approach_checkpoints"] == [[0.1], [0.2], [0.3], [0.9]]
    assert "approach_checkpoint_labels" not in base


def test_forward_stage_recipe_dedupes_a_stage_equal_to_q_pre():
    base = {
        "approach_checkpoints": [[0.1], [0.9]],
        "forward_stage_checkpoints": [[0.1], [0.9]],
        "forward_stage_labels": ["wind-up", "already pre-grasp"],
        "q_pre": [0.9],
    }
    patched = forward_stage_recipe(base)
    assert patched["approach_checkpoints"] == [[0.1], [0.9]]
    assert patched["approach_checkpoint_labels"] == ["wind-up", "q_pre"]


def test_forward_stage_recipe_refuses_a_plan_without_forward_stage_poses():
    base = {
        "approach_checkpoints": [[0.1], [0.9]],
        "forward_stage_checkpoints": [],
        "forward_stage_labels": [],
        "q_pre": [0.9],
    }
    with pytest.raises(LiveGraspError, match="no forward stage poses"):
        forward_stage_recipe(base)


def test_main_rejects_conflicting_approach_checkpoint_modes(capsys):
    assert live_grasp_main([
        "--direct-approach", "--forward-stage-checkpoints",
    ]) == 2
    assert "mutually exclusive" in capsys.readouterr().err


def _approach_plan():
    guard = {
        "enabled": True,
        "x_min": 0.30,
        "x_max": 1.20,
        "y_min": -1.0,
        "y_max": 1.0,
        "top_margin_m": 0.20,
    }
    return {"approach_table_guard": dict(guard), "table_guard": dict(guard)}


def _approach_node(checkpoints):
    node = object.__new__(LiveGraspNode)
    node.args = build_parser().parse_args([])
    node.recipe = {
        "approach_checkpoints": [list(q) for q in checkpoints],
        "q_pre": list(checkpoints[-1]),
    }
    node.arm_names = tuple(f"right_j{i}" for i in range(7))
    node.state = {name: 0.0 for name in node.arm_names}
    node.start_names = list(node.arm_names)
    node._live_scene = {"table": {}, "bottle": {}}
    node._live_plan = None
    node._last_planning_guard_m = None
    return node


def _margin_from_label(label):
    return float(label.split("under ")[1].split("mm")[0]) / 1000.0


def test_approach_falls_back_to_a_valid_guard_and_skips_an_invalid_checkpoint(
    monkeypatch,
):
    cp1 = [0.0] * 7
    cp3 = [0.3] * 7
    q_pre = [0.9] * 7
    node = _approach_node([cp1, cp3, q_pre])
    applied = []
    planned = []
    monkeypatch.setattr(node, "wait_for_fresh_state", lambda timeout=5.0: None)
    monkeypatch.setattr(
        node, "_apply_scene",
        lambda scene, guard, label: applied.append(guard["top_margin_m"]),
    )
    monkeypatch.setattr(
        node, "_query_state_validity",
        lambda label: SimpleNamespace(valid=True, contacts=[]),
    )

    def target_valid(target, label):
        margin = _margin_from_label(label)
        if target == cp3 and margin >= 0.20:
            return False, ["right_hand_middle_0_link x table (1.8 mm)"]
        return True, []

    def plan_joint(target, label, *, attempts=None, plan_time=None):
        margin = _margin_from_label(label)
        planned.append((tuple(target), margin, attempts, plan_time))
        if target == q_pre and margin >= 0.20:
            raise LiveGraspError("plan_kinematic_path failed: error_code=99999")
        return [{"t": 0.0, "q": list(target)}, {"t": 1.0, "q": list(target)}]

    monkeypatch.setattr(node, "_target_state_valid", target_valid)
    monkeypatch.setattr(node, "_plan_joint", plan_joint)
    monkeypatch.setattr(
        node, "_split_pieces",
        lambda points, label: [{
            "name": label, "points": points, "duration_s": 0.1,
            "validation": {"max_excursion_rad": 0.1},
        }],
    )

    selected = node._plan_approach_segment(
        _approach_plan(), [cp1, cp3, q_pre], 1,
        "approach checkpoint 2/3",
    )
    assert selected["target_index"] == 1
    assert selected["target_label"] == "approach checkpoint 2/3"
    assert selected["guard_margin"] == pytest.approx(0.18)
    assert applied == [pytest.approx(0.20), pytest.approx(0.18)]
    # At the nominal guard: cp3 is invalid, q_pre is valid but cannot be
    # planned.  At the fallback guard cp3 is valid and plan succeeds.
    assert planned == [
        (tuple(q_pre), 0.20, 20, 10.0),
        (tuple(cp3), 0.18, 20, 10.0),
    ]
    assert node._last_planning_guard_m == pytest.approx(0.18)


def test_approach_can_escape_to_q_pre_at_the_nominal_guard(monkeypatch):
    cp1 = [0.0] * 7
    cp3 = [0.3] * 7
    q_pre = [0.9] * 7
    node = _approach_node([cp1, cp3, q_pre])
    planned = []
    monkeypatch.setattr(node, "wait_for_fresh_state", lambda timeout=5.0: None)
    monkeypatch.setattr(node, "_apply_scene", lambda *args: None)
    monkeypatch.setattr(
        node, "_query_state_validity",
        lambda label: SimpleNamespace(valid=True, contacts=[]),
    )
    monkeypatch.setattr(
        node, "_target_state_valid",
        lambda target, label: (
            (False, ["cp3 collides"])
            if target == cp3 and _margin_from_label(label) >= 0.20
            else (True, [])
        ),
    )

    def plan_joint(target, label, *, attempts=None, plan_time=None):
        planned.append((tuple(target), _margin_from_label(label)))
        return [{"t": 0.0, "q": list(target)}, {"t": 1.0, "q": list(target)}]

    monkeypatch.setattr(node, "_plan_joint", plan_joint)
    monkeypatch.setattr(
        node, "_split_pieces",
        lambda points, label: [{
            "name": label, "points": points, "duration_s": 0.1,
            "validation": {"max_excursion_rad": 0.1},
        }],
    )
    selected = node._plan_approach_segment(
        _approach_plan(), [cp1, cp3, q_pre], 1, "approach checkpoint 2/3"
    )
    assert selected["target_index"] == 2
    assert selected["target_label"] == "q_pre"
    assert selected["guard_margin"] == pytest.approx(0.20)
    assert planned == [(tuple(q_pre), 0.20)]


def test_approach_lowers_the_guard_when_the_current_state_is_inside_the_nominal_guard(
    monkeypatch,
):
    cp1 = [0.0] * 7
    cp3 = [0.3] * 7
    node = _approach_node([cp1, cp3])
    applied = []
    monkeypatch.setattr(node, "wait_for_fresh_state", lambda timeout=5.0: None)
    monkeypatch.setattr(
        node, "_apply_scene",
        lambda scene, guard, label: applied.append(guard["top_margin_m"]),
    )
    monkeypatch.setattr(
        node, "_query_state_validity",
        lambda label: SimpleNamespace(
            valid=_margin_from_label(label) < 0.20,
            contacts=[SimpleNamespace(
                contact_body_1="right_hand_middle_0_link",
                contact_body_2="table", depth=0.001,
            )],
        ),
    )
    monkeypatch.setattr(node, "_target_state_valid", lambda target, label: (True, []))
    monkeypatch.setattr(
        node, "_plan_joint",
        lambda target, label, **kwargs: [
            {"t": 0.0, "q": list(target)}, {"t": 1.0, "q": list(target)}
        ],
    )
    monkeypatch.setattr(
        node, "_split_pieces",
        lambda points, label: [{
            "name": label, "points": points, "duration_s": 0.1,
            "validation": {"max_excursion_rad": 0.1},
        }],
    )
    selected = node._plan_approach_segment(
        _approach_plan(), [cp1, cp3], 1, "q_pre"
    )
    assert selected["guard_margin"] == pytest.approx(0.18)
    assert applied == [pytest.approx(0.20), pytest.approx(0.18)]


def test_approach_reports_all_errors_when_no_guard_can_plan(monkeypatch):
    cp1 = [0.0] * 7
    cp3 = [0.3] * 7
    node = _approach_node([cp1, cp3])
    applied = []
    monkeypatch.setattr(node, "wait_for_fresh_state", lambda timeout=5.0: None)
    monkeypatch.setattr(
        node, "_apply_scene",
        lambda scene, guard, label: applied.append(guard["top_margin_m"]),
    )
    monkeypatch.setattr(
        node, "_query_state_validity",
        lambda label: SimpleNamespace(valid=True, contacts=[]),
    )
    monkeypatch.setattr(
        node, "_target_state_valid",
        lambda target, label: (False, ["target in collision"]),
    )
    with pytest.raises(LiveGraspError, match="no approach target could be planned"):
        node._plan_approach_segment(_approach_plan(), [cp1, cp3], 1, "q_pre")
    assert applied == [pytest.approx(0.20), pytest.approx(0.18), pytest.approx(0.15)]


def test_approach_advances_past_a_checkpoint_it_skips(monkeypatch):
    cp1 = [0.0] * 7
    cp3 = [0.3] * 7
    q_pre = [0.9] * 7
    node = _approach_node([cp1, cp3, q_pre])
    current = list(cp1)
    executed = []

    monkeypatch.setattr(node, "wait_for_fresh_state", lambda timeout=5.0: None)
    monkeypatch.setattr(node, "check_waist", lambda label: None)
    monkeypatch.setattr(node, "_arm_vector", lambda: list(current))
    monkeypatch.setattr(node, "refresh_scene", lambda *args: {})
    monkeypatch.setattr(node, "ensure_state_valid", lambda label: None)
    monkeypatch.setattr(
        node, "_plan_approach_segment",
        lambda plan, checkpoints, index, label: {
            "target_index": 2,
            "target_label": "q_pre",
            "guard_margin": 0.20,
            "points": [{"t": 0.0, "q": list(q_pre)}, {"t": 1.0, "q": list(q_pre)}],
            "pieces": [{"points": [{"t": 0.0, "q": list(q_pre)}, {"t": 1.0, "q": list(q_pre)}]}],
            "piece": {
                "points": [{"t": 0.0, "q": list(q_pre)}, {"t": 1.0, "q": list(q_pre)}],
                "duration_s": 0.1,
                "validation": {"max_excursion_rad": 0.1},
            },
        },
    )

    def execute_segment(points, label, plan, hint):
        executed.append((label, list(points[-1]["q"])))
        current[:] = q_pre
        return {"duration": 0.1}

    monkeypatch.setattr(node, "execute_segment", execute_segment)
    assert node.approach({}, (0.0, 0.0, 0.1)) == 1
    assert executed == [("q_pre", q_pre)]


def _piece(points, *, name="q_pre", excursion=0.2):
    return {
        "name": name,
        "points": points,
        "duration_s": 0.1,
        "validation": {"max_excursion_rad": excursion},
    }


def test_approach_reuses_remaining_pieces_from_the_same_plan(monkeypatch):
    cp1 = [0.0] * 7
    q_pre = [0.4] * 7
    middle = [0.2] * 7
    node = _approach_node([cp1, q_pre])
    current = list(cp1)
    executed = []
    planned = []
    refreshed = []
    applied = []

    monkeypatch.setattr(node, "wait_for_fresh_state", lambda timeout=5.0: None)
    monkeypatch.setattr(node, "check_waist", lambda label: None)
    monkeypatch.setattr(node, "_arm_vector", lambda: list(current))
    monkeypatch.setattr(
        node, "refresh_scene", lambda *args: refreshed.append(args) or {}
    )
    monkeypatch.setattr(node, "ensure_state_valid", lambda label: None)
    monkeypatch.setattr(
        node, "_apply_scene", lambda scene, guard, label: applied.append(label)
    )
    monkeypatch.setattr(
        node, "_query_state_validity",
        lambda label: SimpleNamespace(valid=True, contacts=[]),
    )

    def plan_approach(plan, checkpoints, index, label):
        planned.append((index, label))
        p1 = _piece(
            [{"t": 0.0, "q": list(cp1)}, {"t": 0.1, "q": list(middle)}]
        )
        p2 = _piece(
            [{"t": 0.0, "q": list(middle)}, {"t": 0.1, "q": list(q_pre)}]
        )
        return {
            "target_index": 1,
            "target_label": "q_pre",
            "guard_margin": 0.20,
            "points": p1["points"] + p2["points"],
            "pieces": [p1, p2],
            "piece": p1,
        }

    monkeypatch.setattr(node, "_plan_approach_segment", plan_approach)

    def execute_segment(points, label, plan, hint):
        executed.append((label, list(points[-1]["q"])))
        current[:] = points[-1]["q"]
        return {"duration": 0.1}

    monkeypatch.setattr(node, "execute_segment", execute_segment)
    assert node.approach({}, (0.0, 0.0, 0.1)) == 2
    # cp1 is the measured start, so the first plan is already for q_pre.
    assert planned == [(1, "q_pre")]
    assert executed == [
        ("q_pre", middle),
        ("q_pre", q_pre),
    ]
    # One scene refresh for the initial plan plus one before the reused piece.
    assert len(refreshed) == 2
    assert any("piece 2/2 guard" in label for label in applied)


def test_approach_replans_when_a_reused_piece_start_deviates(monkeypatch):
    cp1 = [0.0] * 7
    q_pre = [0.4] * 7
    middle = [0.2] * 7
    node = _approach_node([cp1, q_pre])
    current = list(cp1)
    executed = []
    planned = []
    responses = [
        {
            "target_index": 1,
            "target_label": "q_pre",
            "guard_margin": 0.20,
            "points": [],
            "pieces": [
                _piece([
                    {"t": 0.0, "q": list(cp1)},
                    {"t": 0.1, "q": list(middle)},
                ]),
                _piece([
                    {"t": 0.0, "q": list(middle)},
                    {"t": 0.1, "q": list(q_pre)},
                ]),
            ],
        },
        {
            "target_index": 1,
            "target_label": "q_pre",
            "guard_margin": 0.20,
            "points": [],
            "pieces": [
                _piece([
                    {"t": 0.0, "q": [0.3] * 7},
                    {"t": 0.1, "q": list(q_pre)},
                ]),
            ],
        },
    ]

    monkeypatch.setattr(node, "wait_for_fresh_state", lambda timeout=5.0: None)
    monkeypatch.setattr(node, "check_waist", lambda label: None)
    monkeypatch.setattr(node, "_arm_vector", lambda: list(current))
    monkeypatch.setattr(node, "refresh_scene", lambda *args: {})
    monkeypatch.setattr(node, "ensure_state_valid", lambda label: None)
    monkeypatch.setattr(node, "_apply_scene", lambda *args: None)
    monkeypatch.setattr(
        node, "_query_state_validity",
        lambda label: SimpleNamespace(valid=True, contacts=[]),
    )

    def plan_approach(plan, checkpoints, index, label):
        planned.append(index)
        return dict(responses[len(planned) - 1])

    monkeypatch.setattr(node, "_plan_approach_segment", plan_approach)

    def execute_segment(points, label, plan, hint):
        # End the first piece 0.1 rad away from the next planned start, which
        # must trigger a replan instead of sending the stale second piece.
        executed.append(list(points[-1]["q"]))
        current[:] = [0.3] * 7 if len(executed) == 1 else q_pre
        return {"duration": 0.1}

    monkeypatch.setattr(node, "execute_segment", execute_segment)
    assert node.approach({}, (0.0, 0.0, 0.1)) == 2
    assert planned == [1, 1]
    assert executed == [[0.2] * 7, q_pre]


def test_main_rejects_an_approach_guard_below_the_hard_floor(capsys):
    assert live_grasp_main(["--approach-guard-floor", "0.10"]) == 2
    assert "150.0 mm" in capsys.readouterr().err


def _descent_scene(angle_deg=0.0, bottle_xy=(0.4, 0.0), offset=-0.05):
    theta = math.radians(angle_deg)
    return {
        "table": {
            "plane_normal": [math.sin(theta), 0.0, math.cos(theta)],
            "plane_offset": offset,
            "x_min": 0.2, "x_max": 1.2, "y_min": -1.0, "y_max": 1.0,
        },
        "bottle": {
            "axis_base_xy": list(bottle_xy),
            "body_radius_m": 0.0332,
        },
    }


def _descent_node(argv):
    node = object.__new__(LiveGraspNode)
    node.args = build_parser().parse_args(argv)
    node.recipe = {
        "grasp_position": [0.36, -0.045, 0.05],
        "grasp_orientation_xyzw": [0.0, 0.8660254, 0.0, 0.5],
    }
    node._live_plan = {"scene": _descent_scene()}
    node._live_scene = _descent_scene()
    node._live_raw = {
        "ok": True,
        **{k: v for k, v in _descent_scene().items() if k in ("table", "bottle")},
    }
    node._last_target_correction = None
    node._frozen_descent_correction = None
    return node


def test_live_target_correction_is_opt_in_and_bounded():
    plan_scene = _descent_scene()
    live_scene = _descent_scene(angle_deg=1.76, bottle_xy=(0.412, 0.0), offset=-0.05)
    node = _descent_node([])
    position, orientation, correction = node._descent_target("descent")
    assert position == [0.36, -0.045, 0.05]
    assert correction is None
    node = _descent_node(["--live-target-correction"])
    node._live_scene = live_scene
    position, orientation, correction = node._descent_target("descent")
    assert correction is not None
    assert correction["xy_correction_m"] == pytest.approx(0.012)
    assert position[0] == pytest.approx(0.372)
    assert position[1] == pytest.approx(-0.045)
    assert node._last_target_correction is correction
    # Too much drift is rejected by the bounded correction helper.
    node._live_scene = _descent_scene(angle_deg=1.76, bottle_xy=(0.43, 0.0))
    with pytest.raises(LiveGraspError, match="live target correction.*refused"):
        node._descent_target("descent")


def test_freeze_descent_correction_locks_first_measurement():
    """I-47: later segments reuse the first correction, not a pushed bottle."""
    node = _descent_node(
        ["--live-target-correction", "--freeze-descent-correction"]
    )
    # First measurement: bottle nudged 12 mm -> correction +12 mm in x.
    node._live_scene = _descent_scene(angle_deg=1.76, bottle_xy=(0.412, 0.0))
    position1, _orientation1, info1 = node._descent_target("descent")
    assert info1["xy_correction_m"] == pytest.approx(0.012)
    assert position1[0] == pytest.approx(0.372)
    # Subsequent live scene shows the bottle 19 mm away: without freeze this
    # would chase it; frozen it must reuse the first 12 mm offset.
    node._live_scene = _descent_scene(angle_deg=1.76, bottle_xy=(0.419, 0.0))
    position2, _orientation2, info2 = node._descent_target("descent_retract")
    assert info2 is info1
    assert position2 == position1
    # A later measurement beyond the 20 mm bound is ignored while frozen: no
    # re-measure happens, so it cannot abort a run mid-descent by chasing.
    node._live_scene = _descent_scene(angle_deg=1.76, bottle_xy=(0.43, 0.0))
    position3, _orientation3, info3 = node._descent_target("descent")
    assert info3 is info1
    assert position3 == position1


def test_freeze_descent_correction_is_noop_without_target_correction():
    """Freeze alone must not enable correction or change the target."""
    node = _descent_node(["--freeze-descent-correction"])
    node._live_scene = _descent_scene(angle_deg=1.76, bottle_xy=(0.412, 0.0))
    position, _orientation, info = node._descent_target("descent")
    assert info is None
    assert position == [0.36, -0.045, 0.05]
    assert node._frozen_descent_correction is None


def test_freeze_descent_correction_resets_between_runs():
    """descend() clears the frozen value so a new run re-measures."""
    node = _descent_node(
        ["--live-target-correction", "--freeze-descent-correction"]
    )
    node.recipe["q_g"] = [0.4] * 7
    node._frozen_descent_correction = {"sentinel": True}
    node._descend_to = lambda *args, **kwargs: 0
    node.descend({}, None)
    assert node._frozen_descent_correction is None


def test_uncorrected_descent_rejects_large_live_scene_drift():
    node = _descent_node([])
    plan = {"scene": _descent_scene()}
    # Within the normal 20 mm / 2 deg live gate, but beyond the tight
    # uncorrected-descent limits (12 mm / 1.25 deg) that I-28 showed can
    # collide with the bottle.
    node._live_raw = {
        "ok": True,
        **{
            k: v
            for k, v in _descent_scene(
                angle_deg=1.76, bottle_xy=(0.412, 0.0)
            ).items()
            if k in ("table", "bottle")
        },
    }
    with pytest.raises(LiveGraspError, match="descent live-scene drift gate"):
        node._enforce_descent_scene_gate(plan)
    # Opting into correction removes the uncorrected-target gate.
    node = _descent_node(["--live-target-correction"])
    node._live_raw = {
        "ok": True,
        **{
            k: v
            for k, v in _descent_scene(
                angle_deg=1.76, bottle_xy=(0.412, 0.0)
            ).items()
            if k in ("table", "bottle")
        },
    }
    node._enforce_descent_scene_gate(plan)


def test_main_rejects_a_fallback_below_the_approach_floor(capsys):
    assert live_grasp_main([
        "--approach-guard-floor", "0.16",
        "--approach-guard-fallback", "0.15",
    ]) == 2
    assert "fallback cannot be below" in capsys.readouterr().err


def _lowstate_motors(
    *, temperature=35, mode=1, motorstate=0, q=0.0, joints=None
):
    motors = []
    for index in range(35):
        value = q
        if joints and index in joints:
            value = joints[index]
        motors.append(SimpleNamespace(
            mode=mode, q=value, dq=0.0, ddq=0.0, tau_est=0.0,
            temperature=[temperature, temperature], vol=52.0,
            sensor=[0, 0], motorstate=motorstate, reserve=[0, 0, 0, 0],
        ))
    return motors


def test_live_runner_refuses_an_arm_that_is_over_temperature_or_disabled():
    node = object.__new__(LiveGraspNode)
    node._arm_health_guard = ArmHealthGuard()
    hot = from_lowstate(_lowstate_motors(temperature=86), captured_at=0.0)
    node._arm_health_guard.observe(hot, 0.0)
    with pytest.raises(LiveGraspError, match="temperature"):
        node.require_arm_health("test")

    node._arm_health_guard = ArmHealthGuard()
    disabled = from_lowstate(_lowstate_motors(mode=0), captured_at=0.0)
    node._arm_health_guard.observe(disabled, 0.0)
    with pytest.raises(LiveGraspError, match="mode"):
        node.require_arm_health("test")

    node._arm_health_guard = ArmHealthGuard()
    faulted = from_lowstate(_lowstate_motors(motorstate=512), captured_at=0.0)
    node._arm_health_guard.observe(faulted, 0.0)
    with pytest.raises(LiveGraspError, match="motorstate"):
        node.require_arm_health("test")


def test_blocking_service_wait_aborts_promptly_on_temperature_fault(monkeypatch):
    """I-34/I-36: a hot arm must abort a long planner wait, not hold to 65 C."""
    node = object.__new__(LiveGraspNode)
    guard = ArmHealthGuard(
        stop_temperature_c=58.0,
        warn_temperature_c=50.0,
        lowstate_timeout_s=100.0,
        clock=lambda: 0.0,
    )
    hot = from_lowstate(_lowstate_motors(temperature=60), captured_at=0.0)
    guard.observe(hot, 0.0)
    node._arm_health_guard = guard

    class PendingFuture:
        def done(self):
            return False

    class PendingClient:
        def wait_for_service(self, timeout_sec=None):
            return True

        def call_async(self, request):
            return PendingFuture()

    monkeypatch.setattr(live_grasp.rclpy, "spin_once", lambda *args, **kwargs: None)
    with pytest.raises(LiveGraspError, match="arm health guard.*temperature"):
        node._call(PendingClient(), object(), 10.0,
                   "plan_kinematic_path (hot hold test)")


def test_refresh_scene_refreshes_lowstate_after_blocking_http(monkeypatch):
    """I-33: a 5-frame live-scene HTTP call must not leave /lowstate stale."""
    node = object.__new__(LiveGraspNode)
    now = time.monotonic()
    node.args = SimpleNamespace(
        scene_url="http://example/scene",
        scene_frames=5,
        scene_timeout=5.0,
        lowstate_timeout=1.0,
    )
    node.state = {name: 0.0 for name in WAIST_NAMES}
    node.state_names = set(WAIST_NAMES)
    node.body_state_at = now
    node.left_hand_state_at = now
    node.right_hand_state_at = now
    waits = []
    node._wait_for_arm_health = lambda timeout=5.0: waits.append(timeout)
    plan = {
        "scene": {
            "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
            "bottle": {
                "axis_base_xy": [0.40, -0.01],
                "body_radius_m": 0.0332,
                "cap_top_h_m": 0.181,
                "axis_source": "orange_cap",
            },
        }
    }
    live = {
        "ok": True,
        "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
        "bottle": {
            "axis_base_xy": [0.40, -0.01],
            "cap_top_h_m": 0.181,
            "axis_source": "orange_cap",
        },
    }
    monkeypatch.setattr(
        live_grasp, "fetch_live_scene", lambda *args, **kwargs: live
    )
    node.refresh_scene(plan, (0.40, -0.01, 0.0532), "startup")
    assert waits and waits[0] >= 2.0
    assert node._live_raw is live


def test_refresh_scene_retries_anchor_occlusion_but_not_table_drift(monkeypatch):
    """I-44: one transient orange-cap miss may be retried; table drift is not."""
    node = object.__new__(LiveGraspNode)
    node.args = SimpleNamespace(
        scene_url="http://example/scene",
        scene_frames=5,
        scene_timeout=5.0,
        lowstate_timeout=1.0,
        live_scene_anchor_retries=1,
        live_scene_anchor_retry_delay_s=0.0,
        live_table_angle_tol_deg=None,
    )
    node.state = {name: 0.0 for name in WAIST_NAMES}
    node.state_names = set(WAIST_NAMES)
    now = time.monotonic()
    node.body_state_at = now
    node.left_hand_state_at = now
    node.right_hand_state_at = now
    waits = []
    node._wait_for_arm_health = lambda timeout=5.0: waits.append(timeout)
    plan = {
        "scene": {
            "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
            "bottle": {
                "axis_base_xy": [0.40, -0.01],
                "body_radius_m": 0.0332,
                "cap_top_h_m": 0.181,
                "axis_source": "orange_cap",
            },
        }
    }
    occluded = {
        "ok": True,
        "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
        "bottle": {
            "axis_base_xy": [0.40, -0.01],
            "cap_top_h_m": 0.181,
            "axis_source": "body_known_radius",
        },
    }
    good = {
        "ok": True,
        "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
        "bottle": {
            "axis_base_xy": [0.40, -0.01],
            "cap_top_h_m": 0.181,
            "axis_source": "orange_cap",
        },
    }
    calls = []

    def fetch(*args, **kwargs):
        calls.append(1)
        return occluded if len(calls) == 1 else good

    monkeypatch.setattr(live_grasp, "fetch_live_scene", fetch)
    node.refresh_scene(plan, (0.40, -0.01, 0.0532), "descent pre-plan")
    assert len(calls) == 2
    assert node._live_raw is good
    assert waits  # lowstate refreshed after the blocking HTTP call

    # A real table move must abort on the first measurement: never retried.
    calls.clear()
    moved = dict(good)
    moved["table"] = {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.03}

    def fetch_moved(*args, **kwargs):
        calls.append(1)
        return moved

    monkeypatch.setattr(live_grasp, "fetch_live_scene", fetch_moved)
    with pytest.raises(LiveGraspError, match="table height differs"):
        node.refresh_scene(plan, (0.40, -0.01, 0.0532), "descent pre-plan")
    assert len(calls) == 1


def _timeout_retry_node(*, retries=2):
    node = object.__new__(LiveGraspNode)
    node.args = SimpleNamespace(
        scene_url="http://example/scene",
        scene_frames=5,
        scene_timeout=10.0,
        lowstate_timeout=1.0,
        live_scene_anchor_retries=retries,
        live_scene_anchor_retry_delay_s=0.0,
        live_table_angle_tol_deg=None,
    )
    node.state = {name: 0.0 for name in WAIST_NAMES}
    node.state_names = set(WAIST_NAMES)
    now = time.monotonic()
    node.body_state_at = now
    node.left_hand_state_at = now
    node.right_hand_state_at = now
    node._wait_for_arm_health = lambda timeout=5.0: None
    plan = {
        "scene": {
            "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
            "bottle": {
                "axis_base_xy": [0.40, -0.01],
                "body_radius_m": 0.0332,
                "cap_top_h_m": 0.181,
                "axis_source": "orange_cap",
            },
        }
    }
    good = {
        "ok": True,
        "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
        "bottle": {
            "axis_base_xy": [0.40, -0.01],
            "cap_top_h_m": 0.181,
            "axis_source": "orange_cap",
        },
    }
    return node, plan, good


def test_refresh_scene_retries_one_live_scene_timeout(monkeypatch, capsys):
    node, plan, good = _timeout_retry_node()
    calls = []

    def fetch(*args, **kwargs):
        calls.append(1)
        if len(calls) == 1:
            raise GuardRejected(
                "live scene service unreachable: <urlopen error timed out>"
            )
        return good

    monkeypatch.setattr(live_grasp, "fetch_live_scene", fetch)
    node.refresh_scene(plan, (0.40, -0.01, 0.0532), "descent pre-plan")
    assert len(calls) == 2
    assert node._live_raw is good
    assert "request timed out; retrying once" in capsys.readouterr().out


def test_refresh_scene_fails_after_a_second_live_scene_timeout(monkeypatch):
    node, plan, _good = _timeout_retry_node()
    calls = []

    def fetch(*args, **kwargs):
        calls.append(1)
        raise GuardRejected(
            "live scene service unreachable: <urlopen error timed out>"
        )

    monkeypatch.setattr(live_grasp, "fetch_live_scene", fetch)
    with pytest.raises(LiveGraspError, match="timed out"):
        node.refresh_scene(plan, (0.40, -0.01, 0.0532), "descent pre-plan")
    # Exactly one timeout retry: a persistent outage still fails closed
    # instead of holding the non-rest arm through three full timeouts.
    assert len(calls) == 2


def test_refresh_scene_does_not_retry_when_anchor_retries_are_disabled(monkeypatch):
    node, plan, _good = _timeout_retry_node(retries=0)
    calls = []

    def fetch(*args, **kwargs):
        calls.append(1)
        raise GuardRejected(
            "live scene service unreachable: <urlopen error timed out>"
        )

    monkeypatch.setattr(live_grasp, "fetch_live_scene", fetch)
    with pytest.raises(LiveGraspError, match="timed out"):
        node.refresh_scene(plan, (0.40, -0.01, 0.0532), "descent pre-plan")
    assert len(calls) == 1


def _anchor_fallback_node(*, grace: float, last_valid_age: float = 0.0):
    node = object.__new__(LiveGraspNode)
    node.args = SimpleNamespace(
        scene_url="http://example/scene",
        scene_frames=5,
        scene_timeout=5.0,
        lowstate_timeout=1.0,
        live_scene_anchor_retries=0,
        live_scene_anchor_retry_delay_s=0.0,
        live_scene_anchor_grace_s=grace,
        live_table_angle_tol_deg=4.0,
    )
    node.state = {name: 0.0 for name in WAIST_NAMES}
    node.state_names = set(WAIST_NAMES)
    now = time.monotonic()
    node.body_state_at = now
    node.left_hand_state_at = now
    node.right_hand_state_at = now
    node._wait_for_arm_health = lambda timeout=5.0: None
    node._last_valid_orange_bottle = {
        "axis_base_xy": [0.400, -0.010],
        "cap_top_h_m": 0.181,
        "axis_source": "orange_cap",
    }
    node._last_valid_orange_at = now - last_valid_age
    return node


def _anchor_fallback_plan_and_live():
    plan = {
        "scene": {
            "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
            "bottle": {
                "axis_base_xy": [0.400, -0.010],
                "body_radius_m": 0.0332,
                "cap_top_h_m": 0.181,
                "axis_source": "orange_cap",
            },
        }
    }
    occluded = {
        "ok": True,
        "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
        "bottle": {
            "axis_base_xy": [0.420, -0.025],
            "cap_top_h_m": 0.181,
            "axis_source": "body_known_radius",
        },
    }
    return plan, occluded


def test_refresh_scene_uses_bounded_last_valid_anchor_fallback(monkeypatch):
    """I-45: q_pre occlusion may reuse the last orange_cap with live table."""
    node = _anchor_fallback_node(grace=5.0)
    plan, occluded = _anchor_fallback_plan_and_live()
    monkeypatch.setattr(
        live_grasp, "fetch_live_scene", lambda *a, **k: dict(occluded)
    )
    live = node.refresh_scene(plan, (0.40, -0.01, 0.0532), "q_pre pre-plan")
    assert live["bottle"]["axis_source"] == "orange_cap"
    assert live["table"]["plane_offset"] == pytest.approx(-0.05)
    assert node._live_raw["bottle"]["axis_source"] == "orange_cap"


def test_refresh_scene_rejects_expired_last_valid_anchor(monkeypatch):
    node = _anchor_fallback_node(grace=5.0, last_valid_age=10.0)
    plan, occluded = _anchor_fallback_plan_and_live()
    monkeypatch.setattr(
        live_grasp, "fetch_live_scene", lambda *a, **k: dict(occluded)
    )
    with pytest.raises(LiveGraspError, match="orange cap not detected"):
        node.refresh_scene(plan, (0.40, -0.01, 0.0532), "q_pre pre-plan")


def _bottle_outlier_plan_and_live():
    plan, occluded = _anchor_fallback_plan_and_live()
    outlier = {
        "ok": True,
        "table": dict(occluded["table"]),
        "bottle": {
            "axis_base_xy": [0.430, -0.020],
            "cap_top_h_m": 0.181,
            "axis_source": "orange_cap",
        },
    }
    return plan, outlier


def test_refresh_scene_descending_bottle_outlier_uses_bounded_fallback(monkeypatch):
    """I-46: a spurious 30 mm cap jump during descent may use last valid."""
    node = _anchor_fallback_node(grace=5.0)
    plan, outlier = _bottle_outlier_plan_and_live()
    monkeypatch.setattr(
        live_grasp, "fetch_live_scene", lambda *a, **k: dict(outlier)
    )
    live = node.refresh_scene(plan, (0.40, -0.01, 0.0532), "descent pre-plan")
    assert live["bottle"]["axis_source"] == "orange_cap"
    assert live["bottle"]["axis_base_xy"] == pytest.approx([0.400, -0.010])


def test_refresh_scene_bottle_outlier_still_fails_closed_outside_descent(monkeypatch):
    for label in ("q_pre pre-plan", "resume descent startup", "startup"):
        node = _anchor_fallback_node(grace=5.0)
        plan, outlier = _bottle_outlier_plan_and_live()
        monkeypatch.setattr(
            live_grasp, "fetch_live_scene", lambda *a, **k: dict(outlier)
        )
        with pytest.raises(LiveGraspError, match="bottle centre differs"):
            node.refresh_scene(plan, (0.40, -0.01, 0.0532), label)


def test_descent_label_helper_is_narrow():
    assert live_grasp._is_descent_label("descent") is True
    assert live_grasp._is_descent_label("descent pre-plan") is True
    assert live_grasp._is_descent_label("Descent pre-plan") is True
    assert live_grasp._is_descent_label("resume descent startup") is False
    assert live_grasp._is_descent_label("q_pre pre-plan") is False
    assert live_grasp._is_descent_label("approach checkpoint 2/5") is False


def test_descent_target_correction_uses_table_angle_override():
    """I-45: 4 deg table-angle override also bounds target correction (<=4)."""
    theta = math.radians(2.5)
    node = object.__new__(LiveGraspNode)
    node.recipe = {
        "grasp_position": [0.400, -0.055, 0.070],
        "grasp_orientation_xyzw": [0.0, 0.866, 0.0, 0.5],
    }
    node._live_plan = {
        "scene": {
            "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
            "bottle": {"axis_base_xy": [0.400, -0.010]},
        }
    }
    node._live_scene = {
        "table": {
            "plane_normal": [math.sin(theta), 0.0, math.cos(theta)],
            "plane_offset": -0.05,
        },
        "bottle": {"axis_base_xy": [0.400, -0.010]},
    }
    node._last_target_correction = None
    node.args = SimpleNamespace(
        live_target_correction=True, live_table_angle_tol_deg=4.0
    )
    _pos, _ori, info = node._descent_target("descent")
    assert info["table_angle_deg"] == pytest.approx(2.5, abs=0.05)

    node.args = SimpleNamespace(
        live_target_correction=True, live_table_angle_tol_deg=None
    )
    with pytest.raises(LiveGraspError, match="table tilt"):
        node._descent_target("descent")


def test_open_hand_settle_defaults_and_sequence(monkeypatch):
    """I-44: wait briefly after opening the hand before the descent check."""
    args = build_parser().parse_args([])
    assert args.open_settle_s == 0.5
    assert args.live_scene_anchor_retries == 2
    assert args.live_scene_anchor_retry_delay_s == 0.4
    assert args.live_scene_anchor_grace_s == 0.0
    sleeps = []
    monkeypatch.setattr(live_grasp.time, "sleep", lambda value: sleeps.append(value))
    events = []

    class FakeNode:
        args = SimpleNamespace(open_settle_s=0.5)

        def approach(self, plan, hint):
            events.append("approach")
            return 1

        def ensure_state_valid(self, label):
            events.append(f"valid:{label}")

        def grip(self, closing):
            events.append("close" if closing else "open")
            return "grasped: fingers stalled" if closing else "open"

        def wait_for_fresh_state(self, timeout):
            events.append("fresh")

        def descend(self, plan, hint):
            events.append("descend")
            return 2

    live_grasp.run_live_grasp(FakeNode(), {}, (0.4, -0.01, 0.0532))
    assert sleeps == [0.5]
    assert events == [
        "approach",
        "valid:pre-grasp, hand closed",
        "open",
        "fresh",
        "valid:pre-grasp, hand open",
        "descend",
        "close",
    ]


def test_goal_tolerance_violation_is_accepted_only_for_small_approach_shortfall():
    accept = live_grasp.is_acceptable_goal_tolerance_violation
    assert accept("q_pre", 0.068, 0.08, 0.1) is True
    assert accept("approach checkpoint 2/5", 0.060, 0.08, 0.1) is True
    # Default 50 mrad tolerance does not accept a 68 mrad shortfall.
    assert accept("q_pre", 0.068, 0.05, 0.1) is False
    # Never for descent or other labels.
    assert accept("descent", 0.020, 0.08, 0.1) is False
    # Stale arm state or excessive error is refused.
    assert accept("q_pre", 0.068, 0.08, 2.0) is False
    assert accept("q_pre", None, 0.08, 0.1) is False
    assert accept("q_pre", 0.11, 0.20, 0.1) is False


def test_query_state_validity_refreshes_state_after_blocking_call(monkeypatch):
    """I-39: a blocking /check_state_validity call must not leave hand state stale."""
    from moveit_msgs.msg import RobotState

    node = object.__new__(LiveGraspNode)
    events = []
    monkeypatch.setattr(
        node, "wait_for_fresh_state",
        lambda timeout=5.0: events.append(("wait", timeout)),
    )
    monkeypatch.setattr(node, "_robot_state", lambda: RobotState())
    monkeypatch.setattr(node, "_planning_deadline", lambda: None)

    def fake_call(client, request, timeout, what, *, deadline=None):
        events.append(("call", what))
        return SimpleNamespace(valid=True)

    monkeypatch.setattr(node, "_call", fake_call)
    node.validity_client = object()
    result = node._query_state_validity("reused piece")
    assert result.valid is True
    assert [kind for kind, _ in events] == ["wait", "call", "wait"]
    assert events[1][1] == "check_state_validity (reused piece)"


def test_live_runner_hold_watchdog_and_planning_deadline():
    clock = [0.0]
    guard = ArmHealthGuard(
        lowstate_timeout_s=100.0,
        hold_timeout_s=60.0,
        absolute_timeout_s=180.0,
        clock=lambda: clock[0],
    )
    node = object.__new__(LiveGraspNode)
    node._arm_health_guard = guard
    # q=0 is far from the right-arm handover rest values.
    moving = from_lowstate(_lowstate_motors(q=0.0), captured_at=0.0)
    guard.observe(moving, 0.0)
    clock[0] = 10.0
    assert node._planning_deadline() == pytest.approx(60.0)
    guard.record_progress(5.0)
    clock[0] = 10.0
    assert node._planning_deadline() == pytest.approx(65.0)
    clock[0] = 66.0
    with pytest.raises(LiveGraspError, match="no progress"):
        node.require_arm_health("hold test")

    # Returning to rest clears the hold watchdog and the planning deadline.
    at_rest = from_lowstate(
        _lowstate_motors(joints=dict(HANDOVER_REST_Q)), captured_at=62.0
    )
    rest_guard = ArmHealthGuard(
        lowstate_timeout_s=100.0, clock=lambda: 62.0
    )
    rest_guard.observe(at_rest, 62.0)
    node._arm_health_guard = rest_guard
    assert node._planning_deadline() is None
    node.require_arm_health("rest test")


def test_main_rejects_unsafe_arm_health_thresholds(capsys):
    assert live_grasp_main(["--arm-temperature-stop", "86"]) == 2
    assert "invalid arm health thresholds" in capsys.readouterr().err
    assert live_grasp_main(["--arm-hold-timeout", "200"]) == 2
    assert "invalid arm health thresholds" in capsys.readouterr().err
    assert live_grasp_main(["--arm-absolute-timeout", "200"]) == 2
    assert "invalid arm health thresholds" in capsys.readouterr().err


def test_main_rejects_live_table_angle_override_above_the_cap(capsys):
    assert live_grasp_main(["--live-table-angle-tol-deg", "4.1"]) == 2
    assert "table-angle tolerance override" in capsys.readouterr().err
    assert live_grasp_main(["--live-table-angle-tol-deg", "0"]) == 2
    assert "table-angle tolerance override" in capsys.readouterr().err


def test_live_runner_per_channel_temperature_mode_is_plumbed():
    from g1_moveit.arm_health import validate_thresholds

    args = live_grasp.build_parser().parse_args([
        "--arm-casing-temperature-warn", "70",
        "--arm-casing-temperature-stop", "78",
        "--arm-winding-temperature-warn", "85",
        "--arm-winding-temperature-stop", "95",
    ])
    thresholds = validate_thresholds(
        **live_grasp._temperature_threshold_kwargs(args)
    )
    assert thresholds.per_channel is True
    assert thresholds.casing_stop_temperature_c == 78.0
    assert thresholds.winding_stop_temperature_c == 95.0
    legacy = live_grasp.build_parser().parse_args([])
    legacy_th = validate_thresholds(
        **live_grasp._temperature_threshold_kwargs(legacy)
    )
    assert legacy_th.per_channel is False
    assert legacy_th.stop_temperature_c == 85.0


def test_node_arm_health_guard_accepts_per_channel_thresholds():
    """I-43 regression: per-channel args crashed ArmHealthGuard.__init__.

    The 15:33 real run passed all per-channel flags and then failed with
    ``ArmHealthGuard.__init__() got an unexpected keyword argument
    'casing_stop_temperature_c'`` before the approach started.  The node must
    build the guard through ``validate_thresholds`` instead of splatting the
    raw per-channel kwargs.
    """
    args = live_grasp.build_parser().parse_args([
        "--arm-casing-temperature-warn", "70",
        "--arm-casing-temperature-stop", "78",
        "--arm-winding-temperature-warn", "85",
        "--arm-winding-temperature-stop", "95",
    ])
    guard = live_grasp._make_arm_health_guard(args)
    assert guard.thresholds.per_channel is True
    assert guard.thresholds.casing_stop_temperature_c == 78.0
    assert guard.thresholds.winding_stop_temperature_c == 95.0
    assert guard.thresholds.hold_timeout_s == pytest.approx(args.arm_hold_timeout)
    legacy = live_grasp.build_parser().parse_args([])
    legacy_guard = live_grasp._make_arm_health_guard(legacy)
    assert legacy_guard.thresholds.per_channel is False
    assert legacy_guard.thresholds.stop_temperature_c == 85.0


def test_retract_then_forward_descend_keeps_final_target_and_two_phases():
    """I-48: the open hand descends retracted, then moves forward to q_g."""
    node = object.__new__(LiveGraspNode)
    node.recipe = {
        "q_g": [0.40] * 7,
        "grasp_position": [0.40, -0.05, 0.06],
        "grasp_orientation_xyzw": [0.0, 0.866, 0.0, 0.5],
        "descent_retract_x_m": 0.04,
    }
    node.args = SimpleNamespace(
        checkpoint_tolerance=0.08,
        max_replans=8,
        max_total_segments=20,
        live_target_correction=True,
        plan_table_fallback_margin=0.01,
        start_tolerance=0.05,
    )
    current = [0.0] * 7
    events = []

    node.wait_for_fresh_state = lambda timeout=5.0: None
    node.require_arm_health = lambda label: None
    node.check_waist = lambda label: None
    node._arm_vector = lambda: list(current)
    node.refresh_scene = lambda plan, hint, label: None
    node._enforce_descent_scene_gate = lambda plan: None
    node.ensure_state_valid = lambda label: None
    node.prepare_planning_guard = lambda label, preferred_margin=None: 0.01
    node._descent_target = lambda label: (
        [0.40, -0.05, 0.06], [0.0, 0.866, 0.0, 0.5], None
    )
    node._descent_diagnostic_payload = lambda: {"arm_q": list(current)}
    node._write_diagnostics = lambda name, payload: None

    def plan_cartesian(label, target):
        position, _orientation = target
        events.append(("plan", label, tuple(position)))
        endpoint_q = [position[0]] * 7
        return [
            {"t": 0.0, "q": list(current)},
            {"t": 0.1, "q": endpoint_q},
        ]

    node._plan_cartesian = plan_cartesian
    node._split_pieces = lambda points, label: [{
        "points": points,
        "duration_s": 0.1,
        "validation": {"max_excursion_rad": 0.1},
    }]

    def execute_segment(points, label, plan, hint):
        events.append(("execute", label, tuple(points[-1]["q"])))
        current[:] = points[-1]["q"]

    node.execute_segment = execute_segment

    total = node.descend({}, (0.4, -0.01, 0.05))
    assert total == 2
    assert [event[1] for event in events if event[0] == "plan"] == [
        "descent_retract", "descent",
    ]
    retract_plan = next(e for e in events if e[0] == "plan" and e[1] == "descent_retract")
    forward_plan = next(e for e in events if e[0] == "plan" and e[1] == "descent")
    # 40 mm retracted vertical target, then forward to the un-retracted q_g.
    assert retract_plan[2][0] == pytest.approx(0.36)
    assert forward_plan[2][0] == pytest.approx(0.40)
    assert current[0] == pytest.approx(0.40)


def test_low_side_descend_lowers_right_then_moves_in():
    """I-52: open hand goes down at the right side, then laterally in."""
    node = object.__new__(LiveGraspNode)
    node.recipe = {
        "q_g": [0.40] * 7,
        "grasp_position": [0.40, -0.05, 0.06],
        "grasp_orientation_xyzw": [0.0, 0.866, 0.0, 0.5],
        "descent_retract_x_m": 0.0,
        "side_approach": True,
        "side_approach_right_m": 0.14,
        "side_approach_low_up_m": 0.03,
    }
    node.args = SimpleNamespace(
        checkpoint_tolerance=0.08,
        max_replans=8,
        max_total_segments=20,
        live_target_correction=True,
        plan_table_fallback_margin=0.01,
        start_tolerance=0.05,
    )
    current = [0.0] * 7
    events = []

    node.wait_for_fresh_state = lambda timeout=5.0: None
    node.require_arm_health = lambda label: None
    node.check_waist = lambda label: None
    node._arm_vector = lambda: list(current)
    node.refresh_scene = lambda plan, hint, label: None
    node._enforce_descent_scene_gate = lambda plan: None
    node.ensure_state_valid = lambda label: None
    node.prepare_planning_guard = lambda label, preferred_margin=None: 0.01
    node._descent_target = lambda label: (
        [0.40, -0.05, 0.06], [0.0, 0.866, 0.0, 0.5], None
    )
    node._descent_diagnostic_payload = lambda: {"arm_q": list(current)}
    node._write_diagnostics = lambda name, payload: None

    def plan_cartesian(label, target):
        position, _orientation = target
        events.append(("plan", label, tuple(position)))
        endpoint_q = [position[0]] * 7
        return [
            {"t": 0.0, "q": list(current)},
            {"t": 0.1, "q": endpoint_q},
        ]

    node._plan_cartesian = plan_cartesian
    node._split_pieces = lambda points, label: [{
        "points": points,
        "duration_s": 0.1,
        "validation": {"max_excursion_rad": 0.1},
    }]

    def execute_segment(points, label, plan, hint):
        events.append(("execute", label, tuple(points[-1]["q"])))
        current[:] = points[-1]["q"]

    node.execute_segment = execute_segment

    total = node.descend({}, (0.4, -0.01, 0.05))
    assert total == 2
    assert [event[1] for event in events if event[0] == "plan"] == [
        "descent_side", "descent",
    ]
    side_plan = next(e for e in events if e[0] == "plan" and e[1] == "descent_side")
    in_plan = next(e for e in events if e[0] == "plan" and e[1] == "descent")
    # Side-low waypoint: 140 mm right and 30 mm above the grasp target.
    assert side_plan[2] == pytest.approx((0.40, -0.19, 0.09))
    assert in_plan[2] == pytest.approx((0.40, -0.05, 0.06))
    assert current[0] == pytest.approx(0.40)


def test_plain_descend_stays_single_phase_without_retract_field():
    node = object.__new__(LiveGraspNode)
    node.recipe = {
        "q_g": [0.2] * 7,
        "grasp_position": [0.4, -0.05, 0.06],
        "grasp_orientation_xyzw": [0.0, 0.866, 0.0, 0.5],
    }
    node.args = SimpleNamespace(
        checkpoint_tolerance=0.08,
        max_replans=8,
        max_total_segments=20,
        live_target_correction=False,
        plan_table_fallback_margin=0.01,
        start_tolerance=0.05,
    )
    current = [0.2] * 7
    plans = []
    node.wait_for_fresh_state = lambda timeout=5.0: None
    node.require_arm_health = lambda label: None
    node.check_waist = lambda label: None
    node._arm_vector = lambda: list(current)
    node._descent_diagnostic_payload = lambda: {"arm_q": list(current)}
    node._write_diagnostics = lambda name, payload: None
    node._enforce_descent_scene_gate = lambda plan: None
    node.ensure_state_valid = lambda label: None
    node.prepare_planning_guard = lambda label, preferred_margin=None: 0.01
    node._descent_target = lambda label: (
        [0.4, -0.05, 0.06], [0.0, 0.866, 0.0, 0.5], None
    )
    node.refresh_scene = lambda plan, hint, label: plans.append(("scene", label))
    node._plan_cartesian = lambda label, target: plans.append(("plan", label)) or [
        {"t": 0.0, "q": list(current)},
        {"t": 0.1, "q": [0.2] * 7},
    ]
    node._split_pieces = lambda points, label: [{
        "points": [{"t": 0.1, "q": [0.2] * 7}],
        "duration_s": 0.1,
        "validation": {"max_excursion_rad": 0.1},
    }]
    node.execute_segment = lambda points, label, plan, hint: None
    assert node.descend({}, (0.4, -0.01, 0.05)) == 0
    # Already at q_g with correction disabled: the existing fast path prints
    # "reached grasp pose" and performs no scene check or motion.
    assert plans == []


def _right_hand_motor_msg(*, thumb_mode=1, thumb_motorstate=0):
    motors = [
        SimpleNamespace(mode=1, motorstate=0, q=0.0, dq=0.0)
        for _ in range(7)
    ]
    motors[2] = SimpleNamespace(
        mode=thumb_mode, motorstate=thumb_motorstate, q=-0.153, dq=0.0
    )
    return SimpleNamespace(motor_state=motors)


def test_right_hand_motor_state_records_a_protection_fault():
    """I-57: /dex3/right/state mode/motorstate must reach the runner."""
    node = object.__new__(LiveGraspNode)
    node._right_hand_motor_at = None
    node._last_right_hand_faults = ()
    node._on_right_hand_state(
        _right_hand_motor_msg(thumb_mode=0, thumb_motorstate=512)
    )
    faults = node._right_hand_motor_fault_list()
    assert [(f.name, f.mode, f.motorstate) for f in faults] == [
        ("thumb_2", 0, 512)
    ]
    assert node._right_hand_motor_state_fresh()

    node._on_right_hand_state(_right_hand_motor_msg())
    assert node._right_hand_motor_fault_list() == ()


def test_check_right_hand_motor_health_refuses_a_faulted_hand():
    node = object.__new__(LiveGraspNode)
    node._right_hand_motor_at = time.monotonic()
    node._right_hand_motor_modes = (1, 1, 0, 1, 1, 1, 1)
    node._right_hand_motorstates = (0, 0, 512, 0, 0, 0, 0)
    node._right_hand_faults = ()
    node._wait_for_right_hand_motor_state = lambda: None
    node._on_right_hand_state(
        _right_hand_motor_msg(thumb_mode=0, thumb_motorstate=512)
    )
    with pytest.raises(LiveGraspError, match="thumb_2.*motorstate=512"):
        node.check_right_hand_motor_health("startup")


def _grip_test_node():
    node = object.__new__(LiveGraspNode)
    node.motion_session = _attached_session()
    node.args = SimpleNamespace(hand_timeout=10.0)
    node.grip_client = object()
    node._arm_health_guard = SimpleNamespace(record_progress=lambda *a: None)
    node._planning_deadline = lambda: None
    node.require_arm_health = lambda label: None
    return node


def test_grip_close_is_refused_before_sending_when_a_motor_is_faulted():
    node = _grip_test_node()
    checks = []

    def fault(label):
        checks.append(label)
        raise LiveGraspError("right hand motor fault (before close): thumb_2")

    def must_not_send(*args, **kwargs):
        raise AssertionError("close must not be sent to a faulted hand")

    node.check_right_hand_motor_health = fault
    node._call = must_not_send
    with pytest.raises(LiveGraspError, match="motor fault"):
        node._grip(True)
    assert checks == ["before close"]


def test_grip_open_is_allowed_with_a_preexisting_fault_for_release():
    """release-hand must still be able to open the healthy fingers."""
    node = _grip_test_node()
    node._right_hand_motor_at = 0.0
    waits = []
    node._wait_for_right_hand_motor_state = lambda: waits.append(1)
    node.check_right_hand_motor_health = lambda label: (_ for _ in ()).throw(
        AssertionError("open must not run the close-only motor gate")
    )
    node._spin_for = lambda seconds: None
    node.wait_for_fresh_state = lambda timeout: None
    node._call = lambda *args, **kwargs: SimpleNamespace(
        success=True,
        message=(
            "open (err 0.15 rad); hand fault present: "
            "thumb_2 (index 2) mode=0 motorstate=512"
        ),
    )
    message = node._grip(False)
    assert message.startswith("open")
    assert "hand fault present" in message
    assert waits


def test_post_grasp_hold_arg_defaults_to_zero():
    assert build_parser().parse_args([]).post_grasp_hold_s == 0.0
    assert build_parser().parse_args(
        ["--post-grasp-hold-s", "5"]
    ).post_grasp_hold_s == 5.0


def test_hold_grasp_fails_if_a_motor_faults_during_the_hold(monkeypatch):
    """I-58: a fault during the 5 s hold must fail before EXECUTE_OK."""
    from g1_moveit.hand_bridge import motor_faults

    node = object.__new__(LiveGraspNode)
    node._right_hand_motor_at = time.monotonic()
    node._right_hand_motor_modes = (1,) * 7
    node._right_hand_motorstates = (0,) * 7
    node._right_hand_faults = ()
    node.require_arm_health = lambda label: None
    node.check_right_hand_motor_health = lambda label: None
    calls = {"n": 0}

    def spin_once(node_arg, timeout_sec=0.05):
        calls["n"] += 1
        modes = [1] * 7
        motorstates = [0] * 7
        modes[2] = 0
        motorstates[2] = 512
        node._right_hand_faults = motor_faults(modes, motorstates)
        node._right_hand_motor_at = time.monotonic()

    monkeypatch.setattr(live_grasp.rclpy, "spin_once", spin_once)
    with pytest.raises(LiveGraspError, match="during grasp hold.*thumb_2"):
        node.hold_grasp(2.0)
    assert calls["n"] >= 1


def test_hold_grasp_completes_when_motors_stay_healthy(monkeypatch):
    node = object.__new__(LiveGraspNode)
    node._right_hand_motor_at = time.monotonic()
    node._right_hand_motor_modes = (1,) * 7
    node._right_hand_motorstates = (0,) * 7
    node._right_hand_faults = ()
    node.require_arm_health = lambda label: None
    checked = []
    node.check_right_hand_motor_health = lambda label: checked.append(label)

    def spin_once(node_arg, timeout_sec=0.05):
        node._right_hand_motor_at = time.monotonic()

    monkeypatch.setattr(live_grasp.rclpy, "spin_once", spin_once)
    node.hold_grasp(0.15)
    assert checked == ["after grasp hold"]


def test_hold_grasp_fails_when_motor_state_goes_stale(monkeypatch):
    node = object.__new__(LiveGraspNode)
    node._right_hand_motor_at = time.monotonic() - 5.0
    node._right_hand_motor_modes = (1,) * 7
    node._right_hand_motorstates = (0,) * 7
    node._right_hand_faults = ()
    node.require_arm_health = lambda label: None
    node.check_right_hand_motor_health = lambda label: None
    monkeypatch.setattr(
        live_grasp.rclpy, "spin_once", lambda *args, **kwargs: None
    )
    with pytest.raises(LiveGraspError, match="motor state.*stale.*grasp hold"):
        node.hold_grasp(0.2)


def test_live_runner_holds_the_grasp_before_reporting_complete(monkeypatch):
    events = []

    class FakeNode:
        args = SimpleNamespace(open_settle_s=0.0)

        def approach(self, plan, hint):
            events.append("approach")
            return 1

        def ensure_state_valid(self, label):
            events.append(f"valid:{label}")

        def grip(self, closing):
            events.append("close" if closing else "open")
            return "grasped: fingers stalled 0.35 rad short" if closing else "open"

        def wait_for_fresh_state(self, timeout):
            events.append("fresh")

        def descend(self, plan, hint):
            events.append("descend")
            return 2

        def hold_grasp(self, hold_s):
            events.append(f"hold:{hold_s}")

    live_grasp.run_live_grasp(
        FakeNode(), {}, (0.4, -0.01, 0.0532), hold_s=5.0
    )
    assert events[-2:] == ["close", "hold:5.0"]
