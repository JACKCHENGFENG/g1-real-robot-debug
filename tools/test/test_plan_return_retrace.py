"""CLI tests for retrace-mode right-arm returns (MoveIt/ROS seams faked)."""

from __future__ import annotations

import copy
import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import plan_return as pr  # noqa: E402
from g1_core.artifacts import verify_artifact  # noqa: E402
from g1_moveit import retrace as rt  # noqa: E402
from g1_moveit.hand_bridge import CLOSED  # noqa: E402
from g1_moveit.retrace import DEFAULT_REST_Q  # noqa: E402
from g1_moveit.runtime_guard import validate_scene_for_plan  # noqa: E402

FORWARD_PLAN = WS / "tools" / "fixtures" / "moveit_plan_staged.json"
SCENE_FIXTURE = WS / "tools" / "fixtures" / "bottle_scene.json"


def _scene_now() -> dict:
    scene = json.loads(SCENE_FIXTURE.read_text(encoding="utf-8"))
    scene["measured_at"] = datetime.now().astimezone().isoformat(timespec="seconds")
    return scene


def _pose_at(q_arm, hand_right=None) -> tuple[list[float], dict]:
    plan = json.loads(FORWARD_PLAN.read_text(encoding="utf-8"))
    start = plan["start_state"]["positions"]
    pose = list(start[:29])
    pose[22:29] = [float(v) for v in q_arm]
    hands = {
        "left": list(start[29:36]),
        "right": list(hand_right if hand_right is not None else CLOSED["right"]),
    }
    return pose, hands


@pytest.fixture
def retrace_fixtures(tmp_path, monkeypatch):
    plan = json.loads(FORWARD_PLAN.read_text(encoding="utf-8"))
    fix = tmp_path / "fixtures"
    fix.mkdir()
    pose, hands = _pose_at(plan["target"]["q_pre"])
    (fix / "current_pose.json").write_text(
        json.dumps({"q": pose}), encoding="utf-8"
    )
    (fix / "current_hands.json").write_text(json.dumps(hands), encoding="utf-8")
    monkeypatch.setattr(pr, "FIX", fix)
    monkeypatch.setattr(pr, "acquire_live_scene", lambda *a, **k: _scene_now())
    return fix, plan, pose, hands


def _fake_retrace_plan(calls):
    def fake(scene, guards, **kwargs):
        path = kwargs["retrace_path"]
        calls.append({
            "guards": [float(g["top_margin_m"]) for g in guards],
            "path": path,
            "arm": list(kwargs["arm"]),
            "start_state_names": list(kwargs["start_state_names"]),
            "start_state_positions": list(kwargs["start_state_positions"]),
        })
        bridge_stage = None
        if path.bridge_kind == "moveit":
            points = [
                {"t": 0.0, "q": list(path.current_q)},
                {"t": 0.25, "q": [(a + b) / 2.0 for a, b in zip(path.current_q, path.start_q)]},
                {"t": 0.5, "q": list(path.start_q)},
            ]
            bridge_stage = rt.bridge_stage_from_points(
                points, hand_state=path.bridge_hand_state
            )
        report = {
            "guard_candidates_m": [float(g["top_margin_m"]) for g in guards],
            "selected_guard_margin_m": float(guards[0]["top_margin_m"]),
            "tried": [{"margin_m": float(guards[0]["top_margin_m"]), "errors": []}],
            "points_checked": 3,
            "bridge_kind": path.bridge_kind,
            "bridge_planned": bridge_stage is not None,
            "hand_state": path.stage_hand_states(),
        }
        return dict(guards[0]), bridge_stage, report

    return fake


def test_main_retrace_builds_reverse_approach_plan(
    tmp_path, monkeypatch, retrace_fixtures, capsys
):
    fix, forward, _pose, _hands = retrace_fixtures
    calls = []
    monkeypatch.setattr(pr, "plan_retrace_with_moveit", _fake_retrace_plan(calls))
    out = tmp_path / "return_plan.json"
    scene_out = tmp_path / "return_scene.json"
    rc = pr.main([
        "--retrace-plan", str(FORWARD_PLAN),
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert len(calls) == 1
    assert calls[0]["guards"] == pytest.approx([0.20, 0.18, 0.15])
    assert calls[0]["path"].mode == "approach"
    assert len(calls[0]["start_state_names"]) == 43
    assert "retrace plan: mode=approach" in captured.out
    assert "retrace_bridge" in captured.out
    assert "retrace_approach" in captured.out
    assert "retrace total duration" in captured.out
    assert "scene source: live" in captured.out

    plan = json.loads(out.read_text(encoding="utf-8"))
    scene_doc = json.loads(scene_out.read_text(encoding="utf-8"))
    verify_artifact(plan, expected_kind="return_plan")
    verify_artifact(scene_doc, expected_kind="scene")

    assert plan["recovery"] is True
    assert plan["scene_occluded_return"] is True
    assert "reverse replay" in plan["method"]
    assert plan["reason"] == "same-stack right-arm retrace return"
    assert plan["target"]["right_arm_q"] == pytest.approx(list(DEFAULT_REST_Q))
    assert plan["table_guard"]["top_margin_m"] == pytest.approx(0.20)
    # Retrace reuses the prepared approach guard's exact x/y extents; the
    # normal return's extra 8 mm x_min pushed valid forward points into the
    # table (offline 2026-12-19 validation).
    forward_guard = forward["approach_table_guard"]
    for key in ("x_min", "x_max", "y_min", "y_max"):
        assert plan["table_guard"][key] == pytest.approx(forward_guard[key])
    names = [stage["name"] for stage in plan["stages"]]
    assert names == ["retrace_bridge", "retrace_approach", "return_to_rest"]
    assert plan["hand_actions"] == [
        {"side": "right", "action": "close", "after": "return_to_rest"}
    ]
    # Reverse approach starts at the prepared q_pre and ends at rest.
    reverse_stage = plan["stages"][1]
    assert reverse_stage["hand_state"] == "closed"
    # The fixture is the plan prepared for the current scene; its approach is
    # split into a variable number of pieces (5, 6, ...) depending on the
    # scene/geometry, so never hard-code the piece count here.
    approach_pieces = forward["stages"][0]["segments"]
    assert len(approach_pieces) >= 1
    assert reverse_stage["segments"][0]["name"].startswith(
        f"retrace_approach_closed_{len(approach_pieces)}"
    )
    assert plan["stages"][-1]["points"][-1]["q"] == pytest.approx(
        list(DEFAULT_REST_Q)
    )
    assert len(plan["start_state"]["joint_names"]) == 43
    assert len(plan["start_state"]["positions"]) == 43

    retrace = plan["retrace"]
    assert retrace["enabled"] is True
    assert retrace["mode"] == "approach"
    assert retrace["bridge_kind"] == "linear"
    assert retrace["source_plan"] == str(FORWARD_PLAN)
    assert retrace["source_plan_artifact_id"] == forward["artifact_id"]
    assert retrace["selected_guard_margin_m"] == pytest.approx(0.20)
    assert retrace["guard_candidates_m"] == pytest.approx([0.20, 0.18, 0.15])
    assert retrace["moveit_validation"]["points_checked"] == 3
    assert retrace["bridge_duration_s"] == pytest.approx(0.25)
    expected_path = rt.build_retrace_path(
        forward,
        forward["target"]["q_pre"],
        rest_q=list(DEFAULT_REST_Q),
        current_right_hand_q=CLOSED["right"],
    )
    assert retrace["total_duration_s"] == pytest.approx(
        expected_path.total_duration_s, abs=0.02
    )

    # The retrace plan passes run_staged_plan's scene gate under its chosen
    # raised guard and the cached-scene window is not needed for a live plan.
    report = validate_scene_for_plan(plan, scene_doc)
    assert report["table_margin_m"] == pytest.approx(0.20)


def test_main_retrace_open_hand_inserts_prepare_close(
    tmp_path, monkeypatch, capsys
):
    fix = tmp_path / "fixtures"
    fix.mkdir()
    forward = json.loads(FORWARD_PLAN.read_text(encoding="utf-8"))
    pose, hands = _pose_at(forward["target"]["q_pre"], hand_right=[0.0] * 7)
    (fix / "current_pose.json").write_text(json.dumps({"q": pose}), encoding="utf-8")
    (fix / "current_hands.json").write_text(json.dumps(hands), encoding="utf-8")
    monkeypatch.setattr(pr, "FIX", fix)
    monkeypatch.setattr(pr, "acquire_live_scene", lambda *a, **k: _scene_now())
    calls = []
    monkeypatch.setattr(pr, "plan_retrace_with_moveit", _fake_retrace_plan(calls))
    out = tmp_path / "return_plan.json"
    rc = pr.main([
        "--retrace-plan", str(FORWARD_PLAN),
        "--out", str(out),
        "--scene-out", str(tmp_path / "scene.json"),
    ])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    plan = json.loads(out.read_text(encoding="utf-8"))
    assert [stage["name"] for stage in plan["stages"]] == [
        "retrace_prepare",
        "retrace_bridge",
        "retrace_approach",
        "return_to_rest",
    ]
    assert plan["stages"][0]["hand_state"] == "current"
    assert plan["hand_actions"] == [
        {"side": "right", "action": "close", "after": "retrace_prepare"},
        {"side": "right", "action": "close", "after": "return_to_rest"},
    ]
    assert calls[0]["path"].hand_is_closed_at_start is False


def test_main_retrace_uses_cached_scene_fallback(
    tmp_path, monkeypatch, retrace_fixtures, capsys
):
    fix, _forward, _pose, _hands = retrace_fixtures
    scene = json.loads(SCENE_FIXTURE.read_text(encoding="utf-8"))
    scene["measured_at"] = (
        datetime.now().astimezone() - timedelta(seconds=300)
    ).isoformat(timespec="seconds")
    fallback = tmp_path / "bottle_scene.json"
    fallback.write_text(json.dumps(scene), encoding="utf-8")

    def fail_live(*args, **kwargs):
        raise RuntimeError("live scene service unreachable: HTTP Error 400")

    monkeypatch.setattr(pr, "acquire_live_scene", fail_live)
    calls = []
    monkeypatch.setattr(pr, "plan_retrace_with_moveit", _fake_retrace_plan(calls))
    out = tmp_path / "return_plan.json"
    scene_out = tmp_path / "return_scene.json"
    rc = pr.main([
        "--retrace-plan", str(FORWARD_PLAN),
        "--fallback-scene", str(fallback),
        "--fallback-scene-max-age-s", "1800",
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert "WARNING: live scene unavailable" in captured.err
    plan = json.loads(out.read_text(encoding="utf-8"))
    scene_doc = json.loads(scene_out.read_text(encoding="utf-8"))
    verify_artifact(plan, expected_kind="return_plan")
    assert plan["scene_source"] == "cached_fallback"
    assert plan["fallback_scene"]["max_age_s"] == 1800.0
    assert plan["retrace"]["source_plan_artifact_id"] == _forward["artifact_id"]
    # The cached scene gate needs the fallback window, which return_right_arm.sh
    # mirrors from the plan artifact.
    report = validate_scene_for_plan(plan, scene_doc, max_age_s=1800.0)
    assert report["table_margin_m"] == pytest.approx(0.20)


def test_main_retrace_live_guard_mismatch_falls_back_to_prepared_scene(
    tmp_path, monkeypatch, capsys
):
    """I-44: a live table edge closer than the prepared guard must not leave
    the arm engaged; the prepared cached scene is used instead (with warning)."""
    now = datetime.now().astimezone().isoformat(timespec="seconds")
    forward = json.loads(FORWARD_PLAN.read_text(encoding="utf-8"))
    plan = copy.deepcopy(forward)
    plan["scene"]["measured_at"] = now
    plan["created_at"] = now
    plan.pop("artifact_id", None)
    forward_path = tmp_path / "forward_plan.json"
    forward_path.write_text(json.dumps(plan), encoding="utf-8")
    fallback = tmp_path / "prepared_scene.json"
    fallback.write_text(json.dumps(plan["scene"]), encoding="utf-8")

    fix = tmp_path / "fixtures"
    fix.mkdir()
    pose, hands = _pose_at(plan["target"]["q_pre"])
    (fix / "current_pose.json").write_text(json.dumps({"q": pose}), encoding="utf-8")
    (fix / "current_hands.json").write_text(json.dumps(hands), encoding="utf-8")
    monkeypatch.setattr(pr, "FIX", fix)

    live = copy.deepcopy(plan["scene"])
    live["measured_at"] = now
    live["table"]["x_min"] = float(
        plan["approach_table_guard"]["x_min"]
    ) - 0.008
    monkeypatch.setattr(pr, "acquire_live_scene", lambda *a, **k: live)
    calls = []
    monkeypatch.setattr(pr, "plan_retrace_with_moveit", _fake_retrace_plan(calls))

    out = tmp_path / "return_plan.json"
    scene_out = tmp_path / "return_scene.json"
    rc = pr.main([
        "--retrace-plan", str(forward_path),
        "--fallback-scene", str(fallback),
        "--fallback-scene-max-age-s", "1800",
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert "cannot be covered by the prepared retrace guard" in captured.err
    assert "falling back to cached prepared scene" in captured.err
    assert len(calls) == 1
    return_plan = json.loads(out.read_text(encoding="utf-8"))
    scene_doc = json.loads(scene_out.read_text(encoding="utf-8"))
    verify_artifact(return_plan, expected_kind="return_plan")
    verify_artifact(scene_doc, expected_kind="scene")
    assert return_plan["scene_source"] == "cached_fallback"
    assert "incompatible with the retrace guard" in return_plan["live_scene_error"]
    assert return_plan["table_guard"]["x_min"] == pytest.approx(
        plan["approach_table_guard"]["x_min"]
    )
    # The fallback is the forward plan's own prepared scene, so the normal
    # scene gate accepts it (no relaxation of the guard itself).
    validate_scene_for_plan(return_plan, scene_doc, max_age_s=1800.0)

    # --require-live-scene still fails closed on the same mismatch.
    out2 = tmp_path / "return_plan2.json"
    rc2 = pr.main([
        "--retrace-plan", str(forward_path),
        "--fallback-scene", str(fallback),
        "--require-live-scene",
        "--out", str(out2),
        "--scene-out", str(tmp_path / "scene2.json"),
    ])
    captured2 = capsys.readouterr()
    assert rc2 == 1
    assert "does not cover the measured table edge" in captured2.err
    assert not out2.exists()


def test_main_retrace_time_scale_and_moveit_bridge(
    tmp_path, monkeypatch, capsys
):
    fix = tmp_path / "fixtures"
    fix.mkdir()
    forward = json.loads(FORWARD_PLAN.read_text(encoding="utf-8"))
    # Off the path enough to request an OMPL bridge: move q_pre's first joint
    # away from the descent direction (descent goes toward less-negative
    # shoulder pitch), so the approach path stays the nearer path.
    q = list(forward["target"]["q_pre"])
    q[0] -= 0.15
    pose, hands = _pose_at(q)
    (fix / "current_pose.json").write_text(json.dumps({"q": pose}), encoding="utf-8")
    (fix / "current_hands.json").write_text(json.dumps(hands), encoding="utf-8")
    monkeypatch.setattr(pr, "FIX", fix)
    monkeypatch.setattr(pr, "acquire_live_scene", lambda *a, **k: _scene_now())
    calls = []
    monkeypatch.setattr(pr, "plan_retrace_with_moveit", _fake_retrace_plan(calls))
    out = tmp_path / "return_plan.json"
    rc = pr.main([
        "--retrace-plan", str(FORWARD_PLAN),
        "--retrace-time-scale", "2.0",
        "--out", str(out),
        "--scene-out", str(tmp_path / "scene.json"),
    ])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    plan = json.loads(out.read_text(encoding="utf-8"))
    assert plan["retrace"]["bridge_kind"] == "moveit"
    assert plan["retrace"]["time_scale"] == pytest.approx(2.0)
    assert calls[0]["path"].time_scale == pytest.approx(2.0)
    assert plan["retrace"]["reverse_duration_s"] == pytest.approx(
        calls[0]["path"].reverse_duration_s, abs=0.002
    )
    assert plan["retrace"]["reverse_duration_s"] > 25.0
    names = [stage["name"] for stage in plan["stages"]]
    assert names[0] == "retrace_bridge"
    assert "retrace_approach" in names
    assert plan["retrace"]["stage_names"] == names
    assert plan["retrace"]["stage_hand_states"][0] == "closed"


def test_main_retrace_descent_uses_low_guard_and_reverse_descent(
    tmp_path, monkeypatch, capsys
):
    fix = tmp_path / "fixtures"
    fix.mkdir()
    forward = json.loads(FORWARD_PLAN.read_text(encoding="utf-8"))
    pose, hands = _pose_at(forward["target"]["q_g"], hand_right=[0.0] * 7)
    (fix / "current_pose.json").write_text(json.dumps({"q": pose}), encoding="utf-8")
    (fix / "current_hands.json").write_text(json.dumps(hands), encoding="utf-8")
    monkeypatch.setattr(pr, "FIX", fix)
    monkeypatch.setattr(pr, "acquire_live_scene", lambda *a, **k: _scene_now())
    calls = []
    monkeypatch.setattr(pr, "plan_retrace_with_moveit", _fake_retrace_plan(calls))
    out = tmp_path / "return_plan.json"
    rc = pr.main([
        "--retrace-plan", str(FORWARD_PLAN),
        "--out", str(out),
        "--scene-out", str(tmp_path / "scene.json"),
    ])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    plan = json.loads(out.read_text(encoding="utf-8"))
    assert calls[0]["guards"] == pytest.approx([0.02])
    assert plan["table_guard"]["top_margin_m"] == pytest.approx(0.02)
    assert plan["table_guard"]["x_min"] == pytest.approx(
        forward["table_guard"]["x_min"]
    )
    names = [stage["name"] for stage in plan["stages"]]
    assert names[-3:] == ["retrace_descent", "retrace_approach", "return_to_rest"]
    assert plan["hand_actions"] == [
        {"side": "right", "action": "close", "after": "retrace_descent"},
        {"side": "right", "action": "close", "after": "return_to_rest"},
    ]


def test_retrace_guard_template_must_cover_the_measured_table_edge():
    scene = json.loads(SCENE_FIXTURE.read_text(encoding="utf-8"))
    bad_guard = {
        "enabled": True,
        "x_min": float(scene["table"]["x_min"]) + 0.01,
        "x_max": 1.2,
        "y_min": -1.0,
        "y_max": 1.0,
        "top_margin_m": 0.2,
    }
    with pytest.raises(pr.ReturnPlanError, match="does not cover"):
        pr.build_retrace_guards(
            scene,
            [0.2],
            forward_plan={"approach_table_guard": bad_guard},
            mode="approach",
        )


def test_main_retrace_fails_closed_when_moveit_rejects(
    tmp_path, monkeypatch, retrace_fixtures, capsys
):
    fix, _forward, _pose, _hands = retrace_fixtures

    def fail_plan(*args, **kwargs):
        raise pr.ReturnPlanError(
            "retrace path was rejected in MoveIt under every candidate guard"
        )

    monkeypatch.setattr(pr, "plan_retrace_with_moveit", fail_plan)
    out = tmp_path / "return_plan.json"
    scene_out = tmp_path / "scene.json"
    rc = pr.main([
        "--retrace-plan", str(FORWARD_PLAN),
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 1
    assert "retrace path was rejected in MoveIt" in captured.err
    assert not out.exists()
    assert not scene_out.exists()


def test_main_retrace_rejects_unusable_forward_plan(
    tmp_path, monkeypatch, retrace_fixtures, capsys
):
    fix, _forward, _pose, _hands = retrace_fixtures
    bad = tmp_path / "bad_plan.json"
    bad.write_text(json.dumps({"stages": []}), encoding="utf-8")
    rc = pr.main([
        "--retrace-plan", str(bad),
        "--out", str(tmp_path / "return_plan.json"),
        "--scene-out", str(tmp_path / "scene.json"),
    ])
    captured = capsys.readouterr()
    assert rc == 1
    assert "retrace" in captured.err.lower() or "forward plan" in captured.err.lower()


def test_return_script_defaults_to_retrace_forward_plan():
    script = (WS / "scripts" / "return_right_arm.sh").read_text(encoding="utf-8")
    assert 'RETRACE_PLAN_PATH="tools/fixtures/moveit_plan_staged.json"' in script
    # I-56: --release-hand is consumed by the wrapper; remaining args pass through.
    assert '--retrace-plan "$RETRACE_PLAN_PATH"' in script
    assert 'PASSTHRU[@]' in script
    assert "--release-hand" in script
    assert "ros2 service call /g1_hand/right/grip" in script
    assert "--skip-live-scene-recovery" in script
    # I-57: home_hands may fail (e.g. a faulted finger) after the arm itself
    # reached rest; the fixtures must still be refreshed before returning its
    # exit code, otherwise the next preflight sees stale non-rest fixtures.
    assert "HAND_RC=0" in script
    assert "python3 tools/home_hands.py --side right || HAND_RC=$?" in script
    home = script.index("python3 tools/home_hands.py --side right || HAND_RC=$?")
    pose = script.rindex("python3 tools/save_pose.py >/dev/null")
    hands = script.rindex("python3 tools/save_hand_state.py >/dev/null")
    hand_exit = script.rindex('exit "$HAND_RC"')
    assert home < pose < hands < hand_exit
