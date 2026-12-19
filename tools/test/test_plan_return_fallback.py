"""Tests for tools/plan_return.py occluded/live-scene fallback (no robot/ROS).

The pure helpers and the CLI/main wiring are exercised with fake live-scene
and MoveIt-planning seams, plus one localhost HTTP 400 server that reproduces
the incident I-28 ``live_scene_server`` occlusion response.
"""

from __future__ import annotations

import json
import sys
import threading
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

import pytest

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import plan_return as pr  # noqa: E402
from g1_core import deployment  # noqa: E402
from g1_core.artifacts import verify_artifact  # noqa: E402
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE  # noqa: E402
from g1_moveit.runtime_guard import (  # noqa: E402
    GuardRejected,
    validate_scene_for_plan,
)

NOW = datetime(2026, 12, 19, 10, 30, 0, tzinfo=timezone(timedelta(hours=9)))
DEFAULT_FALLBACK = WS / "tools" / "fixtures" / "bottle_scene.json"


# ---------------------------------------------------------------------------
# Fixtures/helpers
# ---------------------------------------------------------------------------


def _scene_dict(measured_at: str) -> dict:
    return {
        "measured_at": measured_at,
        "method": "unit-test scene",
        "pose_source": "unit-test pose",
        "frame": "pelvis (x forward, y left, z up)",
        "table": {
            "plane_normal": [0.0, 0.0, 1.0],
            "plane_offset": -0.058,
            "z_at_origin": -0.058,
            "x_min": 0.332,
            "x_max": 0.695,
            "y_min": -0.345,
            "y_max": 0.357,
        },
        "bottle": {
            "axis_base_xy": [0.377, 0.003],
            "axis_point": [0.377, 0.003, 0.017],
            "body_radius_m": 0.0332,
            "body_top_h_m": 0.115,
            "shoulder_top_h_m": 0.135,
            "neck_radius_m": 0.0145,
            "cap_top_h_m": 0.1815,
        },
    }


def _write_scene(path: Path, scene: dict) -> Path:
    path.write_text(json.dumps(scene), encoding="utf-8")
    return path


def _fail_live(
    error: str = "live scene service unreachable: HTTP Error 400: Bad Request",
):
    def fail():
        raise RuntimeError(error)

    return fail


def _pose() -> list[float]:
    pose = [0.0] * 29
    pose[12:15] = [0.001, -0.005, -0.036]
    return pose


def _hands() -> dict:
    return {"left": [0.0] * 7, "right": [0.0] * 7}


def _points() -> list[dict]:
    return [{"t": 0.0, "q": [0.0] * 7}, {"t": 0.1, "q": [0.1] * 7}]


def _pieces() -> list[dict]:
    return [{
        "name": "return_to_rest",
        "points": _points(),
        "duration_s": 0.1,
        "validation": {"max_excursion_rad": 0.1},
    }]


@pytest.fixture
def main_fixtures(tmp_path, monkeypatch):
    """Point plan_return.FIX at temp pose/hand fixtures for main() tests."""
    fix = tmp_path / "fixtures"
    fix.mkdir()
    (fix / "current_pose.json").write_text(
        json.dumps({"q": _pose()}), encoding="utf-8"
    )
    (fix / "current_hands.json").write_text(
        json.dumps(_hands()), encoding="utf-8"
    )
    monkeypatch.setattr(pr, "FIX", fix)
    return fix


# ---------------------------------------------------------------------------
# Scene selection: live success is unchanged
# ---------------------------------------------------------------------------


def test_live_success_keeps_live_scene_and_ignores_fallback(tmp_path):
    live = _scene_dict(NOW.isoformat(timespec="seconds"))
    # Even an unusable/stale fallback must not matter when the live scene works.
    stale_fallback = _write_scene(
        tmp_path / "bottle_scene.json",
        _scene_dict((NOW - timedelta(hours=5)).isoformat(timespec="seconds")),
    )
    calls = []

    def live_fetch():
        calls.append("live")
        return live

    selection = pr.resolve_return_scene(
        live_fetch=live_fetch,
        fallback_scene=stale_fallback,
        fallback_scene_max_age_s=1800.0,
        now=NOW,
    )
    assert calls == ["live"]
    assert selection.source == pr.LIVE_SCENE_SOURCE
    assert selection.live_error is None
    assert selection.fallback_path is None
    assert selection.fallback_measured_at is None
    assert selection.scene == live
    assert pr.format_fallback_warning(selection) == ""

    scene_fields = pr.scene_artifact_fields(selection)
    assert scene_fields["scene_source"] == "live"
    assert scene_fields["live_scene_error"] is None
    assert scene_fields["fallback_scene_path"] is None

    plan_fields = pr.plan_scene_fields(selection)
    assert plan_fields["scene_source"] == "live"
    assert plan_fields["live_scene_error"] is None
    assert plan_fields["scene_measured_at"] == live["measured_at"]
    assert plan_fields["fallback_scene"] is None
    # Strict-live mode still succeeds when the live scene is healthy.
    strict = pr.resolve_return_scene(
        live_fetch=live_fetch,
        fallback_scene=stale_fallback,
        require_live_scene=True,
        now=NOW,
    )
    assert strict.source == pr.LIVE_SCENE_SOURCE
    assert strict.live_error is None


# ---------------------------------------------------------------------------
# Scene selection: live failure -> fresh cached fallback
# ---------------------------------------------------------------------------


def test_live_http_400_failure_uses_cached_fallback_and_warns(tmp_path):
    measured = (NOW - timedelta(seconds=450)).isoformat(timespec="seconds")
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )

    selection = pr.resolve_return_scene(
        live_fetch=_fail_live(
            "live scene service unreachable: HTTP Error 400: Bad Request"
        ),
        fallback_scene=fallback,
        fallback_scene_max_age_s=1800.0,
        now=NOW,
    )
    assert selection.source == pr.FALLBACK_SCENE_SOURCE
    assert selection.live_error == (
        "RuntimeError: live scene service unreachable: "
        "HTTP Error 400: Bad Request"
    )
    assert selection.scene["measured_at"] == measured
    assert selection.scene["table"] == _scene_dict(measured)["table"]
    assert selection.fallback_path == str(fallback)
    assert selection.fallback_measured_at == measured
    assert selection.fallback_age_s == pytest.approx(450.0)
    assert selection.fallback_max_age_s == 1800.0

    warning = pr.format_fallback_warning(selection)
    assert warning.startswith("WARNING: live scene unavailable")
    assert "HTTP Error 400" in warning
    assert str(fallback) in warning
    assert measured in warning
    assert "450.0 s" in warning and "1800 s" in warning

    scene_fields = pr.scene_artifact_fields(selection)
    assert scene_fields["scene_source"] == "cached_fallback"
    assert "HTTP Error 400" in scene_fields["live_scene_error"]
    assert scene_fields["fallback_scene_path"] == str(fallback)
    assert scene_fields["fallback_scene_measured_at"] == measured
    assert scene_fields["fallback_scene_age_s"] == pytest.approx(450.0)
    assert scene_fields["fallback_scene_max_age_s"] == 1800.0

    plan_fields = pr.plan_scene_fields(selection)
    assert plan_fields["scene_source"] == "cached_fallback"
    assert "HTTP Error 400" in plan_fields["live_scene_error"]
    assert plan_fields["scene_measured_at"] == measured
    assert plan_fields["fallback_scene"] == {
        "path": str(fallback),
        "measured_at": measured,
        "age_s": selection.fallback_age_s,
        "max_age_s": 1800.0,
    }


def test_fallback_at_exact_max_age_is_allowed(tmp_path):
    measured = (NOW - timedelta(seconds=1800)).isoformat(timespec="seconds")
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    selection = pr.resolve_return_scene(
        live_fetch=_fail_live(),
        fallback_scene=fallback,
        fallback_scene_max_age_s=1800.0,
        now=NOW,
    )
    assert selection.source == pr.FALLBACK_SCENE_SOURCE
    assert selection.fallback_age_s == pytest.approx(1800.0)


def test_custom_fallback_max_age_is_enforced(tmp_path):
    measured = (NOW - timedelta(seconds=450)).isoformat(timespec="seconds")
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    with pytest.raises(pr.ReturnSceneError, match="limit 300 s"):
        pr.resolve_return_scene(
            live_fetch=_fail_live(),
            fallback_scene=fallback,
            fallback_scene_max_age_s=300.0,
            now=NOW,
        )


def test_repository_default_fallback_scene_is_usable_with_20mm_guard():
    raw = json.loads(DEFAULT_FALLBACK.read_text(encoding="utf-8"))
    measured = pr.parse_measured_at(raw["measured_at"])
    # Derive now from the fixture so the test stays valid after re-measuring.
    now = measured + timedelta(seconds=120)
    selection = pr.resolve_return_scene(
        live_fetch=_fail_live(),
        fallback_scene=pr.DEFAULT_FALLBACK_SCENE,
        fallback_scene_max_age_s=1800.0,
        now=now,
    )
    assert selection.source == pr.FALLBACK_SCENE_SOURCE
    assert selection.scene["measured_at"] == raw["measured_at"]
    assert selection.scene["table"] == raw["table"]
    assert selection.scene["bottle"] == raw["bottle"]

    guard = pr.build_table_guard(selection.scene)
    table = raw["table"]
    assert guard["enabled"] is True
    assert guard["top_margin_m"] == pytest.approx(0.020)
    assert guard["top_margin_m"] == DEFAULT_SAFETY_PROFILE.plan_table_guard_margin_m
    assert guard["x_min"] == pytest.approx(table["x_min"] - 0.008)
    assert guard["x_max"] == pytest.approx(max(1.2, table["x_max"]))
    assert guard["y_min"] == -1.0
    assert guard["y_max"] == 1.0


# ---------------------------------------------------------------------------
# Fail-closed behavior
# ---------------------------------------------------------------------------


def test_missing_fallback_fails_closed(tmp_path):
    missing = tmp_path / "does-not-exist.json"
    with pytest.raises(pr.ReturnSceneError) as excinfo:
        pr.resolve_return_scene(
            live_fetch=_fail_live(),
            fallback_scene=missing,
            now=NOW,
        )
    message = str(excinfo.value)
    assert "live scene unavailable" in message
    assert "HTTP Error 400" in message
    assert "cannot be read" in message
    assert str(missing) in message


def test_unparseable_fallback_json_fails_closed(tmp_path):
    bad = tmp_path / "bottle_scene.json"
    bad.write_text("{not json", encoding="utf-8")
    with pytest.raises(pr.ReturnSceneError) as excinfo:
        pr.resolve_return_scene(
            live_fetch=_fail_live(),
            fallback_scene=bad,
            now=NOW,
        )
    assert "not valid JSON" in str(excinfo.value)
    assert str(bad) in str(excinfo.value)


def test_stale_fallback_fails_closed(tmp_path):
    measured = (NOW - timedelta(seconds=1801)).isoformat(timespec="seconds")
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    with pytest.raises(pr.ReturnSceneError) as excinfo:
        pr.resolve_return_scene(
            live_fetch=_fail_live(),
            fallback_scene=fallback,
            fallback_scene_max_age_s=1800.0,
            now=NOW,
        )
    message = str(excinfo.value)
    assert "live scene unavailable" in message
    assert "HTTP Error 400" in message
    assert "stale" in message
    assert "1801.0 s old" in message
    assert "limit 1800 s" in message
    assert str(fallback) in message


@pytest.mark.parametrize(
    ("mutate", "expected"),
    [
        (lambda s: s.pop("measured_at"), "measured_at is missing"),
        (
            lambda s: s.__setitem__("measured_at", "not-a-timestamp"),
            "not a valid ISO timestamp",
        ),
        (
            lambda s: s.__setitem__("measured_at", "2026-12-19T10:00:00"),
            "must include a timezone",
        ),
        (
            lambda s: s.__setitem__(
                "measured_at",
                (NOW + timedelta(seconds=60)).isoformat(timespec="seconds"),
            ),
            "in the future",
        ),
        (
            lambda s: s["table"].__setitem__("plane_normal", [0.0, 0.0, -1.0]),
            "does not point up",
        ),
        (
            lambda s: s["table"].__setitem__("x_min", 0.9),
            "table x range is invalid",
        ),
        (
            lambda s: s["bottle"].pop("cap_top_h_m"),
            "bottle.cap_top_h_m",
        ),
        (
            lambda s: s["bottle"].__setitem__("body_radius_m", 0.0),
            "body_radius_m must be positive",
        ),
    ],
)
def test_unusable_fallback_scenes_fail_closed(tmp_path, mutate, expected):
    scene = _scene_dict(NOW.isoformat(timespec="seconds"))
    mutate(scene)
    fallback = _write_scene(tmp_path / "bottle_scene.json", scene)
    with pytest.raises(pr.ReturnSceneError, match=expected):
        pr.resolve_return_scene(
            live_fetch=_fail_live(),
            fallback_scene=fallback,
            now=NOW,
        )


@pytest.mark.parametrize("max_age", [0.0, -1.0, float("nan"), float("inf")])
def test_invalid_fallback_max_age_fails_closed_even_for_live(tmp_path, max_age):
    live = _scene_dict(NOW.isoformat(timespec="seconds"))
    with pytest.raises(pr.ReturnSceneError, match="--fallback-scene-max-age-s"):
        pr.resolve_return_scene(
            live_fetch=lambda: live,
            fallback_scene=tmp_path / "bottle_scene.json",
            fallback_scene_max_age_s=max_age,
            now=NOW,
        )


def test_require_live_scene_refuses_cached_fallback(tmp_path):
    measured = (NOW - timedelta(seconds=60)).isoformat(timespec="seconds")
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    with pytest.raises(pr.ReturnSceneError) as excinfo:
        pr.resolve_return_scene(
            live_fetch=_fail_live(
                "live scene service error: HTTP Error 400: Bad Request"
            ),
            fallback_scene=fallback,
            fallback_scene_max_age_s=1800.0,
            require_live_scene=True,
            now=NOW,
        )
    message = str(excinfo.value)
    assert "HTTP Error 400" in message
    assert "--require-live-scene" in message
    assert "disabled" in message
    # The cached file must not be consulted in strict-live mode.
    with pytest.raises(pr.ReturnSceneError) as missing_exc:
        pr.resolve_return_scene(
            live_fetch=_fail_live(),
            fallback_scene=tmp_path / "missing.json",
            require_live_scene=True,
            now=NOW,
        )
    assert "--require-live-scene" in str(missing_exc.value)
    assert "cannot be read" not in str(missing_exc.value)


# ---------------------------------------------------------------------------
# Guard / scene construction
# ---------------------------------------------------------------------------


def test_guard_is_20mm_and_over_approximates_the_table():
    scene = _scene_dict(NOW.isoformat(timespec="seconds"))
    table = scene["table"]
    guard = pr.build_table_guard(scene)
    assert guard["enabled"] is True
    assert guard["top_margin_m"] == pytest.approx(0.020)
    assert guard["top_margin_m"] == DEFAULT_SAFETY_PROFILE.plan_table_guard_margin_m
    assert guard["x_min"] == pytest.approx(table["x_min"] - 0.008)
    assert guard["x_max"] == pytest.approx(1.2)
    assert guard["y_min"] == -1.0
    assert guard["y_max"] == 1.0
    assert guard["note"] == "current table over-approximated for the MoveIt return plan"
    # Over-approximation: the guard is never inside the measured table.
    assert guard["x_min"] < table["x_min"]
    assert guard["x_max"] > table["x_max"]
    assert guard["y_min"] <= table["y_min"]
    assert guard["y_max"] >= table["y_max"]


def test_live_and_fallback_scenes_build_the_same_guard(tmp_path):
    measured = (NOW - timedelta(seconds=300)).isoformat(timespec="seconds")
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    selection = pr.resolve_return_scene(
        live_fetch=_fail_live(),
        fallback_scene=fallback,
        now=NOW,
    )
    live_scene = _scene_dict(NOW.isoformat(timespec="seconds"))
    assert pr.build_table_guard(selection.scene) == pr.build_table_guard(live_scene)


def test_guard_refuses_to_lower_the_20mm_margin():
    scene = _scene_dict(NOW.isoformat(timespec="seconds"))
    lowered = SimpleNamespace(plan_table_guard_margin_m=0.010)
    with pytest.raises(pr.ReturnSceneError, match="below the required"):
        pr.build_table_guard(scene, safety_profile=lowered)


def test_guard_refuses_a_table_outside_its_fixed_y_bounds():
    scene = _scene_dict(NOW.isoformat(timespec="seconds"))
    scene["table"]["y_min"] = -1.2
    with pytest.raises(pr.ReturnSceneError, match="exceeds the fixed"):
        pr.build_table_guard(scene)


# ---------------------------------------------------------------------------
# CLI parsing / main() fail-closed behavior
# ---------------------------------------------------------------------------


def test_cli_defaults_and_new_flags_are_compatible():
    parser = pr.build_parser()
    defaults = parser.parse_args([])
    assert defaults.out == pr.OUT
    assert defaults.scene_out == pr.SCENE_OUT
    assert defaults.scene_url == pr.DEFAULT_SCENE_URL
    assert defaults.fallback_scene == DEFAULT_FALLBACK
    assert defaults.fallback_scene_max_age_s == 1800.0
    assert defaults.require_live_scene is False
    assert defaults.velocity_scale == 0.1
    assert defaults.acceleration_scale == 0.1
    assert defaults.attempts == 20
    assert defaults.plan_time == 10.0

    custom = parser.parse_args([
        "--require-live-scene",
        "--fallback-scene", "/tmp/other_scene.json",
        "--fallback-scene-max-age-s", "600",
    ])
    assert custom.require_live_scene is True
    assert custom.fallback_scene == Path("/tmp/other_scene.json")
    assert custom.fallback_scene_max_age_s == 600.0


def test_main_require_live_scene_fails_without_fallback(
    tmp_path, monkeypatch, capsys, main_fixtures
):
    def fail_live(*args, **kwargs):
        raise RuntimeError(
            "live scene service unreachable: HTTP Error 400: Bad Request"
        )

    monkeypatch.setattr(pr, "acquire_live_scene", fail_live)
    measured = (datetime.now().astimezone() - timedelta(seconds=60)).isoformat(
        timespec="seconds"
    )
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    out = tmp_path / "plan.json"
    scene_out = tmp_path / "scene.json"
    rc = pr.main([
        "--require-live-scene",
        "--fallback-scene", str(fallback),
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 1
    assert "HTTP Error 400" in captured.err
    assert "--require-live-scene" in captured.err
    assert not out.exists()
    assert not scene_out.exists()


def test_main_stale_fallback_fails_closed(
    tmp_path, monkeypatch, capsys, main_fixtures
):
    def fail_live(*args, **kwargs):
        raise RuntimeError(
            "live scene service unreachable: HTTP Error 400: Bad Request"
        )

    monkeypatch.setattr(pr, "acquire_live_scene", fail_live)
    measured = (datetime.now().astimezone() - timedelta(seconds=3600)).isoformat(
        timespec="seconds"
    )
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    out = tmp_path / "plan.json"
    scene_out = tmp_path / "scene.json"
    rc = pr.main([
        "--fallback-scene", str(fallback),
        "--fallback-scene-max-age-s", "1800",
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 1
    assert "HTTP Error 400" in captured.err
    assert "stale" in captured.err
    assert not out.exists()
    assert not scene_out.exists()


# ---------------------------------------------------------------------------
# main() success paths + artifacts (MoveIt planning seam injected)
# ---------------------------------------------------------------------------


def test_main_fallback_uses_cached_scene_and_does_not_skip_planning(
    tmp_path, monkeypatch, capsys, main_fixtures
):
    def fail_live(*args, **kwargs):
        raise RuntimeError(
            "live scene service unreachable: HTTP Error 400: Bad Request"
        )

    monkeypatch.setattr(pr, "acquire_live_scene", fail_live)
    measured = (datetime.now().astimezone() - timedelta(seconds=300)).isoformat(
        timespec="seconds"
    )
    fallback_scene = _scene_dict(measured)
    fallback = _write_scene(tmp_path / "bottle_scene.json", fallback_scene)
    planned = []

    def fake_plan(scene, guard, **kwargs):
        planned.append({"scene": scene, "guard": guard, **kwargs})
        return _points(), _pieces()

    monkeypatch.setattr(pr, "plan_return_with_moveit", fake_plan)
    out = tmp_path / "plan.json"
    scene_out = tmp_path / "scene.json"
    rc = pr.main([
        "--fallback-scene", str(fallback),
        "--fallback-scene-max-age-s", "1800",
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 0
    assert len(planned) == 1
    assert planned[0]["guard"]["top_margin_m"] == pytest.approx(0.020)
    assert planned[0]["guard"]["x_max"] == pytest.approx(1.2)
    assert planned[0]["scene"]["table"] == fallback_scene["table"]
    assert planned[0]["scene"]["bottle"] == fallback_scene["bottle"]

    assert "WARNING: live scene unavailable" in captured.err
    assert "HTTP Error 400" in captured.err
    assert str(fallback) in captured.err
    assert measured in captured.err
    assert "scene source: cached fallback" in captured.err
    assert "planned 2 points in 1 segment(s):" in captured.out

    plan = json.loads(out.read_text(encoding="utf-8"))
    scene_doc = json.loads(scene_out.read_text(encoding="utf-8"))
    verify_artifact(plan, expected_kind="return_plan")
    verify_artifact(scene_doc, expected_kind="scene")

    assert plan["scene_occluded_return"] is True
    assert plan["recovery"] is True
    assert plan["scene_source"] == "cached_fallback"
    assert "HTTP Error 400" in plan["live_scene_error"]
    assert plan["scene_measured_at"] == measured
    assert plan["fallback_scene"]["path"] == str(fallback)
    assert plan["fallback_scene"]["measured_at"] == measured
    assert plan["fallback_scene"]["max_age_s"] == 1800.0
    assert plan["table_guard"]["top_margin_m"] == pytest.approx(0.020)
    assert plan["table_guard"]["x_max"] == pytest.approx(1.2)
    assert plan["scene"]["measured_at"] == measured
    assert plan["scene"]["scene_source"] == "cached_fallback"
    assert "HTTP Error 400" in plan["scene"]["live_scene_error"]
    assert plan["scene"]["fallback_scene_path"] == str(fallback)

    assert scene_doc["measured_at"] == measured
    assert scene_doc["scene_source"] == "cached_fallback"
    assert "HTTP Error 400" in scene_doc["live_scene_error"]
    assert scene_doc["fallback_scene_measured_at"] == measured
    assert scene_doc["fallback_scene_max_age_s"] == 1800.0

    # run_staged_plan's default 180 s scene gate rejects this cached scene;
    # passing the fallback window (as return_right_arm.sh does) accepts it.
    now = datetime.now().astimezone()
    report = validate_scene_for_plan(plan, scene_doc, max_age_s=1800.0, now=now)
    assert report["table_margin_m"] == pytest.approx(0.020)
    with pytest.raises(GuardRejected, match="old"):
        validate_scene_for_plan(plan, scene_doc, now=now)


def test_main_live_success_artifacts_keep_live_source(
    tmp_path, monkeypatch, capsys, main_fixtures
):
    live_measured = datetime.now().astimezone().isoformat(timespec="seconds")
    live_scene = _scene_dict(live_measured)
    monkeypatch.setattr(
        pr, "acquire_live_scene", lambda *args, **kwargs: live_scene
    )
    planned = []

    def fake_plan(scene, guard, **kwargs):
        planned.append({"scene": scene, "guard": guard, **kwargs})
        return _points(), _pieces()

    monkeypatch.setattr(pr, "plan_return_with_moveit", fake_plan)
    out = tmp_path / "plan.json"
    scene_out = tmp_path / "scene.json"
    rc = pr.main(["--out", str(out), "--scene-out", str(scene_out)])
    captured = capsys.readouterr()
    assert rc == 0
    assert len(planned) == 1
    assert planned[0]["guard"]["top_margin_m"] == pytest.approx(0.020)
    assert "WARNING: live scene unavailable" not in captured.err
    assert "scene source: live" in captured.out

    plan = json.loads(out.read_text(encoding="utf-8"))
    scene_doc = json.loads(scene_out.read_text(encoding="utf-8"))
    verify_artifact(plan, expected_kind="return_plan")
    verify_artifact(scene_doc, expected_kind="scene")
    assert plan["scene_occluded_return"] is True
    assert plan["scene_source"] == "live"
    assert plan["live_scene_error"] is None
    assert plan["fallback_scene"] is None
    assert plan["scene_measured_at"] == live_measured
    assert plan["table_guard"]["top_margin_m"] == pytest.approx(0.020)
    assert plan["scene"]["scene_source"] == "live"
    assert plan["scene"]["live_scene_error"] is None
    assert scene_doc["scene_source"] == "live"
    assert scene_doc["live_scene_error"] is None


def test_main_fallback_still_fails_when_moveit_planning_fails(
    tmp_path, monkeypatch, capsys, main_fixtures
):
    def fail_live(*args, **kwargs):
        raise RuntimeError(
            "live scene service unreachable: HTTP Error 400: Bad Request"
        )

    monkeypatch.setattr(pr, "acquire_live_scene", fail_live)
    measured = (datetime.now().astimezone() - timedelta(seconds=60)).isoformat(
        timespec="seconds"
    )
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    calls = []

    def fail_plan(scene, guard, **kwargs):
        calls.append({"scene": scene, "guard": guard, **kwargs})
        raise pr.ReturnPlanError("MoveIt planning failed: test planner rejected")

    monkeypatch.setattr(pr, "plan_return_with_moveit", fail_plan)
    out = tmp_path / "plan.json"
    scene_out = tmp_path / "scene.json"
    rc = pr.main([
        "--fallback-scene", str(fallback),
        "--out", str(out),
        "--scene-out", str(scene_out),
    ])
    captured = capsys.readouterr()
    assert rc == 1
    assert len(calls) == 1
    assert "MoveIt planning failed: test planner rejected" in captured.err
    assert "WARNING: live scene unavailable" in captured.err
    assert not out.exists()
    assert not scene_out.exists()


# ---------------------------------------------------------------------------
# Real HTTP 400 from a local live-scene server
# ---------------------------------------------------------------------------


def test_http_400_occluded_live_scene_uses_cached_fallback(tmp_path):
    measured = (NOW - timedelta(seconds=300)).isoformat(timespec="seconds")
    fallback = _write_scene(
        tmp_path / "bottle_scene.json", _scene_dict(measured)
    )
    health = {
        "ok": True,
        "service": deployment.LIVE_SCENE_SERVICE_NAME,
        "protocol_version": deployment.LIVE_SCENE_PROTOCOL_VERSION,
        "service_version": deployment.LIVE_SCENE_SERVICE_VERSION,
        "code": deployment.local_service_code(WS),
    }

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/health":
                self._reply(200, health)
            elif path == "/scene":
                self._reply(400, {
                    "ok": False,
                    "error": "measure_scene failed: Mean of empty slice",
                })
            else:
                self._reply(404, {"ok": False})

        def _reply(self, status, payload):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        url = f"http://127.0.0.1:{server.server_address[1]}/scene"
        selection = pr.resolve_return_scene(
            live_fetch=lambda: pr.acquire_live_scene(
                url, _pose(), frames=5, timeout_s=2.0
            ),
            fallback_scene=fallback,
            fallback_scene_max_age_s=1800.0,
            now=NOW,
        )
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)

    assert selection.source == pr.FALLBACK_SCENE_SOURCE
    assert "HTTP Error 400" in selection.live_error
    assert selection.fallback_path == str(fallback)
    assert selection.scene["measured_at"] == measured
    warning = pr.format_fallback_warning(selection)
    assert "HTTP Error 400" in warning
    assert str(fallback) in warning
    assert measured in warning
    assert pr.build_table_guard(selection.scene)["top_margin_m"] == pytest.approx(0.020)
