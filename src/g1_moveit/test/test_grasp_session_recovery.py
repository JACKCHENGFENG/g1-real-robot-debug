"""Failure-cleanup decisions for the fast grasp session (offline only)."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

_TOOLS = Path(__file__).resolve().parents[3] / "tools"
if str(_TOOLS) not in sys.path:
    sys.path.insert(0, str(_TOOLS))

import grasp_session as gs  # noqa: E402


def test_failure_cleanup_stops_only_after_handover_rest_is_confirmed():
    assert gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=True,
        recovery_outcome="arm_at_rest",
        stop_on_failure=False,
        no_auto_return=False,
    )[0] == "stop"
    assert gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=True,
        recovery_outcome="already_at_rest",
        stop_on_failure=False,
        no_auto_return=False,
    )[0] == "stop"
    # Recovery already stopped the stack (unhealthy arm) or found it gone.
    assert gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=True,
        recovery_outcome="stack_stopped",
        stop_on_failure=False,
        no_auto_return=False,
    )[0] == "verify_stopped"
    assert gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=True,
        recovery_outcome="nothing_to_do",
        stop_on_failure=False,
        no_auto_return=False,
    )[0] == "verify_stopped"


def test_failure_cleanup_holds_when_return_to_rest_cannot_be_confirmed():
    for outcome in ("left_engaged", "error", "unknown", None):
        action, reason = gs.failure_cleanup_decision(
            success=False,
            stack_started=True,
            stack_running=True,
            recovery_outcome=outcome,
            stop_on_failure=True,
            no_auto_return=False,
        )
        assert action == "hold"
        assert "handover rest" in reason


def test_failure_cleanup_keeps_legacy_behavior_without_auto_return():
    assert gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=True,
        recovery_outcome=None,
        stop_on_failure=False,
        no_auto_return=True,
    )[0] == "hold"
    assert gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=True,
        recovery_outcome=None,
        stop_on_failure=True,
        no_auto_return=True,
    )[0] == "stop"
    assert gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=False,
        recovery_outcome=None,
        stop_on_failure=False,
        no_auto_return=True,
    )[0] == "stop"


def test_success_always_stops_and_unstarted_runs_do_nothing():
    assert gs.failure_cleanup_decision(
        success=True,
        stack_started=True,
        stack_running=True,
        recovery_outcome=None,
        stop_on_failure=False,
        no_auto_return=True,
    )[0] == "stop"
    assert gs.failure_cleanup_decision(
        success=True,
        stack_started=False,
        stack_running=False,
        recovery_outcome="arm_at_rest",
        stop_on_failure=False,
        no_auto_return=False,
    )[0] == "none"


def test_json_from_output_accepts_single_and_trailing_json_lines():
    assert gs._json_from_output('{"outcome": "arm_at_rest"}')["outcome"] == "arm_at_rest"
    text = "log line\n{\"outcome\": \"left_engaged\", \"message\": \"x\"}\n"
    assert gs._json_from_output(text)["outcome"] == "left_engaged"
    assert gs._json_from_output("not json at all") is None
    assert gs._json_from_output("") is None


def test_run_failure_recovery_parses_the_outcome(monkeypatch):
    monkeypatch.setattr(gs.time, "sleep", lambda _seconds: None)
    completed = SimpleNamespace(
        stdout='{"outcome": "arm_at_rest", "message": "returned"}\n',
        stderr="",
        returncode=0,
    )
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: completed)
    args = SimpleNamespace(recovery_timeout=180.0)
    outcome = gs._run_failure_recovery(args)
    assert outcome["outcome"] == "arm_at_rest"
    assert outcome["returncode"] == 0


def test_run_failure_recovery_normalizes_failure_recovery_status(monkeypatch):
    monkeypatch.setattr(gs.time, "sleep", lambda _seconds: None)
    completed = SimpleNamespace(
        stdout=(
            '{"status": "left_engaged", "action": "return_arm", '
            '"operator_message": "ACTION REQUIRED: retry return", '
            '"power_off_required": false, "reasons": ["still non-rest"]}\n'
        ),
        stderr="progress log\n",
        returncode=1,
    )
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: completed)
    args = SimpleNamespace(recovery_timeout=180.0)
    outcome = gs._run_failure_recovery(args)
    assert outcome["status"] == "left_engaged"
    assert outcome["outcome"] == "left_engaged"
    assert outcome["returncode"] == 1
    action, reason = gs.failure_cleanup_decision(
        success=False,
        stack_started=True,
        stack_running=True,
        recovery_outcome=outcome["outcome"],
        stop_on_failure=False,
        no_auto_return=False,
    )
    assert action == "hold"
    assert "handover rest" in reason


def test_run_failure_recovery_reports_timeout_and_bad_output(monkeypatch):
    monkeypatch.setattr(gs.time, "sleep", lambda _seconds: None)

    def boom(*args, **kwargs):
        raise subprocess.TimeoutExpired(cmd="failure_recovery.py", timeout=180.0)

    monkeypatch.setattr(gs.subprocess, "run", boom)
    args = SimpleNamespace(recovery_timeout=180.0)
    assert gs._run_failure_recovery(args)["outcome"] == "error"

    bad = SimpleNamespace(stdout="not json", stderr="", returncode=1)
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: bad)
    assert gs._run_failure_recovery(args)["outcome"] == "error"


def test_run_failure_recovery_release_hand_flag(monkeypatch):
    """I-56: the post-close return must ask failure_recovery to open the hand."""
    monkeypatch.setattr(gs.time, "sleep", lambda _seconds: None)
    captured = []

    def fake_run(cmd, **kwargs):
        captured.append(list(cmd))
        return SimpleNamespace(
            stdout='{"outcome": "arm_at_rest"}\n', stderr="", returncode=0
        )

    monkeypatch.setattr(gs.subprocess, "run", fake_run)
    args = SimpleNamespace(recovery_timeout=180.0)
    gs._run_failure_recovery(args, release_hand=True)
    assert "--release-hand" in captured[-1]
    gs._run_failure_recovery(args)
    assert "--release-hand" not in captured[-1]


def test_live_hand_was_commanded_only_after_a_hand_phase_marker():
    """I-57: release-hand is for failures at/below the hand-open pre-grasp."""
    assert gs._live_hand_was_commanded(
        "  right hand open: requesting open via /g1_hand/right/grip\n"
    )
    assert gs._live_hand_was_commanded(
        "  right hand close: success=False message='hand fault: thumb_2'\n"
    )
    assert not gs._live_hand_was_commanded(
        "  approach checkpoint 1/2: start_dev 10 mrad\n"
    )
    assert not gs._live_hand_was_commanded("")


def test_run_timeout_keeps_partial_output_for_the_release_hand_decision():
    """A timed-out live grasp must still show whether the hand was commanded."""
    command = [
        sys.executable, "-u", "-c",
        "import time; "
        "print('  right hand open: requesting open', flush=True); "
        "time.sleep(5)",
    ]
    with pytest.raises(gs.SessionError) as info:
        gs._run(command, timeout=1.0)
    assert gs._live_hand_was_commanded(info.value.stdout)


def test_prepare_hand_check_refuses_a_faulted_motor(tmp_path, monkeypatch):
    """I-57: a protected finger must block prepare before any planning."""
    from g1_moveit.hand_bridge import CLOSED

    monkeypatch.setattr(gs, "FIXTURES", tmp_path)
    hands = {
        "right": list(CLOSED["right"]),
        "motor_faults": {
            "right": ["thumb_2 (index 2) mode=0 motorstate=512"]
        },
    }
    (tmp_path / "current_hands.json").write_text(
        json.dumps(hands), encoding="utf-8"
    )
    with pytest.raises(gs.SessionError, match="motor faults.*thumb_2"):
        gs._check_closed_hand()

    hands["motor_faults"]["right"] = []
    (tmp_path / "current_hands.json").write_text(
        json.dumps(hands), encoding="utf-8"
    )
    gs._check_closed_hand()  # healthy fixture passes


def test_arm_health_prestart_is_required_before_stack_takeover(monkeypatch):
    healthy = SimpleNamespace(
        stdout=json.dumps({
            "healthy": True,
            "right_at_rest": True,
            "right_rest_deviation_rad": 0.02,
            "right_rest_deviation_joint": "right_elbow_joint",
            "reason": None,
        }),
        stderr="",
        returncode=0,
    )
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: healthy)
    assert gs._check_arm_health_before_start()["healthy"] is True

    # Healthy but non-rest is not allowed for a fresh stack handover: the
    # I-23 weight ramp can pull the arm toward rest.
    non_rest = SimpleNamespace(
        stdout=json.dumps({
            "healthy": True,
            "right_at_rest": False,
            "right_rest_deviation_rad": 0.45,
            "right_rest_deviation_joint": "right_shoulder_roll_joint",
            "reason": None,
        }),
        stderr="",
        returncode=0,
    )
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: non_rest)
    with pytest.raises(gs.SessionError, match="not at handover rest"):
        gs._check_arm_health_before_start()

    unhealthy = SimpleNamespace(
        stdout=json.dumps({"healthy": False, "reason": "right arm mode=0"}),
        stderr="",
        returncode=1,
    )
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: unhealthy)
    with pytest.raises(gs.SessionError, match="right arm mode=0"):
        gs._check_arm_health_before_start()

    no_data = SimpleNamespace(stdout="", stderr="no /lowstate", returncode=2)
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: no_data)
    with pytest.raises(gs.SessionError, match="arm health check failed"):
        gs._check_arm_health_before_start()


def test_arm_health_prestart_honours_explicit_handover_rest_tolerance(
    monkeypatch, capsys
):
    """A documented handover tolerance must reach the pre-start rest gate too.

    2026-12-19: execute --handover-rest-tolerance 0.12 was refused before
    stack start because this gate still asked arm_health for the 0.10 rad
    default, even though the trajectory node was started with 0.12 rad.
    """
    calls = []
    wrist_offset = SimpleNamespace(
        stdout=json.dumps({
            "healthy": True,
            "right_at_rest": False,
            "right_rest_deviation_rad": 0.104,
            "right_rest_deviation_joint": "right_wrist_roll_joint",
            "thresholds": {"rest_tolerance_rad": 0.10},
            "reason": None,
        }),
        stderr="",
        returncode=0,
    )

    def fake_run(cmd, *args, **kwargs):
        calls.append(list(cmd))
        return wrist_offset

    monkeypatch.setattr(gs.subprocess, "run", fake_run)
    document = gs._check_arm_health_before_start(0.12)
    assert document["healthy"] is True
    # arm_health keeps its own 0.10 rad cap; the explicit handover tolerance
    # is applied here to the measured deviation instead.
    assert "--rest-tolerance" not in calls[0]
    assert "allows right arm deviation 0.1040 rad" in capsys.readouterr().out

    # Without the explicit override the same 104 mrad offset is refused.
    with pytest.raises(gs.SessionError, match="not at handover rest"):
        gs._check_arm_health_before_start()

    # The override is bounded: an actually lifted arm is still refused.
    lifted = SimpleNamespace(
        stdout=json.dumps({
            "healthy": True,
            "right_at_rest": False,
            "right_rest_deviation_rad": 0.45,
            "right_rest_deviation_joint": "right_shoulder_roll_joint",
            "reason": None,
        }),
        stderr="",
        returncode=0,
    )
    monkeypatch.setattr(gs.subprocess, "run", lambda *a, **k: lifted)
    with pytest.raises(gs.SessionError, match="not at handover rest"):
        gs._check_arm_health_before_start(0.12)


def test_execute_parser_defaults_to_auto_return():
    args = gs.build_parser().parse_args(["execute", "--yes"])
    assert args.no_auto_return is False
    assert args.recovery_timeout == pytest.approx(270.0)
    # I-42: execute defaults to per-channel soft stops (casing 70/78,
    # winding 85/95 C) below failure_recovery's per-channel hard stops
    # (casing 85 / winding 115 C).
    assert args.arm_temperature_warn is None
    assert args.arm_temperature_stop is None
    assert args.arm_casing_temperature_warn == pytest.approx(70.0)
    assert args.arm_casing_temperature_stop == pytest.approx(78.0)
    assert args.arm_winding_temperature_warn == pytest.approx(85.0)
    assert args.arm_winding_temperature_stop == pytest.approx(95.0)
    hot = gs.build_parser().parse_args([
        "execute", "--yes", "--arm-temperature-warn", "60",
        "--arm-temperature-stop", "75",
    ])
    assert hot.arm_temperature_warn == pytest.approx(60.0)
    assert hot.arm_temperature_stop == pytest.approx(75.0)
    assert args.handover_rest_tolerance is None
    relaxed = gs.build_parser().parse_args([
        "execute", "--yes", "--handover-rest-tolerance", "0.16",
    ])
    assert relaxed.handover_rest_tolerance == pytest.approx(0.16)
    assert args.return_after_close is False
    returned = gs.build_parser().parse_args([
        "execute", "--yes", "--return-after-close",
    ])
    assert returned.return_after_close is True
    assert args.gravity_waist is False
    torso = gs.build_parser().parse_args([
        "execute", "--yes", "--gravity-waist",
    ])
    assert torso.gravity_waist is True
    assert args.live_table_angle_tol_deg is None
    angle = gs.build_parser().parse_args([
        "execute", "--yes", "--live-target-correction",
        "--live-table-angle-tol-deg", "4.0",
    ])
    assert angle.live_target_correction is True
    assert angle.live_table_angle_tol_deg == pytest.approx(4.0)
    assert args.freeze_descent_correction is False
    frozen = gs.build_parser().parse_args([
        "execute", "--yes", "--live-target-correction",
        "--freeze-descent-correction",
    ])
    assert frozen.freeze_descent_correction is True
    legacy = gs.build_parser().parse_args([
        "execute", "--yes", "--no-auto-return", "--stop-stack-on-failure",
    ])
    assert legacy.no_auto_return is True
    assert legacy.stop_stack_on_failure is True


def test_execute_temperature_window_accepts_soft_stop_and_rejects_unsafe():
    gs.validate_temperature_window(65.0, 80.0)
    gs.validate_temperature_window(60.0, 75.0)
    for warn, stop in (
        (80.0, 80.0),
        (85.0, 80.0),
        (65.0, 80.1),
        (0.0, 80.0),
        (float("nan"), 80.0),
    ):
        with pytest.raises(gs.SessionError, match="arm temperature"):
            gs.validate_temperature_window(warn, stop)


def test_execute_channel_temperature_window_and_caps():
    gs.validate_channel_temperature_window(70.0, 78.0, 85.0, 95.0)
    for values in (
        (70.0, 78.0, 85.0, 115.0),  # soft stop must stay below hard 115
        (70.0, 85.0, 85.0, 95.0),   # soft stop must stay below hard 85
        (78.0, 78.0, 85.0, 95.0),
        (70.0, 78.0, 95.0, 85.0),
        (0.0, 78.0, 85.0, 95.0),
    ):
        with pytest.raises(gs.SessionError, match="temperature"):
            gs.validate_channel_temperature_window(*values)


def test_post_close_return_cleanup_only_stops_when_rest_is_confirmed():
    assert gs.post_close_return_cleanup("arm_at_rest")[0] == "stop"
    assert gs.post_close_return_cleanup("already_at_rest")[0] == "stop"
    assert gs.post_close_return_cleanup("stack_stopped")[0] == "verify_stopped"
    assert gs.post_close_return_cleanup("nothing_to_do")[0] == "verify_stopped"
    # Return failure or unhealthy arm: never stop an engaged non-rest stack.
    for bad in ("left_engaged", "error", "hold", None, "unknown"):
        action, reason = gs.post_close_return_cleanup(bad)
        assert action == "hold"
        assert "keep the engaged stack holding" in reason
