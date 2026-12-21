"""Tests for tools/failure_recovery.py using fakes only (never the robot)."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import failure_recovery as fr  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _report(
    *,
    available: bool = True,
    healthy: bool = True,
    right_at_rest: bool = False,
    deviation: float | None = 0.165,
    joint: str | None = "right_elbow_joint",
    index: int | None = 25,
    faults=(),
    warnings=(),
    observed_at: str | None = "2026-12-18T21:00:00+09:00",
    error: str | None = None,
    rest_tolerance_rad: float = 0.10,
) -> fr.HealthReport:
    return fr.HealthReport(
        available=available,
        healthy=healthy,
        right_at_rest=right_at_rest,
        rest_deviation_rad=deviation,
        rest_deviation_joint=joint,
        rest_deviation_index=index,
        faults=tuple(faults),
        warnings=tuple(warnings),
        observed_at=observed_at,
        error=error,
        rest_tolerance_rad=rest_tolerance_rad,
    )


def _healthy_rest(**kwargs) -> fr.HealthReport:
    return _report(
        right_at_rest=True,
        deviation=0.02,
        joint="right_elbow_joint",
        index=25,
        **kwargs,
    )


def _healthy_non_rest(**kwargs) -> fr.HealthReport:
    return _report(
        right_at_rest=False,
        deviation=0.5,
        joint="right_elbow_joint",
        index=25,
        **kwargs,
    )


def _unavailable(error: str = "no /lowstate within 8s") -> fr.HealthReport:
    return _report(
        available=False,
        healthy=False,
        right_at_rest=False,
        deviation=None,
        joint=None,
        index=None,
        faults=(f"no usable /lowstate health data: {error}",),
        error=error,
    )


def _unhealthy(faults=("temperature: right_shoulder_roll_joint 111 C >= 85 C",)) -> fr.HealthReport:
    return _report(
        available=True,
        healthy=False,
        right_at_rest=False,
        deviation=0.774,
        joint="right_shoulder_roll_joint",
        index=23,
        faults=faults,
        warnings=("right_shoulder_yaw_joint temperature 75 C >= warn 70 C",),
    )


def _cmd(
    argv=("cmd",),
    *,
    returncode: int | None = 0,
    timed_out: bool = False,
    stdout: str = "",
    stderr: str = "",
    error: str | None = None,
    duration_s: float = 1.25,
) -> fr.CommandResult:
    return fr.CommandResult(
        argv=tuple(argv),
        returncode=returncode,
        timed_out=timed_out,
        stdout=stdout,
        stderr=stderr,
        error=error,
        duration_s=duration_s,
    )


class FakeIO:
    """Injectable readers/commands; records every call in order."""

    def __init__(
        self,
        *,
        stack_before: fr.StackStatus | None = None,
        health_queue=(),
        return_result: fr.CommandResult | None = None,
        return_results=None,
        stop_result: fr.CommandResult | None = None,
    ) -> None:
        self.stack_before = (
            stack_before
            if stack_before is not None
            else fr.StackStatus(
                running=True,
                raw="running:\n123 123 00:01 ros2 launch g1_moveit ...",
            )
        )
        self.health_queue = list(health_queue)
        self.return_result = return_result or _cmd(("return_right_arm.sh",), returncode=0)
        self.return_queue = (
            list(return_results) if return_results is not None else None
        )
        self.stop_result = stop_result or _cmd(("run_g1_moveit.sh", "stop"), returncode=0)
        self.calls: list[str] = []
        self.health_calls = 0

    def read_stack_status(self) -> fr.StackStatus:
        self.calls.append("status")
        return self.stack_before

    def read_health(self) -> fr.HealthReport:
        self.calls.append("health")
        if self.health_calls >= len(self.health_queue):
            raise AssertionError("unexpected extra health read")
        report = self.health_queue[self.health_calls]
        self.health_calls += 1
        return report

    def run_return(self) -> fr.CommandResult:
        self.calls.append("return")
        if self.return_queue is not None:
            if not self.return_queue:
                raise AssertionError("unexpected extra return command")
            return self.return_queue.pop(0)
        return self.return_result

    def stop_stack(self) -> fr.CommandResult:
        self.calls.append("stop")
        return self.stop_result

    def recover(self, **kwargs):
        kwargs.setdefault("read_stack_status_fn", self.read_stack_status)
        kwargs.setdefault("read_health_fn", self.read_health)
        kwargs.setdefault("run_return_fn", self.run_return)
        kwargs.setdefault("stop_stack_fn", self.stop_stack)
        return fr.recover(**kwargs)


def _assert_json_safe(outcome: dict) -> dict:
    encoded = json.dumps(outcome, sort_keys=True, allow_nan=False)
    return json.loads(encoded)


# ---------------------------------------------------------------------------
# Pure parsers / decisions
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "returncode, stdout, stderr, expected",
    [
        (1, "running:\n123 123 00:01 ros2 launch g1_moveit ...", "", True),
        (0, "not running", "", False),
        (1, "running:\n...", "", True),
        (1, "", "", True),  # exit-code fallback when output is missing
        (0, "", "", False),
        (0, "running:", "", True),  # output wins
        (1, "not running", "", False),  # output wins
        (2, "unexpected failure", "", None),
        (None, "", "timeout", None),
        (None, "", "", None),
    ],
)
def test_parse_stack_status(returncode, stdout, stderr, expected):
    assert fr.parse_stack_status(returncode, stdout, stderr) is expected


def test_decide_recovery_all_branches():
    decision = fr.decide_recovery(False, None)
    assert decision.action == fr.ACTION_NOTHING_TO_DO
    assert decision.power_off_required is False
    assert "not running" in decision.operator_message

    decision = fr.decide_recovery(True, None)
    assert decision.action == fr.ACTION_STOP_STACK
    assert decision.power_off_required is True
    assert "POWER OFF NOW" in decision.operator_message

    decision = fr.decide_recovery(True, _unavailable())
    assert decision.action == fr.ACTION_STOP_STACK
    assert decision.power_off_required is True
    assert "POWER OFF NOW" in decision.operator_message
    assert "/lowstate" in decision.reason

    decision = fr.decide_recovery(True, _unhealthy())
    assert decision.action == fr.ACTION_STOP_STACK
    assert decision.power_off_required is True
    assert "POWER OFF NOW" in decision.operator_message
    assert "temperature" in decision.reason

    decision = fr.decide_recovery(True, _healthy_rest())
    assert decision.action == fr.ACTION_ARM_AT_REST
    assert decision.power_off_required is False
    assert "No return command" in decision.operator_message

    decision = fr.decide_recovery(True, _healthy_non_rest())
    assert decision.action == fr.ACTION_RETURN_ARM
    assert decision.power_off_required is False
    assert "return_right_arm.sh" in decision.operator_message
    assert "do NOT stop" in decision.operator_message


def test_decide_after_return_all_branches():
    ok_return = _cmd(("return",), returncode=0)
    fail_return = _cmd(("return",), returncode=1, stderr="planning failed")
    timeout_return = _cmd(
        ("return",), returncode=None, timed_out=True, error="timeout after 150s",
        duration_s=150.0,
    )

    for health in (None, _unavailable(), _unhealthy()):
        decision = fr.decide_after_return(health, return_result=ok_return)
        assert decision.action == fr.ACTION_STOP_STACK
        assert decision.power_off_required is True
        assert "POWER OFF NOW" in decision.operator_message

    decision = fr.decide_after_return(_healthy_rest(), return_result=ok_return)
    assert decision.action == fr.ACTION_ARM_AT_REST
    assert decision.power_off_required is False
    assert "returned to handover rest" in decision.operator_message

    decision = fr.decide_after_return(_healthy_rest(), return_result=fail_return)
    assert decision.action == fr.ACTION_ARM_AT_REST
    assert "exited 1" in decision.operator_message
    assert "hand" in decision.operator_message
    assert decision.power_off_required is False

    decision = fr.decide_after_return(_healthy_rest(), return_result=timeout_return)
    assert decision.action == fr.ACTION_ARM_AT_REST
    assert "timed out" in decision.operator_message

    for result in (ok_return, fail_return, timeout_return):
        decision = fr.decide_after_return(_healthy_non_rest(), return_result=result)
        assert decision.action == fr.ACTION_LEFT_ENGAGED
        assert decision.power_off_required is False
        assert "STILL away from handover rest" in decision.operator_message
        assert "NOT stopped" in decision.operator_message
        assert "retry ./scripts/return_right_arm.sh" in decision.operator_message
        assert "hard rules 12/13" in decision.operator_message

    decision = fr.decide_after_return(_healthy_non_rest(), return_result=ok_return)
    assert "exited 0" in decision.reason
    decision = fr.decide_after_return(_healthy_non_rest(), return_result=fail_return)
    assert "exited 1" in decision.reason
    decision = fr.decide_after_return(_healthy_non_rest(), return_result=timeout_return)
    assert "timed out" in decision.reason


# ---------------------------------------------------------------------------
# health_report_from_payload
# ---------------------------------------------------------------------------


def _healthy_payload(**overrides) -> dict:
    payload = {
        "schema_version": 1,
        "healthy": True,
        "lowstate_available": True,
        "observed_at": "2026-12-18T21:00:00+09:00",
        "thresholds": {
            "stop_temperature_c": 85.0,
            "warn_temperature_c": 70.0,
            "rest_tolerance_rad": 0.10,
        },
        "faults": [],
        "warnings": [],
        "right_at_rest": True,
        "right_rest_deviation_rad": 0.02,
        "right_rest_deviation_joint": "right_elbow_joint",
        "right_rest_deviation_index": 25,
        "left": {"side": "left", "at_rest": True, "faults": []},
        "right": {
            "side": "right",
            "at_rest": True,
            "rest_deviation_rad": 0.02,
            "rest_deviation_joint": "right_elbow_joint",
            "rest_deviation_index": 25,
            "faults": [],
        },
    }
    payload.update(overrides)
    return payload


def test_health_report_from_healthy_payload():
    report = fr.health_report_from_payload(_healthy_payload(), returncode=0)
    assert report.available is True
    assert report.healthy is True
    assert report.right_at_rest is True
    assert report.rest_deviation_rad == pytest.approx(0.02)
    assert report.rest_deviation_joint == "right_elbow_joint"
    assert report.rest_deviation_index == 25
    assert report.faults == ()
    assert report.error is None
    assert report.observed_at == "2026-12-18T21:00:00+09:00"


def test_health_report_from_unhealthy_payload_and_tolerance_recompute():
    payload = _healthy_payload(
        healthy=False,
        right_at_rest=False,
        right_rest_deviation_rad=0.7744,
        right_rest_deviation_joint="right_shoulder_roll_joint",
        right_rest_deviation_index=23,
        faults=[
            {
                "kind": "temperature",
                "message": "right_shoulder_roll_joint (index 23) temperature 111 C >= stop 85 C",
                "joint": "right_shoulder_roll_joint",
                "joint_index": 23,
                "value": 111.0,
            },
            {
                "kind": "mode",
                "message": "right_shoulder_roll_joint (index 23) mode=0 (expected 1)",
                "joint": "right_shoulder_roll_joint",
                "joint_index": 23,
                "value": 0.0,
            },
        ],
        warnings=["right_shoulder_yaw_joint (index 24) temperature 75 C >= warn 70 C"],
    )
    report = fr.health_report_from_payload(payload, returncode=1)
    assert report.available is True
    assert report.healthy is False
    assert report.right_at_rest is False
    assert len(report.faults) == 2
    assert "temperature:" in report.faults[0]
    assert "111" in report.faults[0]
    assert len(report.warnings) == 1
    assert report.error is None

    # A tighter tolerance in the worker must override the CLI's default flag.
    payload_at_008 = _healthy_payload(
        healthy=True, right_at_rest=True, right_rest_deviation_rad=0.08
    )
    assert fr.health_report_from_payload(
        payload_at_008, returncode=0, rest_tolerance_rad=0.10
    ).right_at_rest is True
    assert fr.health_report_from_payload(
        payload_at_008, returncode=0, rest_tolerance_rad=0.05
    ).right_at_rest is False

    # Nested right block is a fallback when top-level fields are absent.
    nested = {
        "healthy": True,
        "lowstate_available": True,
        "faults": [],
        "warnings": [],
        "right": {
            "at_rest": True,
            "rest_deviation_rad": 0.03,
            "rest_deviation_joint": "right_elbow_joint",
            "rest_deviation_index": 25,
        },
    }
    report = fr.health_report_from_payload(nested, returncode=0)
    assert report.available is True
    assert report.right_at_rest is True
    assert report.rest_deviation_rad == pytest.approx(0.03)
    assert report.rest_deviation_joint == "right_elbow_joint"


def test_health_report_from_no_data_and_bad_payloads():
    no_data = _healthy_payload(
        healthy=False,
        lowstate_available=False,
        observed_at=None,
        faults=[],
        warnings=[],
        right_at_rest=False,
        right_rest_deviation_rad=None,
        right_rest_deviation_joint=None,
        right_rest_deviation_index=None,
        error="no /lowstate within 8s",
    )
    report = fr.health_report_from_payload(no_data, returncode=2)
    assert report.available is False
    assert report.healthy is False
    assert report.right_at_rest is False
    assert report.error == "no /lowstate within 8s"
    assert "no /lowstate" in report.faults[0]

    report = fr.health_report_from_payload(None, returncode=2, stderr="no /lowstate within 8s")
    assert report.available is False
    assert report.healthy is False
    assert "no /lowstate" in report.error

    # Unhealthy without details still yields a fault, never healthy.
    report = fr.health_report_from_payload(
        {"healthy": False, "lowstate_available": True, "faults": []}, returncode=1
    )
    assert report.available is True
    assert report.healthy is False
    assert report.faults

    # Missing lowstate_available with rc=2 fails closed.
    report = fr.health_report_from_payload({"healthy": True}, returncode=2)
    assert report.available is False
    assert report.healthy is False


# ---------------------------------------------------------------------------
# recover(): branch coverage with injectable fakes
# ---------------------------------------------------------------------------


def test_recover_nothing_to_do_when_stack_not_running():
    io = FakeIO(stack_before=fr.StackStatus(running=False, raw="not running"))
    outcome = io.recover()
    assert outcome["status"] == "nothing_to_do"
    assert outcome["action"] == "nothing_to_do"
    assert outcome["planned_action"] == "nothing_to_do"
    assert outcome["executed"] is False
    assert outcome["power_off_required"] is False
    assert outcome["exit_code"] == 0
    assert io.calls == ["status"]  # health is not read and nothing is acted on
    assert outcome["stack"]["running_before"] is False
    assert outcome["stack"]["running_after"] is False
    assert outcome["health_before"] is None
    assert outcome["return"] is None
    assert "Nothing to recover" in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_recover_status_unknown_does_not_act():
    io = FakeIO(
        stack_before=fr.StackStatus(
            running=None, raw="weird output", error="could not parse status"
        )
    )
    outcome = io.recover()
    assert outcome["status"] == "status_unknown"
    assert outcome["action"] == "none"
    assert outcome["executed"] is False
    assert outcome["exit_code"] == 1
    assert io.calls == ["status"]
    assert outcome["stack"]["running_after"] is None
    assert "STATUS UNKNOWN" in outcome["operator_message"]
    assert "Do NOT send" in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_recover_unhealthy_stops_stack_and_says_power_off():
    io = FakeIO(
        health_queue=[_unhealthy()],
        stop_result=_cmd(("stop",), returncode=0, stdout="stop: clear"),
    )
    outcome = io.recover()
    assert outcome["status"] == "stack_stopped"
    assert outcome["action"] == "stop_stack"
    assert outcome["planned_action"] == "stop_stack"
    assert outcome["executed"] is True
    assert outcome["power_off_required"] is True
    assert outcome["exit_code"] == 1
    assert io.calls == ["status", "health", "stop"]
    assert outcome["stack"]["running_after"] is False
    assert outcome["stack"]["stop"]["ok"] is True
    assert "POWER OFF NOW" in outcome["operator_message"]
    assert "STOPPED" in outcome["operator_message"]
    assert "111" in outcome["operator_message"]
    assert outcome["return"] is None
    assert outcome["health_before"]["healthy"] is False
    assert outcome["right_at_rest"] is False
    _assert_json_safe(outcome)


def test_recover_lowstate_unavailable_stops_stack_and_says_power_off():
    io = FakeIO(health_queue=[_unavailable("no /lowstate within 8s")])
    outcome = io.recover()
    assert outcome["status"] == "stack_stopped"
    assert outcome["action"] == "stop_stack"
    assert outcome["executed"] is True
    assert outcome["power_off_required"] is True
    assert outcome["exit_code"] == 1
    assert io.calls == ["status", "health", "stop"]
    assert "POWER OFF NOW" in outcome["operator_message"]
    assert "/lowstate" in outcome["operator_message"]
    assert outcome["health_before"]["available"] is False
    _assert_json_safe(outcome)


def test_recover_stop_failure_still_gives_loud_power_off_instruction():
    io = FakeIO(
        health_queue=[_unavailable()],
        stop_result=_cmd(("stop",), returncode=1, stderr="stop: STILL RUNNING"),
    )
    outcome = io.recover()
    assert outcome["status"] == "stack_stop_failed"
    assert outcome["action"] == "stop_stack"
    assert outcome["executed"] is True
    assert outcome["power_off_required"] is True
    assert outcome["exit_code"] == 1
    assert io.calls == ["status", "health", "stop"]
    assert outcome["stack"]["running_after"] is True
    assert outcome["stack"]["stop"]["ok"] is False
    assert "STOP FAILED" in outcome["operator_message"]
    assert "POWER OFF NOW" in outcome["operator_message"]
    assert "run_g1_moveit.sh stop" in outcome["operator_message"]
    _assert_json_safe(outcome)

    io_timeout = FakeIO(
        health_queue=[_unhealthy()],
        stop_result=_cmd(
            ("stop",), returncode=None, timed_out=True,
            error="timeout after 60s", duration_s=60.0,
        ),
    )
    outcome = io_timeout.recover()
    assert outcome["status"] == "stack_stop_failed"
    assert "timed out" in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_recover_healthy_at_rest_skips_return():
    io = FakeIO(health_queue=[_healthy_rest()])
    outcome = io.recover()
    assert outcome["status"] == "arm_at_rest"
    assert outcome["action"] == "arm_at_rest"
    assert outcome["executed"] is False
    assert outcome["power_off_required"] is False
    assert outcome["exit_code"] == 0
    assert io.calls == ["status", "health"]  # return and stop never called
    assert outcome["stack"]["running_after"] is True
    assert outcome["health_after"] is None
    assert outcome["return"] is None
    assert "at handover rest" in outcome["operator_message"]
    assert "No return command" in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_recover_healthy_non_rest_returns_and_verifies_rest():
    io = FakeIO(
        health_queue=[_healthy_non_rest(), _healthy_rest()],
        return_result=_cmd(("return",), returncode=0, stdout="returned", duration_s=23.6),
    )
    outcome = io.recover()
    assert outcome["status"] == "arm_at_rest"
    assert outcome["action"] == "return_arm"
    assert outcome["planned_action"] == "return_arm"
    assert outcome["executed"] is True
    assert outcome["power_off_required"] is False
    assert outcome["exit_code"] == 0
    assert io.calls == ["status", "health", "return", "health"]
    assert outcome["return"]["ok"] is True
    assert outcome["return"]["returncode"] == 0
    assert outcome["return"]["duration_s"] == pytest.approx(23.6)
    assert outcome["health_after"]["right_at_rest"] is True
    assert outcome["rest_deviation_rad"] == pytest.approx(0.02)
    assert outcome["right_at_rest"] is True
    assert outcome["stack"]["running_after"] is True
    assert "returned to handover rest" in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_recover_return_fails_and_arm_still_non_rest_leaves_engaged():
    io = FakeIO(
        health_queue=[
            _healthy_non_rest(),
            _report(
                right_at_rest=False,
                deviation=0.48,
                joint="right_elbow_joint",
                index=25,
            ),
            _report(
                right_at_rest=False,
                deviation=0.48,
                joint="right_elbow_joint",
                index=25,
            ),
        ],
        return_results=[
            _cmd(
                ("return",), returncode=1, stdout="SETUP_ERROR",
                stderr="planning failed", duration_s=4.0,
            ),
            _cmd(
                ("return",), returncode=1, stdout="SETUP_ERROR",
                stderr="retrace failed again", duration_s=5.0,
            ),
        ],
    )
    outcome = io.recover()
    assert outcome["status"] == "left_engaged"
    assert outcome["action"] == "return_arm"
    assert outcome["planned_action"] == "return_arm"
    assert outcome["executed"] is True
    assert outcome["power_off_required"] is False
    assert outcome["exit_code"] == 1
    assert io.calls == [
        "status", "health", "return", "health", "return", "health",
    ]
    assert "stop" not in io.calls
    assert outcome["stack"]["running_after"] is True
    assert outcome["return"]["returncode"] == 1
    assert outcome["return"]["ok"] is False
    assert len(outcome["return_attempts"]) == 2
    assert outcome["health_after"]["healthy"] is True
    assert outcome["health_after"]["right_at_rest"] is False
    assert outcome["rest_deviation_rad"] == pytest.approx(0.48)
    assert "STILL away from handover rest" in outcome["operator_message"]
    assert "NOT stopped" in outcome["operator_message"]
    assert "RUNNING" in outcome["operator_message"]
    assert "retry ./scripts/return_right_arm.sh" in outcome["operator_message"]
    assert "RETURN FAILED after 2 attempt(s)" in outcome["operator_message"]
    assert outcome["reasons"]
    assert any("STILL non-rest" in reason for reason in outcome["reasons"])
    assert any("return failed after 2 attempt(s)" in w for w in outcome["warnings"])
    _assert_json_safe(outcome)


def test_recover_return_timeout_or_false_success_still_leaves_engaged():
    # Timeout, measured non-rest afterwards.
    io_timeout = FakeIO(
        health_queue=[_healthy_non_rest(), _healthy_non_rest()],
        return_result=_cmd(
            ("return",), returncode=None, timed_out=True,
            error="timeout after 150s", duration_s=150.0,
        ),
    )
    outcome = io_timeout.recover()
    assert outcome["status"] == "left_engaged"
    assert outcome["exit_code"] == 1
    assert outcome["return"]["timed_out"] is True
    assert io_timeout.calls == ["status", "health", "return", "health"]
    assert "timed out" in outcome["operator_message"]
    assert "STILL away from handover rest" in outcome["operator_message"]
    _assert_json_safe(outcome)

    # Script reported exit 0, but the measured pose disagrees -> never trust it.
    io_false_ok = FakeIO(
        health_queue=[
            _healthy_non_rest(), _healthy_non_rest(), _healthy_non_rest(),
        ],
        return_results=[
            _cmd(("return",), returncode=0, stdout="reported ok"),
            _cmd(("return",), returncode=0, stdout="reported ok again"),
        ],
    )
    outcome = io_false_ok.recover()
    assert outcome["status"] == "left_engaged"
    assert outcome["return"]["ok"] is True
    assert "exited 0" in outcome["operator_message"]
    assert outcome["exit_code"] == 1
    assert len(outcome["return_attempts"]) == 2
    assert io_false_ok.calls == [
        "status", "health", "return", "health", "return", "health",
    ]
    _assert_json_safe(outcome)


def test_recover_retries_once_after_quick_return_failure_and_succeeds():
    """I-45: retrace can fail once under heat; retry in the same stack."""
    io = FakeIO(
        health_queue=[
            _healthy_non_rest(),
            _report(
                right_at_rest=False,
                deviation=2.03,
                joint="right_wrist_roll_joint",
                index=28,
            ),
            _healthy_rest(),
        ],
        return_results=[
            _cmd(
                ("return",), returncode=1,
                stderr="retrace_descend_open_1_1: action failed",
                duration_s=19.5,
            ),
            _cmd(
                ("return",), returncode=0, stdout="returned on retry",
                duration_s=30.9,
            ),
        ],
        stop_result=_cmd(("run_g1_moveit.sh", "stop"), returncode=0),
    )
    outcome = io.recover(return_retry_delay_s=0.0)
    assert outcome["status"] == "arm_at_rest"
    assert outcome["action"] == "return_arm"
    assert outcome["executed"] is True
    assert outcome["exit_code"] == 0
    assert outcome["power_off_required"] is False
    assert io.calls == [
        "status", "health", "return", "health", "return", "health",
    ]
    assert "stop" not in io.calls
    assert outcome["return"]["ok"] is True
    assert outcome["return"]["duration_s"] == pytest.approx(30.9)
    assert len(outcome["return_attempts"]) == 2
    first, second = outcome["return_attempts"]
    assert first["attempt"] == 1
    assert first["return"]["ok"] is False
    assert first["post_action"] == "left_engaged"
    assert first["health_after"]["right_at_rest"] is False
    assert second["attempt"] == 2
    assert second["return"]["ok"] is True
    assert second["post_action"] == "arm_at_rest"
    assert "returned to handover rest" in outcome["operator_message"]
    assert any(
        "return succeeded on attempt 2" in w for w in outcome["warnings"]
    )
    _assert_json_safe(outcome)


def test_recover_return_attempts_can_be_disabled():
    io = FakeIO(
        health_queue=[_healthy_non_rest(), _healthy_non_rest()],
        return_results=[
            _cmd(("return",), returncode=1, stderr="failed", duration_s=5.0),
        ],
    )
    outcome = io.recover(return_attempts=1)
    assert outcome["status"] == "left_engaged"
    assert io.calls == ["status", "health", "return", "health"]
    assert len(outcome["return_attempts"]) == 1
    assert "RETURN FAILED after" not in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_recover_does_not_auto_retry_after_return_timeout():
    io = FakeIO(
        health_queue=[_healthy_non_rest(), _healthy_non_rest()],
        return_results=[
            _cmd(
                ("return",), returncode=None, timed_out=True,
                error="timeout after 150s", duration_s=150.0,
            ),
            _cmd(("return",), returncode=0),
        ],
    )
    outcome = io.recover()
    assert outcome["status"] == "left_engaged"
    assert io.calls == ["status", "health", "return", "health"]
    assert len(outcome["return_attempts"]) == 1
    assert any("not auto-retrying" in w for w in outcome["warnings"])
    _assert_json_safe(outcome)


def test_recover_return_fails_but_arm_reached_rest_is_still_safe():
    """E.g. right arm reached rest but the hand-home check reported a jam."""
    io = FakeIO(
        health_queue=[_healthy_non_rest(), _healthy_rest()],
        return_result=_cmd(
            ("return",), returncode=1,
            stderr="grasped: fingers stalled 1.17 rad short of the closed pose",
        ),
    )
    outcome = io.recover()
    assert outcome["status"] == "arm_at_rest"
    assert outcome["action"] == "return_arm"
    assert outcome["executed"] is True
    assert outcome["power_off_required"] is False
    assert outcome["exit_code"] == 0
    assert io.calls == ["status", "health", "return", "health"]
    assert "stop" not in io.calls
    assert outcome["return"]["returncode"] == 1
    assert "exited 1" in outcome["operator_message"]
    assert "hand" in outcome["operator_message"]
    assert any("return command did not succeed" in w for w in outcome["warnings"])
    _assert_json_safe(outcome)


def test_recover_post_return_unhealthy_or_unavailable_stops_stack():
    # Return reported success but the arm is now overheated / failed.
    io = FakeIO(
        health_queue=[_healthy_non_rest(), _unhealthy()],
        return_result=_cmd(("return",), returncode=0),
        stop_result=_cmd(("stop",), returncode=0),
    )
    outcome = io.recover()
    assert outcome["status"] == "stack_stopped"
    assert outcome["action"] == "return_arm"
    assert outcome["planned_action"] == "return_arm"
    assert outcome["executed"] is True
    assert outcome["power_off_required"] is True
    assert outcome["exit_code"] == 1
    assert io.calls == ["status", "health", "return", "health", "stop"]
    assert outcome["stack"]["running_after"] is False
    assert "POWER OFF NOW" in outcome["operator_message"]
    assert "post-return" in outcome["operator_message"]
    assert outcome["return"]["ok"] is True
    _assert_json_safe(outcome)

    # Post-return /lowstate unavailable -> also stop and fail closed.
    io_unavailable = FakeIO(
        health_queue=[_healthy_non_rest(), _unavailable("post-return timeout")],
        return_result=_cmd(("return",), returncode=0),
    )
    outcome = io_unavailable.recover()
    assert outcome["status"] == "stack_stopped"
    assert outcome["power_off_required"] is True
    assert io_unavailable.calls == ["status", "health", "return", "health", "stop"]
    assert "unavailable" in outcome["operator_message"]
    assert "POWER OFF NOW" in outcome["operator_message"]
    _assert_json_safe(outcome)

    # Return failed AND post-return unhealthy -> stop, not left_engaged.
    io_failed = FakeIO(
        health_queue=[_healthy_non_rest(), _unhealthy()],
        return_result=_cmd(("return",), returncode=1),
    )
    outcome = io_failed.recover()
    assert outcome["status"] == "stack_stopped"
    assert io_failed.calls == ["status", "health", "return", "health", "stop"]
    _assert_json_safe(outcome)


def test_recover_post_return_unhealthy_with_stop_failure():
    io = FakeIO(
        health_queue=[_healthy_non_rest(), _unhealthy()],
        return_result=_cmd(("return",), returncode=0),
        stop_result=_cmd(("stop",), returncode=1),
    )
    outcome = io.recover()
    assert outcome["status"] == "stack_stop_failed"
    assert outcome["power_off_required"] is True
    assert outcome["exit_code"] == 1
    assert "STOP FAILED" in outcome["operator_message"]
    assert "POWER OFF NOW" in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_recover_health_reader_returning_none_fails_closed():
    calls = []

    def fake_status():
        calls.append("status")
        return fr.StackStatus(running=True, raw="running:")

    def fake_health():
        calls.append("health")
        return None

    def fake_stop():
        calls.append("stop")
        return _cmd(("stop",), returncode=0)

    outcome = fr.recover(
        read_stack_status_fn=fake_status,
        read_health_fn=fake_health,
        stop_stack_fn=fake_stop,
    )
    assert outcome["status"] == "stack_stopped"
    assert outcome["power_off_required"] is True
    assert outcome["exit_code"] == 1
    assert calls == ["status", "health", "stop"]
    assert "POWER OFF NOW" in outcome["operator_message"]
    _assert_json_safe(outcome)


# ---------------------------------------------------------------------------
# Dry-run: inspection only, never acts
# ---------------------------------------------------------------------------


def test_dry_run_stack_not_running():
    io = FakeIO(stack_before=fr.StackStatus(running=False, raw="not running"))
    outcome = io.recover(dry_run=True)
    assert outcome["status"] == "nothing_to_do"
    assert outcome["dry_run"] is True
    assert outcome["executed"] is False
    assert outcome["exit_code"] == 0
    assert io.calls == ["status"]
    _assert_json_safe(outcome)


def test_dry_run_unhealthy_would_stop_without_stopping():
    io = FakeIO(health_queue=[_unhealthy()])
    outcome = io.recover(dry_run=True)
    assert outcome["status"] == "would_stop_stack"
    assert outcome["action"] == "stop_stack"
    assert outcome["planned_action"] == "stop_stack"
    assert outcome["dry_run"] is True
    assert outcome["executed"] is False
    assert outcome["power_off_required"] is True
    assert outcome["exit_code"] == 0
    assert io.calls == ["status", "health"]  # no stop, no return
    assert "[DRY RUN]" in outcome["operator_message"]
    assert "POWER OFF NOW" in outcome["operator_message"]
    _assert_json_safe(outcome)


def test_dry_run_healthy_at_rest_and_non_rest():
    io_rest = FakeIO(health_queue=[_healthy_rest()])
    outcome = io_rest.recover(dry_run=True)
    assert outcome["status"] == "arm_at_rest"
    assert outcome["action"] == "arm_at_rest"
    assert outcome["dry_run"] is True
    assert outcome["executed"] is False
    assert outcome["exit_code"] == 0
    assert io_rest.calls == ["status", "health"]
    _assert_json_safe(outcome)

    io_non_rest = FakeIO(health_queue=[_healthy_non_rest()])
    outcome = io_non_rest.recover(dry_run=True)
    assert outcome["status"] == "would_return_arm"
    assert outcome["action"] == "return_arm"
    assert outcome["planned_action"] == "return_arm"
    assert outcome["dry_run"] is True
    assert outcome["executed"] is False
    assert outcome["power_off_required"] is False
    assert outcome["exit_code"] == 0
    assert io_non_rest.calls == ["status", "health"]  # return never called
    assert "[DRY RUN]" in outcome["operator_message"]
    assert "return_right_arm.sh" in outcome["operator_message"]
    _assert_json_safe(outcome)


# ---------------------------------------------------------------------------
# Subprocess wrappers (monkeypatched subprocess.run; never the robot)
# ---------------------------------------------------------------------------


class _FakeProc:
    def __init__(self, returncode=0, stdout="", stderr=""):
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr


def _capture_run(monkeypatch, result=None, raises=None):
    calls = []

    def fake_run(argv, **kwargs):
        calls.append((argv, kwargs))
        if raises is not None:
            raise raises
        return result

    monkeypatch.setattr(fr.subprocess, "run", fake_run)
    return calls


def test_read_stack_status_wrapper_commands_and_parses(monkeypatch):
    calls = _capture_run(
        monkeypatch,
        _FakeProc(1, "running:\n123 123 00:01 ros2 launch g1_moveit ...\n"),
    )
    status = fr.read_stack_status(timeout_s=7.5)
    assert status.running is True
    assert status.error is None
    assert "running:" in status.raw
    argv, kwargs = calls[0]
    assert argv == [str(fr.STACK_SCRIPT), "status"]
    assert kwargs["cwd"] == str(WS)
    assert kwargs["timeout"] == 7.5
    assert kwargs.get("shell", False) is False
    assert kwargs["text"] is True
    assert kwargs["capture_output"] is True

    calls = _capture_run(monkeypatch, _FakeProc(0, "not running\n"))
    status = fr.read_stack_status()
    assert status.running is False
    assert calls[0][1]["timeout"] == fr.DEFAULT_STATUS_TIMEOUT_S

    calls = _capture_run(monkeypatch, _FakeProc(2, "boom"))
    status = fr.read_stack_status()
    assert status.running is None
    assert status.error and "could not determine" in status.error

    _capture_run(monkeypatch, raises=subprocess.TimeoutExpired("status", 1.0))
    status = fr.read_stack_status()
    assert status.running is None
    assert status.error and "timeout" in status.error

    _capture_run(monkeypatch, raises=OSError("not found"))
    status = fr.read_stack_status()
    assert status.running is None
    assert status.error and "not found" in status.error


def test_run_return_and_stop_wrappers_use_explicit_timeouts(monkeypatch):
    calls = []

    def fake_group(argv, *, timeout_s, cwd=WS):
        calls.append((argv, timeout_s, cwd))
        return fr.CommandResult(
            argv=tuple(argv), returncode=0, timed_out=False,
            stdout="returned\n", stderr="", duration_s=0.01,
        )

    monkeypatch.setattr(fr, "_run_command_group", fake_group)
    result = fr.run_return()
    assert result.ok() is True
    assert result.returncode == 0
    argv, timeout_s, cwd = calls[0]
    assert argv == [str(fr.RETURN_SCRIPT)]
    assert timeout_s == fr.DEFAULT_RETURN_TIMEOUT_S
    assert cwd == WS

    def failing_group(argv, *, timeout_s, cwd=WS):
        calls.append((argv, timeout_s, cwd))
        return fr.CommandResult(
            argv=tuple(argv), returncode=1, timed_out=False,
            stdout="", stderr="grasped: fingers stalled", duration_s=0.01,
        )

    monkeypatch.setattr(fr, "_run_command_group", failing_group)
    result = fr.run_return(timeout_s=12.5)
    assert result.ok() is False
    assert result.returncode == 1
    assert result.stderr == "grasped: fingers stalled"
    assert calls[-1][1] == 12.5

    def timed_out_group(argv, *, timeout_s, cwd=WS):
        return fr.CommandResult(
            argv=tuple(argv), returncode=None, timed_out=True,
            error="timeout after 150s (process group terminated)",
            duration_s=150.0,
        )

    monkeypatch.setattr(fr, "_run_command_group", timed_out_group)
    result = fr.run_return()
    assert result.timed_out is True
    assert result.returncode is None
    assert result.ok() is False
    assert "timeout" in result.error

    def ok_group(argv, *, timeout_s, cwd=WS):
        calls.append((argv, timeout_s, cwd))
        return fr.CommandResult(
            argv=tuple(argv), returncode=0, timed_out=False,
            stdout="stop: clear\n", stderr="", duration_s=0.01,
        )

    monkeypatch.setattr(fr, "_run_command_group", ok_group)
    result = fr.stop_stack()
    assert result.ok() is True
    argv, timeout_s, cwd = calls[-1]
    assert argv == [str(fr.STACK_SCRIPT), "stop"]
    assert timeout_s == fr.DEFAULT_STOP_TIMEOUT_S
    assert cwd == WS


def test_run_return_release_hand_appends_flag_and_parser_accepts_it(monkeypatch):
    calls = []

    def fake_group(argv, *, timeout_s, cwd=WS):
        calls.append(tuple(argv))
        return _cmd(tuple(argv), returncode=0)

    monkeypatch.setattr(fr, "_run_command_group", fake_group)
    assert fr.run_return().argv == (str(fr.RETURN_SCRIPT),)
    assert fr.run_return(release_hand=True).argv == (
        str(fr.RETURN_SCRIPT),
        "--release-hand",
    )
    assert calls == [
        (str(fr.RETURN_SCRIPT),),
        (str(fr.RETURN_SCRIPT), "--release-hand"),
    ]
    assert fr.build_parser().parse_args([]).release_hand is False
    assert fr.build_parser().parse_args(["--release-hand"]).release_hand is True


def test_recover_release_hand_reaches_the_default_return_runner(monkeypatch):
    calls = []

    def fake_run_return(*, timeout_s, script=fr.RETURN_SCRIPT, release_hand=False):
        calls.append(release_hand)
        return _cmd(("return_right_arm.sh",), returncode=0)

    monkeypatch.setattr(fr, "run_return", fake_run_return)
    health = iter([_healthy_non_rest(), _healthy_rest()])
    outcome = fr.recover(
        read_stack_status_fn=lambda: fr.StackStatus(running=True, raw="running"),
        read_health_fn=lambda: next(health),
        stop_stack_fn=lambda: _cmd(("stop",), returncode=0),
        release_hand=True,
        return_retry_delay_s=0.0,
    )
    assert calls == [True]
    assert outcome["release_hand"] is True
    assert outcome["status"] == "arm_at_rest"


def test_group_command_kills_the_whole_group_on_timeout(monkeypatch):
    signals = []

    class FakePopen:
        def __init__(self, argv, **kwargs):
            self.argv = argv
            self.kwargs = kwargs
            self.pid = 4242
            self.returncode = None
            self._calls = 0

        def communicate(self, timeout=None):
            self._calls += 1
            if self._calls == 1:
                raise subprocess.TimeoutExpired("return", timeout)
            self.returncode = -15
            return ("partial", "still running")

    monkeypatch.setattr(fr.subprocess, "Popen", FakePopen)
    monkeypatch.setattr(
        fr.os, "killpg",
        lambda pid, sig: signals.append((pid, sig)),
    )
    result = fr._run_command_group(["script"], timeout_s=5.0)
    assert result.timed_out is True
    assert result.error and "process group terminated" in result.error
    assert signals[0] == (4242, fr.signal.SIGTERM)
    assert (4242, fr.signal.SIGKILL) in signals


def test_group_command_normal_completion_does_not_kill(monkeypatch):
    signals = []

    class FakePopen:
        def __init__(self, argv, **kwargs):
            self.pid = 77
            self.returncode = 0
            assert kwargs["start_new_session"] is True

        def communicate(self, timeout=None):
            return ("done\n", "")

    monkeypatch.setattr(fr.subprocess, "Popen", FakePopen)
    monkeypatch.setattr(
        fr.os, "killpg", lambda pid, sig: signals.append((pid, sig))
    )
    result = fr._run_command_group(["script"], timeout_s=5.0)
    assert result.ok() is True
    assert result.stdout == "done\n"
    assert signals == []


def test_read_health_wrapper_invokes_cli_and_normalises(monkeypatch):
    healthy = _healthy_payload()
    calls = _capture_run(
        monkeypatch, _FakeProc(0, json.dumps(healthy) + "\n", "")
    )
    report = fr.read_health(timeout_s=2.0)
    assert report.available is True
    assert report.healthy is True
    assert report.right_at_rest is True
    argv, kwargs = calls[0]
    assert argv == [
        sys.executable,
        str(fr.ARM_HEALTH_CLI),
        "--json",
        "--timeout",
        "2",
        "--rest-tolerance",
        "0.1",
    ]
    assert kwargs["cwd"] == str(WS)
    assert kwargs["timeout"] == pytest.approx(7.0)
    assert kwargs.get("shell", False) is False
    assert kwargs["text"] is True
    assert kwargs["capture_output"] is True

    # Unhealthy CLI exit 1 with JSON.
    unhealthy = _healthy_payload(
        healthy=False,
        right_at_rest=False,
        right_rest_deviation_rad=0.7744,
        right_rest_deviation_joint="right_shoulder_roll_joint",
        right_rest_deviation_index=23,
        faults=[
            {
                "kind": "temperature",
                "message": "right_shoulder_roll_joint (index 23) temperature 111 C >= stop 85 C",
                "joint": "right_shoulder_roll_joint",
                "joint_index": 23,
                "value": 111.0,
            }
        ],
    )
    _capture_run(monkeypatch, _FakeProc(1, json.dumps(unhealthy), ""))
    report = fr.read_health(timeout_s=2.0)
    assert report.available is True
    assert report.healthy is False
    assert report.right_at_rest is False
    assert report.rest_deviation_rad == pytest.approx(0.7744)
    assert report.faults and "111" in report.faults[0]

    # Exit 2 / no data JSON -> unavailable (fail closed).
    no_data = _healthy_payload(
        healthy=False,
        lowstate_available=False,
        observed_at=None,
        faults=[],
        warnings=[],
        right_at_rest=False,
        right_rest_deviation_rad=None,
        right_rest_deviation_joint=None,
        right_rest_deviation_index=None,
        error="no /lowstate within 2s",
    )
    _capture_run(monkeypatch, _FakeProc(2, json.dumps(no_data), ""))
    report = fr.read_health(timeout_s=2.0)
    assert report.available is False
    assert report.healthy is False
    assert "no /lowstate" in report.error

    # Malformed stdout -> unavailable.
    _capture_run(monkeypatch, _FakeProc(0, "not json", ""))
    report = fr.read_health(timeout_s=2.0)
    assert report.available is False
    assert report.healthy is False
    assert "invalid JSON" in report.error

    # Timeout and launch failure -> unavailable.
    _capture_run(monkeypatch, raises=subprocess.TimeoutExpired("health", 7.0))
    report = fr.read_health(timeout_s=2.0)
    assert report.available is False
    assert "timed out" in report.error

    _capture_run(monkeypatch, raises=OSError("no such file"))
    report = fr.read_health(timeout_s=2.0)
    assert report.available is False
    assert "could not run" in report.error


def test_script_paths_resolve_from_workspace_root():
    assert fr.STACK_SCRIPT == WS / "scripts" / "run_g1_moveit.sh"
    assert fr.RETURN_SCRIPT == WS / "scripts" / "return_right_arm.sh"
    assert fr.ARM_HEALTH_CLI == WS / "tools" / "arm_health.py"
    assert fr.STACK_SCRIPT.is_file()
    assert fr.RETURN_SCRIPT.is_file()
    assert fr.ARM_HEALTH_CLI.is_file()


def test_recover_rejects_bad_timeouts_and_tolerance():
    with pytest.raises(fr.ArmHealthConfigError):
        fr.recover(rest_tolerance_rad=0.2)
    with pytest.raises(fr.ArmHealthConfigError):
        fr.recover(return_timeout_s=0.0)
    for bad in (0, 4, -1, True):
        with pytest.raises(fr.ArmHealthConfigError):
            fr.recover(return_attempts=bad)
    with pytest.raises(fr.ArmHealthConfigError):
        fr.recover(return_retry_delay_s=-0.1)


# ---------------------------------------------------------------------------
# CLI main()
# ---------------------------------------------------------------------------


def _install_module_fakes(monkeypatch, io: FakeIO):
    monkeypatch.setattr(fr, "read_stack_status", lambda **kwargs: io.read_stack_status())
    monkeypatch.setattr(fr, "read_health", lambda **kwargs: io.read_health())
    monkeypatch.setattr(fr, "run_return", lambda **kwargs: io.run_return())
    monkeypatch.setattr(fr, "stop_stack", lambda **kwargs: io.stop_stack())


def test_cli_main_json_output_is_pure_json_and_exit_code(monkeypatch, capsys):
    io = FakeIO(health_queue=[_healthy_non_rest(), _healthy_rest()])
    _install_module_fakes(monkeypatch, io)
    code = fr.main(["--json"])
    assert code == 0
    captured = capsys.readouterr()
    payload = json.loads(captured.out)  # stdout is exactly one JSON object
    assert payload["status"] == "arm_at_rest"
    assert payload["action"] == "return_arm"
    assert payload["dry_run"] is False
    assert payload["exit_code"] == 0
    assert "OPERATOR:" in captured.err
    assert "handover rest" in captured.err
    assert "checking MoveIt/arm stack status" in captured.err
    assert "checking MoveIt/arm stack status" not in captured.out
    assert io.calls == ["status", "health", "return", "health"]


def test_cli_main_dry_run_never_runs_return_or_stop(monkeypatch, capsys):
    io = FakeIO(health_queue=[_healthy_non_rest()])

    def forbidden(*args, **kwargs):
        raise AssertionError("dry-run must never run return or stop")

    io.run_return = forbidden  # type: ignore[method-assign]
    io.stop_stack = forbidden  # type: ignore[method-assign]
    _install_module_fakes(monkeypatch, io)
    code = fr.main(["--json", "--dry-run"])
    assert code == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["status"] == "would_return_arm"
    assert payload["dry_run"] is True
    assert payload["executed"] is False
    assert io.calls == ["status", "health"]
    assert "[DRY RUN]" in payload["operator_message"]


def test_cli_main_left_engaged_returns_nonzero_and_loud_message(monkeypatch, capsys):
    io = FakeIO(
        health_queue=[
            _healthy_non_rest(),
            _report(right_at_rest=False, deviation=0.48, joint="right_elbow_joint", index=25),
            _report(right_at_rest=False, deviation=0.48, joint="right_elbow_joint", index=25),
        ],
        return_results=[
            _cmd(("return",), returncode=1, stderr="planning failed"),
            _cmd(("return",), returncode=1, stderr="planning failed again"),
        ],
    )
    _install_module_fakes(monkeypatch, io)
    code = fr.main(["--json"])
    assert code == 1
    captured = capsys.readouterr()
    payload = json.loads(captured.out)
    assert payload["status"] == "left_engaged"
    assert payload["exit_code"] == 1
    assert payload["power_off_required"] is False
    assert payload["stack"]["running_after"] is True
    assert len(payload["return_attempts"]) == 2
    assert "STILL away from handover rest" in payload["operator_message"]
    assert "RETURN FAILED after 2 attempt(s)" in payload["operator_message"]
    assert "STILL away from handover rest" in captured.err


def test_cli_main_stack_stopped_and_text_mode(monkeypatch, capsys):
    io = FakeIO(health_queue=[_unhealthy()])
    _install_module_fakes(monkeypatch, io)
    code = fr.main([])
    assert code == 1
    out = capsys.readouterr().out
    assert "G1 FAILURE RECOVERY" in out
    assert "status: stack_stopped" in out
    assert "POWER OFF NOW" in out
    assert "OPERATOR MESSAGE:" in out
    assert io.calls == ["status", "health", "stop"]


def test_cli_main_invalid_arguments_do_not_touch_robot(monkeypatch, capsys):
    def forbidden(*args, **kwargs):
        raise AssertionError("invalid args must not read status/health or act")

    monkeypatch.setattr(fr, "read_stack_status", forbidden)
    monkeypatch.setattr(fr, "read_health", forbidden)
    monkeypatch.setattr(fr, "run_return", forbidden)
    monkeypatch.setattr(fr, "stop_stack", forbidden)
    for argv in (
        ["--rest-tolerance", "0.2"],
        ["--return-timeout", "0"],
        ["--return-attempts", "0"],
        ["--return-attempts", "4"],
        ["--return-retry-delay", "-1"],
        ["--health-timeout", "-1"],
        ["--status-timeout", "nan"],
    ):
        code = fr.main(argv)
        assert code == 2
        assert "ERROR" in capsys.readouterr().err


def test_cli_help_mentions_all_options(monkeypatch, capsys):
    with pytest.raises(SystemExit) as excinfo:
        fr.main(["--help"])
    assert excinfo.value.code == 0
    text = capsys.readouterr().out
    for flag in (
        "--json",
        "--dry-run",
        "--health-timeout",
        "--return-timeout",
        "--return-attempts",
        "--return-retry-delay",
        "--stop-timeout",
        "--status-timeout",
        "--rest-tolerance",
    ):
        assert flag in text
