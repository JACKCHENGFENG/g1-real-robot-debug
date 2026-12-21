#!/usr/bin/env python3
"""Ordered failure cleanup for the G1 arm stack (hard rules 12/13, I-26).

``tools/grasp_session.py`` calls this worker after a failed execution while the
arm stack is still running.  The worker inspects the stack and ``/lowstate``
(read-only) and then follows exactly one safe path:

1. Stack not running                -> ``nothing_to_do`` (no command sent).
2. Any arm unhealthy or no usable
   ``/lowstate`` health (mode != 1,
   motorstate != 0, temperature >=
   stop threshold, lowstate
   unavailable)                      -> do NOT send arm commands; run
                                        ``scripts/run_g1_moveit.sh stop``;
                                        report ``stack_stopped`` plus a loud
                                        ``POWER OFF NOW`` message.  If the stop
                                        fails, report ``stack_stop_failed``.
3. Healthy, right arm already within
   0.10 rad of handover rest         -> ``arm_at_rest`` (no return command).
4. Healthy, right arm non-rest       -> run ``scripts/return_right_arm.sh``
                                        (timeout ~150 s) in the same engaged
                                        stack, then re-read ``/lowstate``:
                                        * at rest                   -> ``arm_at_rest``
                                        * still non-rest & healthy  -> retry the
                                          same-stack return once more (I-45;
                                          timeout failures are not auto-retried
                                          to preserve the recovery budget),
                                          then leave the stack engaged and
                                          report ``left_engaged`` with loud
                                          instructions if still non-rest
                                        * unhealthy / unavailable   -> stop the
                                          stack, report ``stack_stopped`` +
                                          ``POWER OFF NOW``.

``--dry-run`` performs the read-only inspection and reports what it *would* do
(``would_stop_stack`` / ``would_return_arm`` / ``nothing_to_do`` /
``arm_at_rest``) without running any stop or return command.  ``--json`` prints
one JSON object on stdout (progress/operator messages go to stderr) so
``grasp_session.py`` can parse the outcome.

No command is sent beyond ``scripts/run_g1_moveit.sh status|stop`` and
``scripts/return_right_arm.sh``.  Nothing here publishes ROS topics, switches
``g1_arm_example``, or touches the camera.  All subprocesses use explicit
timeouts and no shell.

Exit codes (this worker; the health CLI has its own 0/1/2 contract):
* 0 - safe end state: ``nothing_to_do``, ``arm_at_rest``, or a dry run.
* 1 - operator action required: ``stack_stopped`` (power off),
  ``stack_stop_failed``, ``left_engaged``, or ``status_unknown``.
* 2 - invalid arguments/configuration or an unexpected crash.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

WS = Path(__file__).resolve().parent.parent
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))

from g1_core.robot_model import URDF_JOINT_NAMES  # noqa: E402
from g1_moveit.arm_health import (  # noqa: E402
    ArmHealthConfigError,
    ArmHealthError,
    DEFAULT_REST_TOLERANCE_RAD,
    DEFAULT_STOP_TEMPERATURE_C,
    DEFAULT_WARN_TEMPERATURE_C,
    validate_thresholds,
)

STACK_SCRIPT = WS / "scripts" / "run_g1_moveit.sh"
RETURN_SCRIPT = WS / "scripts" / "return_right_arm.sh"
ARM_HEALTH_CLI = WS / "tools" / "arm_health.py"

DEFAULT_HEALTH_TIMEOUT_S = 8.0
DEFAULT_RETURN_TIMEOUT_S = 150.0
DEFAULT_RETURN_ATTEMPTS = 2
MAX_RETURN_ATTEMPTS = 3
DEFAULT_RETURN_RETRY_DELAY_S = 0.5
DEFAULT_STOP_TIMEOUT_S = 60.0
DEFAULT_STATUS_TIMEOUT_S = 15.0
DEFAULT_OUTPUT_TAIL_CHARS = 4000

ACTION_NOTHING_TO_DO = "nothing_to_do"
ACTION_STOP_STACK = "stop_stack"
ACTION_ARM_AT_REST = "arm_at_rest"
ACTION_RETURN_ARM = "return_arm"
ACTION_LEFT_ENGAGED = "left_engaged"


# ---------------------------------------------------------------------------
# Records
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class HealthReport:
    """Normalised arm health read from ``tools/arm_health.py --json``."""

    available: bool
    healthy: bool
    right_at_rest: bool
    rest_deviation_rad: Optional[float]
    rest_deviation_joint: Optional[str]
    rest_deviation_index: Optional[int]
    faults: Tuple[str, ...] = ()
    warnings: Tuple[str, ...] = ()
    observed_at: Optional[str] = None
    error: Optional[str] = None
    rest_tolerance_rad: float = DEFAULT_REST_TOLERANCE_RAD

    def to_dict(self) -> Dict[str, Any]:
        return {
            "available": self.available,
            "healthy": self.healthy,
            "right_at_rest": self.right_at_rest,
            "rest_deviation_rad": self.rest_deviation_rad,
            "rest_deviation_joint": self.rest_deviation_joint,
            "rest_deviation_index": self.rest_deviation_index,
            "rest_tolerance_rad": self.rest_tolerance_rad,
            "faults": list(self.faults),
            "warnings": list(self.warnings),
            "observed_at": self.observed_at,
            "error": self.error,
        }


@dataclass(frozen=True)
class StackStatus:
    """Result of ``scripts/run_g1_moveit.sh status``."""

    running: Optional[bool]
    raw: str = ""
    error: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "running": self.running,
            "raw": self.raw,
            "error": self.error,
        }


@dataclass(frozen=True)
class CommandResult:
    """Result of one subprocess invocation with an explicit timeout."""

    argv: Tuple[str, ...]
    returncode: Optional[int] = None
    timed_out: bool = False
    stdout: str = ""
    stderr: str = ""
    error: Optional[str] = None
    duration_s: float = 0.0

    def ok(self) -> bool:
        return self.returncode == 0 and not self.timed_out and self.error is None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "argv": list(self.argv),
            "returncode": self.returncode,
            "timed_out": self.timed_out,
            "ok": self.ok(),
            "duration_s": round(self.duration_s, 3),
            "error": self.error,
            "stdout_tail": _tail(self.stdout),
            "stderr_tail": _tail(self.stderr),
        }


@dataclass(frozen=True)
class RecoveryDecision:
    """Pure decision produced by :func:`decide_recovery` / :func:`decide_after_return`."""

    action: str
    reason: str
    operator_message: str
    power_off_required: bool = False

    def to_dict(self) -> Dict[str, Any]:
        return {
            "action": self.action,
            "reason": self.reason,
            "operator_message": self.operator_message,
            "power_off_required": self.power_off_required,
        }


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------


def _iso_now() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _tail(text: Optional[str], limit: int = DEFAULT_OUTPUT_TAIL_CHARS) -> str:
    if text is None:
        return ""
    value = str(text)
    if len(value) <= limit:
        return value
    return "..." + value[-limit:]


def _text(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")
    return str(value)


def _optional_float(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _optional_int(value: Any) -> Optional[int]:
    if value is None or isinstance(value, bool):
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _append_unique(items: List[str], values: Sequence[str]) -> None:
    for value in values:
        if value and value not in items:
            items.append(value)


def _finite_positive(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ArmHealthConfigError(f"{label} must be a number, got {value!r}")
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise ArmHealthConfigError(f"{label} must be finite and > 0, got {value!r}")
    return number


def _finite_nonnegative(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ArmHealthConfigError(f"{label} must be a number, got {value!r}")
    number = float(value)
    if not math.isfinite(number) or number < 0.0:
        raise ArmHealthConfigError(
            f"{label} must be finite and >= 0, got {value!r}"
        )
    return number


def _valid_return_attempts(value: Any) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ArmHealthConfigError(
            f"return_attempts must be an integer, got {value!r}"
        )
    if not (1 <= value <= MAX_RETURN_ATTEMPTS):
        raise ArmHealthConfigError(
            f"return_attempts must be in [1, {MAX_RETURN_ATTEMPTS}], got {value!r}"
        )
    return int(value)


# ---------------------------------------------------------------------------
# Pure decisions
# ---------------------------------------------------------------------------


def parse_stack_status(
    returncode: Optional[int], stdout: Optional[str], stderr: Optional[str]
) -> Optional[bool]:
    """Parse ``run_g1_moveit.sh status`` output into running/not-running.

    Returns ``True`` (running), ``False`` (not running), or ``None`` when the
    output is unrecognised (callers must not guess / must not send commands).
    """
    text = f"{stdout or ''}\n{stderr or ''}"
    if "running:" in text:
        return True
    if "not running" in text:
        return False
    if returncode == 0:
        return False
    if returncode == 1:
        return True
    return None


def _deviation_detail(health: HealthReport) -> str:
    tolerance = health.rest_tolerance_rad
    joint = health.rest_deviation_joint or "right arm"
    deviation = health.rest_deviation_rad
    if deviation is None:
        return f"rest deviation unknown (tolerance {tolerance:.2f} rad)"
    return (
        f"max deviation {deviation:.4f} rad at {joint}, tolerance "
        f"{tolerance:.2f} rad"
    )


def _return_detail(return_result: Optional[CommandResult]) -> str:
    if return_result is None:
        return "no return command was run"
    if return_result.timed_out:
        return (
            "return command timed out after "
            f"{return_result.duration_s:.0f} s"
        )
    if return_result.error is not None and return_result.returncode is None:
        return f"return command failed to start ({return_result.error})"
    return f"return script exited {return_result.returncode}"


def _command_failure_detail(result: CommandResult) -> str:
    if result.timed_out:
        return f"timed out after {result.duration_s:.0f} s"
    if result.error is not None and result.returncode is None:
        return f"could not start: {result.error}"
    return f"exit {result.returncode}"


def _power_off_operator_message(reason: str, *, stop_state: str) -> str:
    """Loud operator instruction for the unhealthy/lowstate-unavailable path."""
    if stop_state == "stopped":
        lead = f"Arm stack STOPPED. POWER OFF NOW: {reason}."
    elif stop_state == "failed":
        lead = f"STOP FAILED: the arm stack may still be running. POWER OFF NOW: {reason}."
    else:
        lead = f"POWER OFF NOW: {reason}."
    tail = (
        " Do NOT restart the stack, do NOT enable g1_arm_example, and do NOT "
        "send arm commands. Power the robot off and let it cool. After restart, "
        "first run a read-only check (python3 tools/arm_health.py): every arm "
        "motor must have mode=1, motorstate=0 and temperature below "
        f"{DEFAULT_WARN_TEMPERATURE_C:g} C (the warning threshold) before any "
        "motion or stack start."
    )
    if stop_state == "failed":
        tail += (
            " If the stack is still alive, run ./scripts/run_g1_moveit.sh stop "
            "once more or power the robot off immediately."
        )
    return lead + tail


def decide_recovery(
    stack_running: bool, health: Optional[HealthReport]
) -> RecoveryDecision:
    """Decide the recovery action from stack status and arm health (pure).

    Branches (in order): not running -> nothing_to_do; unavailable/unhealthy
    -> stop_stack (POWER OFF NOW); at rest -> arm_at_rest; else -> return_arm.
    """
    if not stack_running:
        return RecoveryDecision(
            action=ACTION_NOTHING_TO_DO,
            reason="MoveIt/arm stack is not running",
            operator_message=(
                "The MoveIt/arm stack is not running. Nothing to recover; no arm "
                "command was sent."
            ),
            power_off_required=False,
        )

    if health is None or not health.available:
        detail = ""
        if health is not None and health.error:
            detail = f": {health.error}"
        reason = f"no usable /lowstate arm health data{detail}"
        return RecoveryDecision(
            action=ACTION_STOP_STACK,
            reason=reason,
            operator_message=_power_off_operator_message(reason, stop_state="needed"),
            power_off_required=True,
        )

    if not health.healthy:
        fault_text = "; ".join(health.faults) if health.faults else "arm health is unsafe"
        reason = f"arm health is unsafe: {fault_text}"
        return RecoveryDecision(
            action=ACTION_STOP_STACK,
            reason=reason,
            operator_message=_power_off_operator_message(reason, stop_state="needed"),
            power_off_required=True,
        )

    detail = _deviation_detail(health)
    if health.right_at_rest:
        return RecoveryDecision(
            action=ACTION_ARM_AT_REST,
            reason=f"right arm is at handover rest ({detail})",
            operator_message=(
                f"Right arm is at handover rest ({detail}). No return command was "
                "sent. The arm stack is still running; stop it deliberately "
                "(./scripts/run_g1_moveit.sh stop) if no further motion is needed."
            ),
            power_off_required=False,
        )

    return RecoveryDecision(
        action=ACTION_RETURN_ARM,
        reason=f"right arm is healthy but non-rest ({detail})",
        operator_message=(
            f"Right arm is healthy but not at handover rest ({detail}). Run the "
            "same-stack controlled return (./scripts/return_right_arm.sh); do NOT "
            "stop the stack while the arm is non-rest, and keep monitoring "
            "/lowstate temperature/mode."
        ),
        power_off_required=False,
    )


def decide_after_return(
    health: Optional[HealthReport],
    *,
    return_result: Optional[CommandResult] = None,
) -> RecoveryDecision:
    """Decide what to do after ``scripts/return_right_arm.sh`` (pure).

    Success is defined by the re-read measured pose: right arm within the rest
    tolerance.  The return script's exit code is reported but never trusted
    over the measurement.  Post-return unhealthy/unavailable data stops the
    stack; healthy non-rest keeps it engaged and asks the operator to act.
    """
    return_ok = bool(return_result is not None and return_result.ok())
    return_detail = _return_detail(return_result)

    if health is None or not health.available:
        detail = ""
        if health is not None and health.error:
            detail = f": {health.error}"
        reason = (
            "post-return /lowstate arm health is unavailable"
            f"{detail}; cannot verify the arm is at rest"
        )
        return RecoveryDecision(
            action=ACTION_STOP_STACK,
            reason=reason,
            operator_message=_power_off_operator_message(reason, stop_state="needed"),
            power_off_required=True,
        )

    if not health.healthy:
        fault_text = "; ".join(health.faults) if health.faults else "arm health is unsafe"
        reason = f"post-return arm health is unsafe: {fault_text}"
        return RecoveryDecision(
            action=ACTION_STOP_STACK,
            reason=reason,
            operator_message=_power_off_operator_message(reason, stop_state="needed"),
            power_off_required=True,
        )

    detail = _deviation_detail(health)
    if health.right_at_rest:
        if return_ok:
            message = (
                f"Right arm returned to handover rest ({detail}). The arm stack "
                "remains running and engaged; stop it deliberately "
                "(./scripts/run_g1_moveit.sh stop) when no further motion is needed."
            )
            reason = f"right arm reached handover rest after return ({detail})"
        else:
            message = (
                f"Right arm is at handover rest ({detail}), but {return_detail}. "
                "The arm is safe; the return script's hand closure/home check may "
                "be incomplete - inspect the right hand (./scripts/home_right_hand.sh "
                "or python3 tools/home_hands.py --side right) before any next grasp. "
                "The arm stack remains running and engaged."
            )
            reason = (
                f"right arm is at handover rest ({detail}) but the return script "
                f"did not succeed ({return_detail})"
            )
        return RecoveryDecision(
            action=ACTION_ARM_AT_REST,
            reason=reason,
            operator_message=message,
            power_off_required=False,
        )

    reason = (
        f"right arm is STILL non-rest after the return attempt ({detail}; "
        f"{return_detail})"
    )
    message = (
        "ACTION REQUIRED: right arm is STILL away from handover rest after the "
        f"return attempt ({detail}; {return_detail}). The arm stack was NOT stopped "
        "by this tool and remains RUNNING with /arm_sdk engaged (confirm with "
        "./scripts/run_g1_moveit.sh status). Do NOT leave the arm in this non-rest "
        "pose: retry ./scripts/return_right_arm.sh in the same stack, and keep "
        "watching /lowstate temperature/mode. If any arm motor reaches >= "
        f"{DEFAULT_STOP_TEMPERATURE_C:g} C, mode != 1, or motorstate != 0, stop "
        "with ./scripts/run_g1_moveit.sh stop and POWER OFF immediately. Do not "
        "run diagnostics in a non-rest pose for more than about 1 minute (hard "
        "rules 12/13)."
    )
    return RecoveryDecision(
        action=ACTION_LEFT_ENGAGED,
        reason=reason,
        operator_message=message,
        power_off_required=False,
    )


# ---------------------------------------------------------------------------
# Subprocess wrappers (no shell, explicit timeouts)
# ---------------------------------------------------------------------------


def _run_command(
    argv: Sequence[str], *, timeout_s: float, cwd: Path = WS
) -> CommandResult:
    argv_tuple = tuple(str(part) for part in argv)
    started = time.monotonic()
    try:
        proc = subprocess.run(
            list(argv_tuple),
            cwd=str(cwd),
            text=True,
            capture_output=True,
            timeout=float(timeout_s),
        )
    except subprocess.TimeoutExpired as exc:
        return CommandResult(
            argv=argv_tuple,
            returncode=None,
            timed_out=True,
            stdout=_text(exc.stdout),
            stderr=_text(exc.stderr),
            error=f"timeout after {timeout_s:g}s",
            duration_s=time.monotonic() - started,
        )
    except OSError as exc:
        return CommandResult(
            argv=argv_tuple,
            returncode=None,
            timed_out=False,
            error=str(exc),
            duration_s=time.monotonic() - started,
        )
    return CommandResult(
        argv=argv_tuple,
        returncode=int(proc.returncode),
        timed_out=False,
        stdout=_text(proc.stdout),
        stderr=_text(proc.stderr),
        error=None,
        duration_s=time.monotonic() - started,
    )


def _run_command_group(
    argv: Sequence[str], *, timeout_s: float, cwd: Path = WS
) -> CommandResult:
    """Run a command in its own process group and kill the whole group on timeout.

    ``run_return`` starts ``plan_return.py`` and then ``run_staged_plan`` as
    children of the return shell.  Killing only the shell on timeout can leave
    the trajectory executor running and still sending arm commands.  Running
    in a new session lets the timeout path terminate the entire group
    (SIGTERM, then SIGKILL) before recovery reports back.
    """
    argv_tuple = tuple(str(part) for part in argv)
    started = time.monotonic()
    try:
        proc = subprocess.Popen(
            list(argv_tuple),
            cwd=str(cwd),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            start_new_session=True,
        )
    except OSError as exc:
        return CommandResult(
            argv=argv_tuple,
            returncode=None,
            timed_out=False,
            error=str(exc),
            duration_s=time.monotonic() - started,
        )
    try:
        stdout, stderr = proc.communicate(timeout=float(timeout_s))
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            stdout, stderr = proc.communicate(timeout=3.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                stdout, stderr = proc.communicate(timeout=3.0)
            except subprocess.TimeoutExpired:
                stdout, stderr = "", ""
        # A shell can die on SIGTERM while its children ignore it; make sure
        # no process in the group survives.
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        return CommandResult(
            argv=argv_tuple,
            returncode=None,
            timed_out=True,
            stdout=_text(stdout),
            stderr=_text(stderr),
            error=f"timeout after {timeout_s:g}s (process group terminated)",
            duration_s=time.monotonic() - started,
        )
    except OSError as exc:
        return CommandResult(
            argv=argv_tuple,
            returncode=None,
            timed_out=False,
            error=str(exc),
            duration_s=time.monotonic() - started,
        )
    return CommandResult(
        argv=argv_tuple,
        returncode=int(proc.returncode),
        timed_out=False,
        stdout=_text(stdout),
        stderr=_text(stderr),
        error=None,
        duration_s=time.monotonic() - started,
    )


def _combined_text(result: CommandResult) -> str:
    parts = [part.rstrip() for part in (result.stdout, result.stderr) if part and part.strip()]
    return "\n".join(parts)


def read_stack_status(
    *, timeout_s: float = DEFAULT_STATUS_TIMEOUT_S, script: Path = STACK_SCRIPT
) -> StackStatus:
    """Run ``scripts/run_g1_moveit.sh status`` (read-only)."""
    result = _run_command([str(script), "status"], timeout_s=timeout_s)
    text = _combined_text(result)
    if result.returncode is None and result.error:
        return StackStatus(running=None, raw=_tail(text, 2000), error=result.error)
    running = parse_stack_status(result.returncode, result.stdout, result.stderr)
    error = None
    if running is None:
        error = (
            "could not determine stack status from run_g1_moveit.sh status "
            f"({_command_failure_detail(result)}): {_tail(text, 500)}"
        )
    return StackStatus(running=running, raw=_tail(text, 2000), error=error)


def _fault_text(item: Any) -> str:
    if isinstance(item, Mapping):
        kind = str(item.get("kind") or "fault")
        message = str(item.get("message") or "").strip()
        return f"{kind}: {message}" if message else kind
    return str(item)


def health_report_from_payload(
    payload: Any,
    *,
    returncode: Optional[int] = None,
    stderr: str = "",
    rest_tolerance_rad: float = DEFAULT_REST_TOLERANCE_RAD,
    error: Optional[str] = None,
) -> HealthReport:
    """Normalise ``tools/arm_health.py --json`` output into a HealthReport.

    ``arm_health.py`` exit 0 = healthy, 1 = unhealthy, 2 = no data/timeout.
    Anything other than a parseable, available payload becomes
    ``available=False, healthy=False`` so callers fail closed.
    """
    if not isinstance(payload, Mapping):
        message = error or (
            f"arm_health.py produced no JSON (exit {returncode})"
        )
        stderr_tail = _tail(stderr, 800)
        if stderr_tail and stderr_tail not in message:
            message = f"{message}: {stderr_tail}"
        return HealthReport(
            available=False,
            healthy=False,
            right_at_rest=False,
            rest_deviation_rad=None,
            rest_deviation_joint=None,
            rest_deviation_index=None,
            faults=(f"no usable /lowstate health data: {message}",),
            warnings=(),
            observed_at=None,
            error=message,
            rest_tolerance_rad=rest_tolerance_rad,
        )

    payload_available = payload.get("lowstate_available")
    if payload_available is None:
        payload_available = returncode in (0, 1)
    available = bool(payload_available) and (returncode is None or returncode in (0, 1))

    raw_healthy = payload.get("healthy")
    if raw_healthy is None:
        raw_healthy = returncode == 0
    healthy = available and bool(raw_healthy) and (
        returncode is None or returncode in (0, 1)
    )

    faults = tuple(
        _fault_text(item) for item in (payload.get("faults") or []) if item is not None
    )
    payload_error = payload.get("error")
    error_text: Optional[str] = None
    if not available:
        error_text = str(payload_error or "").strip() or _tail(stderr, 800) or (
            "no usable /lowstate data"
        )
        if not faults:
            faults = (f"no usable /lowstate health data: {error_text}",)
    elif not healthy and not faults:
        faults = ("arm health reported unhealthy without fault details",)

    right = payload.get("right")
    right_map = right if isinstance(right, Mapping) else {}
    rest_deviation = _optional_float(payload.get("right_rest_deviation_rad"))
    if rest_deviation is None:
        rest_deviation = _optional_float(right_map.get("rest_deviation_rad"))
    joint = payload.get("right_rest_deviation_joint")
    if joint is None:
        joint = right_map.get("rest_deviation_joint")
    joint = str(joint) if joint is not None else None
    index = _optional_int(payload.get("right_rest_deviation_index"))
    if index is None:
        index = _optional_int(right_map.get("rest_deviation_index"))
    if joint is None and index is not None and 0 <= index < len(URDF_JOINT_NAMES):
        joint = URDF_JOINT_NAMES[index]

    at_rest_flag = payload.get("right_at_rest")
    if at_rest_flag is None:
        at_rest_flag = right_map.get("at_rest")
    if available and rest_deviation is not None:
        # Recompute with the worker's tolerance so a stricter --rest-tolerance
        # cannot be masked by the CLI's default 0.10 rad.
        right_at_rest = rest_deviation <= float(rest_tolerance_rad)
    elif available and at_rest_flag is not None:
        right_at_rest = bool(at_rest_flag)
    else:
        right_at_rest = False

    warnings = tuple(
        str(item) for item in (payload.get("warnings") or []) if item is not None
    )
    observed_at = payload.get("observed_at")
    observed_at = str(observed_at) if observed_at is not None else None
    return HealthReport(
        available=available,
        healthy=healthy,
        right_at_rest=right_at_rest,
        rest_deviation_rad=rest_deviation,
        rest_deviation_joint=joint,
        rest_deviation_index=index,
        faults=faults,
        warnings=warnings,
        observed_at=observed_at,
        error=error_text,
        rest_tolerance_rad=float(rest_tolerance_rad),
    )


def read_health(
    *,
    timeout_s: float = DEFAULT_HEALTH_TIMEOUT_S,
    rest_tolerance_rad: float = DEFAULT_REST_TOLERANCE_RAD,
    cli: Path = ARM_HEALTH_CLI,
) -> HealthReport:
    """Read ``/lowstate`` arm health via ``tools/arm_health.py --json``.

    Runs in a child process so the ROS/CycloneDDS environment already set up by
    ``grasp_session`` is inherited.  Any timeout, crash or unparseable output
    becomes ``available=False, healthy=False`` (fail closed).
    """
    outer_timeout = float(timeout_s) + 5.0
    argv = [
        sys.executable,
        str(cli),
        "--json",
        "--timeout",
        f"{float(timeout_s):g}",
        "--rest-tolerance",
        f"{float(rest_tolerance_rad):g}",
    ]
    try:
        proc = subprocess.run(
            argv,
            cwd=str(WS),
            text=True,
            capture_output=True,
            timeout=outer_timeout,
        )
    except subprocess.TimeoutExpired as exc:
        return health_report_from_payload(
            None,
            returncode=None,
            stderr=_text(exc.stderr),
            rest_tolerance_rad=rest_tolerance_rad,
            error=f"arm_health.py timed out after {outer_timeout:g}s",
        )
    except OSError as exc:
        return health_report_from_payload(
            None,
            returncode=None,
            rest_tolerance_rad=rest_tolerance_rad,
            error=f"could not run {cli}: {exc}",
        )
    stdout = (proc.stdout or "").strip()
    payload: Any = None
    parse_error: Optional[str] = None
    if stdout:
        try:
            payload = json.loads(stdout)
        except json.JSONDecodeError as exc:
            parse_error = f"arm_health.py produced invalid JSON: {exc}"
    else:
        parse_error = "arm_health.py produced no stdout"
    if not isinstance(payload, Mapping):
        message = parse_error or "arm_health.py produced no JSON object"
        if proc.stderr and proc.stderr.strip():
            message = f"{message}: {_tail(proc.stderr, 800)}"
        return health_report_from_payload(
            None,
            returncode=proc.returncode,
            stderr=proc.stderr,
            rest_tolerance_rad=rest_tolerance_rad,
            error=message,
        )
    return health_report_from_payload(
        payload,
        returncode=proc.returncode,
        stderr=proc.stderr,
        rest_tolerance_rad=rest_tolerance_rad,
    )


def run_return(
    *,
    timeout_s: float = DEFAULT_RETURN_TIMEOUT_S,
    script: Path = RETURN_SCRIPT,
    release_hand: bool = False,
) -> CommandResult:
    """Run ``scripts/return_right_arm.sh`` in the same engaged stack.

    ``release_hand=True`` passes ``--release-hand`` so the return script opens
    the right hand before planning; required after a close because a closed
    hand at the grasp pose overlaps the static bottle in the MoveIt scene.
    """
    argv = [str(script)]
    if release_hand:
        argv.append("--release-hand")
    return _run_command_group(argv, timeout_s=timeout_s)


def stop_stack(
    *, timeout_s: float = DEFAULT_STOP_TIMEOUT_S, script: Path = STACK_SCRIPT
) -> CommandResult:
    """Run ``scripts/run_g1_moveit.sh stop`` (only for the unhealthy path)."""
    return _run_command_group([str(script), "stop"], timeout_s=timeout_s)


# ---------------------------------------------------------------------------
# Recovery orchestration
# ---------------------------------------------------------------------------


def _unavailable_health(
    message: str, *, rest_tolerance_rad: float
) -> HealthReport:
    return HealthReport(
        available=False,
        healthy=False,
        right_at_rest=False,
        rest_deviation_rad=None,
        rest_deviation_joint=None,
        rest_deviation_index=None,
        faults=(f"no usable /lowstate health data: {message}",),
        warnings=(),
        observed_at=None,
        error=message,
        rest_tolerance_rad=rest_tolerance_rad,
    )


def _base_outcome(*, dry_run: bool, rest_tolerance_rad: float) -> Dict[str, Any]:
    return {
        "schema_version": 1,
        "tool": "tools/failure_recovery.py",
        "status": None,
        "action": None,
        "planned_action": None,
        "dry_run": bool(dry_run),
        "executed": False,
        "power_off_required": False,
        "exit_code": 1,
        "operator_message": "",
        "reasons": [],
        "warnings": [],
        "rest_tolerance_rad": float(rest_tolerance_rad),
        "right_at_rest": None,
        "rest_deviation_rad": None,
        "rest_deviation_joint": None,
        "rest_deviation_index": None,
        "stack": {
            "running_before": None,
            "running_after": None,
            "raw_before": "",
            "error": None,
            "stop": None,
        },
        "health_before": None,
        "health_after": None,
        "return": None,
        "return_attempts": [],
        "started_at": _iso_now(),
        "finished_at": None,
    }


def _finish(
    outcome: Dict[str, Any],
    *,
    status: str,
    action: str,
    operator_message: str,
    exit_code: int,
    executed: Optional[bool] = None,
    power_off_required: Optional[bool] = None,
    running_after: Optional[bool] = None,
    set_running_after: bool = True,
) -> Dict[str, Any]:
    outcome["status"] = status
    outcome["action"] = action
    if outcome["planned_action"] is None:
        outcome["planned_action"] = action
    if executed is not None:
        outcome["executed"] = bool(executed)
    if power_off_required is not None:
        outcome["power_off_required"] = bool(power_off_required)
    if set_running_after:
        outcome["stack"]["running_after"] = running_after
    outcome["operator_message"] = operator_message
    outcome["exit_code"] = int(exit_code)
    outcome["finished_at"] = _iso_now()
    return outcome


def _apply_health(outcome: Dict[str, Any], key: str, health: HealthReport) -> None:
    outcome[key] = health.to_dict()
    _append_unique(outcome["warnings"], health.warnings)
    outcome["right_at_rest"] = bool(health.right_at_rest) if health.available else False
    outcome["rest_deviation_rad"] = health.rest_deviation_rad
    outcome["rest_deviation_joint"] = health.rest_deviation_joint
    outcome["rest_deviation_index"] = health.rest_deviation_index


def recover(
    *,
    dry_run: bool = False,
    health_timeout_s: float = DEFAULT_HEALTH_TIMEOUT_S,
    return_timeout_s: float = DEFAULT_RETURN_TIMEOUT_S,
    return_attempts: int = DEFAULT_RETURN_ATTEMPTS,
    return_retry_delay_s: float = DEFAULT_RETURN_RETRY_DELAY_S,
    stop_timeout_s: float = DEFAULT_STOP_TIMEOUT_S,
    status_timeout_s: float = DEFAULT_STATUS_TIMEOUT_S,
    rest_tolerance_rad: float = DEFAULT_REST_TOLERANCE_RAD,
    release_hand: bool = False,
    read_stack_status_fn: Optional[Callable[[], StackStatus]] = None,
    read_health_fn: Optional[Callable[[], HealthReport]] = None,
    run_return_fn: Optional[Callable[[], CommandResult]] = None,
    stop_stack_fn: Optional[Callable[[], CommandResult]] = None,
    log: Optional[Callable[[str], None]] = None,
) -> Dict[str, Any]:
    """Run the recovery state machine and return a JSON-serialisable outcome.

    All external effects are injectable for tests (``*_fn``) and default to
    the module-level readers/commands.  ``dry_run=True`` never runs stop or
    return, only the read-only status/health inspection.
    """
    thresholds = validate_thresholds(rest_tolerance_rad=rest_tolerance_rad)
    health_timeout_s = _finite_positive(health_timeout_s, "health_timeout_s")
    return_timeout_s = _finite_positive(return_timeout_s, "return_timeout_s")
    return_attempts = _valid_return_attempts(return_attempts)
    return_retry_delay_s = _finite_nonnegative(
        return_retry_delay_s, "return_retry_delay_s"
    )
    stop_timeout_s = _finite_positive(stop_timeout_s, "stop_timeout_s")
    status_timeout_s = _finite_positive(status_timeout_s, "status_timeout_s")

    def emit(message: str) -> None:
        if log is not None:
            log(message)

    outcome = _base_outcome(
        dry_run=dry_run, rest_tolerance_rad=thresholds.rest_tolerance_rad
    )
    outcome["release_hand"] = bool(release_hand)

    status_reader = read_stack_status_fn or (
        lambda: read_stack_status(timeout_s=status_timeout_s)
    )
    health_reader = read_health_fn or (
        lambda: read_health(
            timeout_s=health_timeout_s,
            rest_tolerance_rad=thresholds.rest_tolerance_rad,
        )
    )
    return_runner = run_return_fn or (
        lambda: run_return(
            timeout_s=return_timeout_s, release_hand=bool(release_hand)
        )
    )
    stop_runner = stop_stack_fn or (
        lambda: stop_stack(timeout_s=stop_timeout_s)
    )

    emit("checking MoveIt/arm stack status (scripts/run_g1_moveit.sh status) ...")
    stack_before = status_reader()
    if stack_before is None:
        stack_before = StackStatus(
            running=None, raw="", error="stack status reader returned nothing"
        )
    outcome["stack"]["running_before"] = stack_before.running
    outcome["stack"]["raw_before"] = _tail(stack_before.raw, 2000)
    outcome["stack"]["error"] = stack_before.error

    if stack_before.running is None:
        reason = stack_before.error or "could not determine stack status"
        message = (
            "STATUS UNKNOWN: could not determine whether the arm stack is running "
            f"({reason}). Do NOT send return or stop commands blindly. Inspect "
            "./scripts/run_g1_moveit.sh status and /lowstate manually "
            "(python3 tools/arm_health.py); if the arm is non-rest, follow hard "
            "rules 12/13."
        )
        outcome["reasons"].append(reason)
        return _finish(
            outcome,
            status="status_unknown",
            action="none",
            operator_message=message,
            exit_code=1,
            executed=False,
            power_off_required=False,
            running_after=None,
            set_running_after=False,
        )

    if stack_before.running is False:
        emit("stack is not running; nothing to recover.")
        return _finish(
            outcome,
            status="nothing_to_do",
            action=ACTION_NOTHING_TO_DO,
            operator_message=(
                "The MoveIt/arm stack is not running. Nothing to recover; no arm "
                "command was sent."
            ),
            exit_code=0,
            executed=False,
            power_off_required=False,
            running_after=False,
        )

    emit(
        "reading /lowstate arm health (python3 tools/arm_health.py --json) ..."
    )
    health_before = health_reader()
    if health_before is None:
        health_before = _unavailable_health(
            "health reader returned nothing",
            rest_tolerance_rad=thresholds.rest_tolerance_rad,
        )
    _apply_health(outcome, "health_before", health_before)

    decision = decide_recovery(True, health_before)
    outcome["planned_action"] = decision.action
    _append_unique(outcome["reasons"], [decision.reason])
    emit(
        f"health: available={health_before.available} healthy={health_before.healthy} "
        f"right_at_rest={health_before.right_at_rest} "
        f"deviation={health_before.rest_deviation_rad}; action={decision.action}"
    )

    # -- unhealthy / lowstate unavailable -> stop stack + POWER OFF ----------
    if decision.action == ACTION_STOP_STACK:
        if dry_run:
            return _finish(
                outcome,
                status="would_stop_stack",
                action=ACTION_STOP_STACK,
                operator_message="[DRY RUN] " + decision.operator_message,
                exit_code=0,
                executed=False,
                power_off_required=True,
                running_after=True,
            )
        emit(
            "arm unhealthy or /lowstate unavailable; running "
            "scripts/run_g1_moveit.sh stop ..."
        )
        stop_result = stop_runner()
        outcome["executed"] = True
        outcome["stack"]["stop"] = stop_result.to_dict()
        if stop_result.ok():
            message = _power_off_operator_message(
                decision.reason, stop_state="stopped"
            )
            return _finish(
                outcome,
                status="stack_stopped",
                action=ACTION_STOP_STACK,
                operator_message=message,
                exit_code=1,
                executed=True,
                power_off_required=True,
                running_after=False,
            )
        failure = _command_failure_detail(stop_result)
        message = _power_off_operator_message(
            f"{decision.reason}; stack stop failed ({failure})",
            stop_state="failed",
        )
        return _finish(
            outcome,
            status="stack_stop_failed",
            action=ACTION_STOP_STACK,
            operator_message=message,
            exit_code=1,
            executed=True,
            power_off_required=True,
            running_after=True,
        )

    # -- healthy + already rest -> nothing to do -----------------------------
    if decision.action == ACTION_ARM_AT_REST:
        emit("right arm is already at handover rest; no return command needed.")
        return _finish(
            outcome,
            status="arm_at_rest",
            action=ACTION_ARM_AT_REST,
            operator_message=decision.operator_message,
            exit_code=0,
            executed=False,
            power_off_required=False,
            running_after=True,
        )

    # -- healthy + non-rest -> controlled same-stack return ------------------
    if decision.action == ACTION_RETURN_ARM:
        if dry_run:
            return _finish(
                outcome,
                status="would_return_arm",
                action=ACTION_RETURN_ARM,
                operator_message=(
                    "[DRY RUN] would run ./scripts/return_right_arm.sh "
                    f"(timeout {return_timeout_s:g} s): {decision.operator_message}"
                ),
                exit_code=0,
                executed=False,
                power_off_required=False,
                running_after=True,
            )
        return_result: Optional[CommandResult] = None
        health_after: Optional[HealthReport] = None
        post: Optional[RecoveryDecision] = None
        for attempt_index in range(1, return_attempts + 1):
            emit(
                "healthy non-rest right arm; running "
                f"./scripts/return_right_arm.sh (attempt {attempt_index}/"
                f"{return_attempts}, timeout {return_timeout_s:g} s) ..."
            )
            return_result = return_runner()
            outcome["executed"] = True
            outcome["return"] = return_result.to_dict()
            if return_result.ok():
                emit(
                    "return_right_arm.sh exited 0; re-reading /lowstate to "
                    "verify ..."
                )
            else:
                emit(
                    "return_right_arm.sh did not succeed "
                    f"({_command_failure_detail(return_result)}); re-reading "
                    "/lowstate ..."
                )

            health_after = health_reader()
            if health_after is None:
                health_after = _unavailable_health(
                    "health reader returned nothing after the return attempt",
                    rest_tolerance_rad=thresholds.rest_tolerance_rad,
                )
            _apply_health(outcome, "health_after", health_after)
            post = decide_after_return(
                health_after, return_result=return_result
            )
            outcome["return_attempts"].append({
                "attempt": attempt_index,
                "return": return_result.to_dict(),
                "health_after": health_after.to_dict(),
                "post_action": post.action,
                "post_reason": post.reason,
            })
            emit(
                f"post-return health: available={health_after.available} "
                f"healthy={health_after.healthy} "
                f"right_at_rest={health_after.right_at_rest} "
                f"deviation={health_after.rest_deviation_rad}; "
                f"action={post.action}"
            )
            if post.action != ACTION_LEFT_ENGAGED:
                _append_unique(outcome["reasons"], [post.reason])
                break
            can_retry = (
                attempt_index < return_attempts
                and not return_result.timed_out
                and health_after.available
                and health_after.healthy
            )
            if can_retry:
                emit(
                    f"return attempt {attempt_index}/{return_attempts} left a "
                    "healthy non-rest right arm; retrying in the same engaged "
                    f"stack after {return_retry_delay_s:g} s ..."
                )
                if return_retry_delay_s > 0.0:
                    time.sleep(return_retry_delay_s)
                continue
            if attempt_index < return_attempts and return_result.timed_out:
                _append_unique(
                    outcome["warnings"],
                    [
                        "return attempt timed out; not auto-retrying to "
                        "preserve the recovery time budget; retry "
                        "./scripts/return_right_arm.sh manually in the same "
                        "stack"
                    ],
                )
            _append_unique(outcome["reasons"], [post.reason])
            break

        if post is None or health_after is None or return_result is None:
            raise RuntimeError("return loop produced no attempt result")
        attempts_used = len(outcome["return_attempts"])
        if attempts_used > 1 and post.action == ACTION_ARM_AT_REST:
            _append_unique(
                outcome["warnings"],
                [
                    f"return succeeded on attempt {attempts_used}; "
                    f"{attempts_used - 1} earlier attempt(s) failed"
                ],
            )

        if post.action == ACTION_STOP_STACK:
            emit(
                "post-return arm health unsafe or unavailable; running "
                "scripts/run_g1_moveit.sh stop ..."
            )
            stop_result = stop_runner()
            outcome["stack"]["stop"] = stop_result.to_dict()
            if stop_result.ok():
                message = _power_off_operator_message(
                    post.reason, stop_state="stopped"
                )
                return _finish(
                    outcome,
                    status="stack_stopped",
                    action=ACTION_RETURN_ARM,
                    operator_message=message,
                    exit_code=1,
                    executed=True,
                    power_off_required=True,
                    running_after=False,
                )
            failure = _command_failure_detail(stop_result)
            message = _power_off_operator_message(
                f"{post.reason}; stack stop failed ({failure})",
                stop_state="failed",
            )
            return _finish(
                outcome,
                status="stack_stop_failed",
                action=ACTION_RETURN_ARM,
                operator_message=message,
                exit_code=1,
                executed=True,
                power_off_required=True,
                running_after=True,
            )

        if post.action == ACTION_ARM_AT_REST:
            if not return_result.ok():
                _append_unique(
                    outcome["warnings"],
                    [f"return command did not succeed: {_return_detail(return_result)}"],
                )
            return _finish(
                outcome,
                status="arm_at_rest",
                action=ACTION_RETURN_ARM,
                operator_message=post.operator_message,
                exit_code=0,
                executed=True,
                power_off_required=False,
                running_after=True,
            )

        if post.action == ACTION_LEFT_ENGAGED:
            message = post.operator_message
            if attempts_used > 1:
                prefix = (
                    f"RETURN FAILED after {attempts_used} attempt(s); the arm "
                    "remains non-rest. "
                )
                message = prefix + message
                _append_unique(
                    outcome["warnings"],
                    [f"return failed after {attempts_used} attempt(s)"],
                )
            return _finish(
                outcome,
                status="left_engaged",
                action=ACTION_RETURN_ARM,
                operator_message=message,
                exit_code=1,
                executed=True,
                power_off_required=False,
                running_after=True,
            )

        raise RuntimeError(f"unexpected post-return decision: {post.action!r}")

    raise RuntimeError(f"unexpected recovery decision: {decision.action!r}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="print the outcome as one JSON object on stdout (operator messages on stderr)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="inspect only; never run stop or return commands",
    )
    parser.add_argument(
        "--health-timeout",
        type=float,
        default=DEFAULT_HEALTH_TIMEOUT_S,
        help=f"seconds to wait for /lowstate via arm_health.py (default {DEFAULT_HEALTH_TIMEOUT_S:g})",
    )
    parser.add_argument(
        "--return-timeout",
        type=float,
        default=DEFAULT_RETURN_TIMEOUT_S,
        help=f"seconds allowed for return_right_arm.sh (default {DEFAULT_RETURN_TIMEOUT_S:g})",
    )
    parser.add_argument(
        "--return-attempts",
        type=int,
        default=DEFAULT_RETURN_ATTEMPTS,
        help=f"maximum same-stack return attempts when the arm stays healthy "
             f"and non-rest (default {DEFAULT_RETURN_ATTEMPTS}; 1..{MAX_RETURN_ATTEMPTS}; "
             "a timed-out attempt is not auto-retried)",
    )
    parser.add_argument(
        "--return-retry-delay",
        type=float,
        default=DEFAULT_RETURN_RETRY_DELAY_S,
        help=f"seconds between same-stack return attempts (default "
             f"{DEFAULT_RETURN_RETRY_DELAY_S:g})",
    )
    parser.add_argument(
        "--release-hand",
        action="store_true",
        help="open the right hand via /g1_hand/right/grip before planning the "
             "retrace return (releases any held object at the grasp pose). "
             "Required after a close because a closed hand at the grasp pose "
             "overlaps the static bottle in MoveIt; used by execute "
             "--return-after-close.",
    )
    parser.add_argument(
        "--stop-timeout",
        type=float,
        default=DEFAULT_STOP_TIMEOUT_S,
        help=f"seconds allowed for run_g1_moveit.sh stop (default {DEFAULT_STOP_TIMEOUT_S:g})",
    )
    parser.add_argument(
        "--status-timeout",
        type=float,
        default=DEFAULT_STATUS_TIMEOUT_S,
        help=f"seconds allowed for run_g1_moveit.sh status (default {DEFAULT_STATUS_TIMEOUT_S:g})",
    )
    parser.add_argument(
        "--rest-tolerance",
        type=float,
        default=DEFAULT_REST_TOLERANCE_RAD,
        help=(
            "right-arm handover-rest tolerance in rad "
            f"(default {DEFAULT_REST_TOLERANCE_RAD:g}; <= 0.10)"
        ),
    )
    return parser


def format_outcome_text(outcome: Mapping[str, Any]) -> str:
    """Human-readable summary of a recovery outcome (operator message last)."""
    lines = ["================ G1 FAILURE RECOVERY ================"]
    lines.append(f"status: {outcome.get('status')}")
    lines.append(
        f"action: {outcome.get('action')} (planned: {outcome.get('planned_action')})"
        f"  dry_run={outcome.get('dry_run')}  executed={outcome.get('executed')}"
    )
    lines.append(
        f"power_off_required: {outcome.get('power_off_required')}  "
        f"exit_code={outcome.get('exit_code')}"
    )
    stack = outcome.get("stack") or {}
    lines.append(
        f"stack: running_before={stack.get('running_before')} "
        f"running_after={stack.get('running_after')}"
    )
    if stack.get("error"):
        lines.append(f"stack error: {stack['error']}")
    stop = stack.get("stop")
    if isinstance(stop, Mapping):
        lines.append(
            f"stack stop: ok={stop.get('ok')} returncode={stop.get('returncode')} "
            f"timed_out={stop.get('timed_out')}"
        )
    for label in ("health_before", "health_after"):
        health = outcome.get(label)
        if not isinstance(health, Mapping):
            continue
        lines.append(
            f"{label}: available={health.get('available')} "
            f"healthy={health.get('healthy')} "
            f"right_at_rest={health.get('right_at_rest')} "
            f"deviation={health.get('rest_deviation_rad')} rad "
            f"(joint={health.get('rest_deviation_joint')})"
        )
        if health.get("faults"):
            lines.append("  faults: " + "; ".join(str(f) for f in health["faults"]))
        if health.get("warnings"):
            lines.append(
                "  warnings: " + "; ".join(str(w) for w in health["warnings"])
            )
    return_info = outcome.get("return")
    if isinstance(return_info, Mapping):
        lines.append(
            f"return command: ok={return_info.get('ok')} "
            f"returncode={return_info.get('returncode')} "
            f"timed_out={return_info.get('timed_out')} "
            f"duration={return_info.get('duration_s')}s"
        )
    attempts = outcome.get("return_attempts") or []
    if isinstance(attempts, Sequence) and attempts:
        lines.append(f"return attempts: {len(attempts)}")
        for item in attempts:
            if not isinstance(item, Mapping):
                continue
            result = item.get("return") if isinstance(item.get("return"), Mapping) else {}
            health = (
                item.get("health_after")
                if isinstance(item.get("health_after"), Mapping)
                else {}
            )
            lines.append(
                f"  attempt {item.get('attempt')}: ok={result.get('ok')} "
                f"returncode={result.get('returncode')} "
                f"timed_out={result.get('timed_out')} "
                f"right_at_rest={health.get('right_at_rest')} "
                f"deviation={health.get('rest_deviation_rad')} rad "
                f"-> {item.get('post_action')}"
            )
    if outcome.get("reasons"):
        lines.append("reasons:")
        for reason in outcome["reasons"]:
            lines.append(f"  - {reason}")
    if outcome.get("warnings"):
        lines.append("warnings:")
        for warning in outcome["warnings"]:
            lines.append(f"  - {warning}")
    lines.append("")
    lines.append("OPERATOR MESSAGE:")
    lines.append(str(outcome.get("operator_message") or ""))
    lines.append("=======================================================")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        thresholds = validate_thresholds(rest_tolerance_rad=args.rest_tolerance)
        health_timeout = _finite_positive(args.health_timeout, "--health-timeout")
        return_timeout = _finite_positive(args.return_timeout, "--return-timeout")
        return_attempts = _valid_return_attempts(args.return_attempts)
        return_retry_delay = _finite_nonnegative(
            args.return_retry_delay, "--return-retry-delay"
        )
        stop_timeout = _finite_positive(args.stop_timeout, "--stop-timeout")
        status_timeout = _finite_positive(args.status_timeout, "--status-timeout")
    except (ArmHealthError, ArmHealthConfigError) as exc:
        print(f"failure_recovery: ERROR: {exc}", file=sys.stderr)
        return 2

    def emit(message: str) -> None:
        stream = sys.stderr if args.json else sys.stdout
        print(message, file=stream, flush=True)

    try:
        outcome = recover(
            dry_run=args.dry_run,
            health_timeout_s=health_timeout,
            return_timeout_s=return_timeout,
            return_attempts=return_attempts,
            return_retry_delay_s=return_retry_delay,
            stop_timeout_s=stop_timeout,
            status_timeout_s=status_timeout,
            rest_tolerance_rad=thresholds.rest_tolerance_rad,
            release_hand=bool(args.release_hand),
            log=emit,
        )
    except Exception as exc:  # noqa: BLE001 - operator safety net
        message = (
            f"FAILURE RECOVERY CRASHED: {exc}. Inspect ./scripts/run_g1_moveit.sh "
            "status and /lowstate manually (python3 tools/arm_health.py); do not "
            "send arm commands blindly, and follow hard rules 12/13."
        )
        if args.json:
            print(
                json.dumps(
                    {
                        "schema_version": 1,
                        "tool": "tools/failure_recovery.py",
                        "status": "error",
                        "action": "none",
                        "dry_run": bool(args.dry_run),
                        "executed": False,
                        "power_off_required": False,
                        "exit_code": 2,
                        "operator_message": message,
                        "error": str(exc),
                    },
                    sort_keys=True,
                    allow_nan=False,
                )
            )
            print(f"OPERATOR: {message}", file=sys.stderr)
        else:
            print(f"ERROR: {message}", file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps(outcome, sort_keys=True, allow_nan=False))
        print(
            f"OPERATOR: {outcome.get('operator_message', '')}",
            file=sys.stderr,
            flush=True,
        )
    else:
        print(format_outcome_text(outcome))
    return int(outcome.get("exit_code", 1))


if __name__ == "__main__":
    raise SystemExit(main())
