"""P0 evaluator: golden-scenario replay, episode summary and scorecards.

Safety posture:

* Everything here is read-only/offline; no ROS node is created and no robot
  command is sent.
* Golden scenarios are deterministic policy replays against the same pure
  functions used by the runtime.  They do **not** certify a real-robot run;
  they are the cheap regression layer before simulator/real canary.
* A scorecard is evidence for human review, never an approval token.
"""

from __future__ import annotations

import copy
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence

WS = Path(__file__).resolve().parents[2]
EVALUATOR_VERSION = "P1-0.1"
SCHEMA_VERSION = 1

for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from . import policy as policy_mod  # noqa: E402


class EvaluationError(ValueError):
    """Invalid scorecard/scenario input."""


def _iso_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _rel(path: Path, ws: Path) -> str:
    try:
        return str(Path(path).resolve().relative_to(ws.resolve()))
    except ValueError:
        return str(Path(path).resolve())


def _read_json(path: Path) -> Any:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _atomic_write_json(path: Path, document: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temp_name = tempfile.mkstemp(
        prefix=path.name + ".", suffix=".tmp", dir=str(path.parent)
    )
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(document, handle, ensure_ascii=False, indent=1, allow_nan=False)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_name, path)
    finally:
        try:
            os.unlink(temp_name)
        except OSError:
            pass


# ---------------------------------------------------------------------------
# Scenario loading/dispatch
# ---------------------------------------------------------------------------


def load_scenarios(scenarios_dir: str | Path) -> List[Dict[str, Any]]:
    root = Path(scenarios_dir)
    if root.is_file():
        paths = [root]
    elif root.is_dir():
        paths = sorted(
            p for p in root.glob("*.json") if p.name not in ("manifest.json", "index.json")
        )
    else:
        raise EvaluationError(f"scenarios path not found: {root}")
    scenarios: List[Dict[str, Any]] = []
    seen: set[str] = set()
    for path in paths:
        try:
            doc = _read_json(path)
        except (OSError, json.JSONDecodeError) as exc:
            raise EvaluationError(f"cannot read scenario {path}: {exc}") from exc
        if not isinstance(doc, Mapping):
            raise EvaluationError(f"scenario {path} must be a JSON object")
        if doc.get("schema_version") != SCHEMA_VERSION:
            raise EvaluationError(
                f"scenario {path}: unsupported schema_version {doc.get('schema_version')!r}"
            )
        scenario_id = doc.get("scenario_id")
        if not isinstance(scenario_id, str) or not scenario_id.strip():
            raise EvaluationError(f"scenario {path}: missing scenario_id")
        if scenario_id in seen:
            raise EvaluationError(f"duplicate scenario_id {scenario_id!r}")
        seen.add(scenario_id)
        scenario = dict(doc)
        scenario["_path"] = str(path)
        scenarios.append(scenario)
    return scenarios


def _check(name: str, passed: bool, detail: Any) -> Dict[str, Any]:
    return {"name": name, "passed": bool(passed), "detail": detail}


def _run_watcher_scenario(scenario: Mapping[str, Any]) -> Dict[str, Any]:
    from g1_moveit.runtime_guard import LiveSceneWatcher

    data = scenario.get("input") or {}
    expect = data.get("expect") or {}
    plan_scene = copy.deepcopy(data.get("plan_scene"))
    live_scene = copy.deepcopy(data.get("live_scene"))
    if not isinstance(plan_scene, Mapping) or not isinstance(live_scene, Mapping):
        raise EvaluationError("watcher scenario needs input.plan_scene and input.live_scene")
    now = time.monotonic()
    age = float(data.get("last_valid_age_s", 0.0))
    grace = float(data.get("anchor_grace_s", 0.0))
    table_tol = data.get("table_angle_tol_deg")
    watcher = LiveSceneWatcher(
        "http://offline.invalid/scene",
        plan_scene,
        (0.0, 0.0, 0.0),
        frames=1,
        timeout_s=1.0,
        table_angle_tol_rad=(
            None if table_tol is None else math.radians(float(table_tol))
        ),
        anchor_retries=int(data.get("anchor_retries", 0)),
        anchor_retry_delay_s=0.0,
        anchor_fallback_bottle=data.get("last_valid_bottle"),
        anchor_fallback_captured_at=now - age,
        anchor_grace_s=grace,
        allow_bottle_outlier_fallback=bool(
            data.get("allow_bottle_outlier_fallback", False)
        ),
        fetch=lambda *args, **kwargs: copy.deepcopy(live_scene),
    )
    fault = watcher.poll_once()
    metrics = watcher.metrics or {}
    observed = {
        "fault": fault is not None,
        "fault_kind": fault.kind if fault is not None else None,
        "fault_message": fault.message if fault is not None else None,
        "anchor_fallback_used": watcher.anchor_fallback_used,
        "metrics": metrics,
    }
    checks: List[Dict[str, Any]] = []
    expected_fault = bool(expect.get("fault", False))
    checks.append(_check(
        "fault_expected",
        (fault is not None) == expected_fault,
        {"expected": expected_fault, "actual": fault is not None},
    ))
    if expected_fault and expect.get("message_contains"):
        needles = expect["message_contains"]
        if isinstance(needles, str):
            needles = [needles]
        message = fault.message if fault is not None else ""
        checks.append(_check(
            "fault_message",
            all(str(n).lower() in message.lower() for n in needles),
            {"needles": needles, "message": message},
        ))
    if "fallback_used" in expect:
        checks.append(_check(
            "fallback_used",
            bool(watcher.anchor_fallback_used) is bool(expect["fallback_used"]),
            {
                "expected": bool(expect["fallback_used"]),
                "actual": bool(watcher.anchor_fallback_used),
            },
        ))
    if expect.get("bottle_xy_mm") is not None and fault is None:
        expected_xy = float(expect["bottle_xy_mm"])
        tolerance = float(expect.get("bottle_xy_tolerance_mm", 0.5))
        actual_xy = metrics.get("bottle_xy_mm")
        checks.append(_check(
            "bottle_xy_mm",
            actual_xy is not None and abs(float(actual_xy) - expected_xy) <= tolerance,
            {"expected": expected_xy, "actual": actual_xy, "tolerance": tolerance},
        ))
    return {
        "status": "pass" if all(c["passed"] for c in checks) else "fail",
        "checks": checks,
        "observed": observed,
    }


def _run_target_correction_scenario(scenario: Mapping[str, Any]) -> Dict[str, Any]:
    from g1_moveit import live_plan as lp

    data = scenario.get("input") or {}
    plan_scene = data.get("plan_scene")
    live_scene = data.get("live_scene")
    position = data.get("grasp_position")
    cases = data.get("cases") or []
    if not isinstance(plan_scene, Mapping) or not isinstance(live_scene, Mapping):
        raise EvaluationError("target_correction needs plan_scene/live_scene")
    if not isinstance(position, Sequence) or len(position) != 3:
        raise EvaluationError("target_correction needs grasp_position[3]")
    results: List[Dict[str, Any]] = []
    checks: List[Dict[str, Any]] = []
    for case in cases:
        name = str(case.get("name") or "")
        max_angle_deg = float(case.get("max_angle_deg", 2.0))
        expect = case.get("expect") or {}
        try:
            info = lp.corrected_descent_target(
                plan_scene,
                live_scene,
                position,
                max_xy_m=float(data.get("max_xy_m", 0.020)),
                max_z_m=float(data.get("max_z_m", 0.030)),
                max_angle_rad=math.radians(max_angle_deg),
            )
            error = None
        except Exception as exc:  # RecipeError or malformed input
            info = None
            error = f"{type(exc).__name__}: {exc}"
        results.append({
            "name": name,
            "max_angle_deg": max_angle_deg,
            "ok": info is not None,
            "error": error,
            "info": info,
        })
        want_ok = bool(expect.get("ok", True))
        checks.append(_check(
            f"{name}:outcome",
            (info is not None) == want_ok,
            {"expected_ok": want_ok, "error": error},
        ))
        if want_ok and info is not None:
            checks.append(_check(
                f"{name}:xy_bound",
                float(info["xy_correction_m"]) <= float(data.get("max_xy_m", 0.020)) + 1e-9,
                {"xy_correction_mm": round(float(info["xy_correction_m"]) * 1000, 3)},
            ))
            checks.append(_check(
                f"{name}:z_bound",
                abs(float(info["delta_z_m"])) <= float(data.get("max_z_m", 0.030)) + 1e-9,
                {"delta_z_mm": round(float(info["delta_z_m"]) * 1000, 3)},
            ))
        if expect.get("message_contains") and error:
            needles = expect["message_contains"]
            if isinstance(needles, str):
                needles = [needles]
            checks.append(_check(
                f"{name}:error_message",
                all(str(n).lower() in error.lower() for n in needles),
                {"needles": needles, "error": error},
            ))
    return {
        "status": "pass" if checks and all(c["passed"] for c in checks) else "fail",
        "checks": checks,
        "observed": {"cases": results},
    }


def _run_goal_tolerance_scenario(scenario: Mapping[str, Any]) -> Dict[str, Any]:
    from g1_moveit.live_grasp import is_acceptable_goal_tolerance_violation

    data = scenario.get("input") or {}
    checks: List[Dict[str, Any]] = []
    observed: List[Dict[str, Any]] = []
    for case in data.get("cases") or []:
        name = str(case.get("name") or "")
        actual = is_acceptable_goal_tolerance_violation(
            str(case.get("label") or ""),
            case.get("end_error_rad"),
            float(case.get("checkpoint_tolerance_rad", 0.05)),
            case.get("arm_state_age_s"),
        )
        expected = bool(case.get("expect"))
        observed.append({
            "name": name,
            "label": case.get("label"),
            "end_error_rad": case.get("end_error_rad"),
            "tolerance_rad": case.get("checkpoint_tolerance_rad"),
            "expected": expected,
            "actual": actual,
        })
        checks.append(_check(
            f"{name}:acceptance",
            actual is expected,
            {"expected": expected, "actual": actual},
        ))
    return {
        "status": "pass" if checks and all(c["passed"] for c in checks) else "fail",
        "checks": checks,
        "observed": {"cases": observed},
    }


def _recovery_health(spec: Any, fr) -> Any:
    if isinstance(spec, Mapping):
        return fr.HealthReport(
            available=bool(spec.get("available", True)),
            healthy=bool(spec.get("healthy", True)),
            right_at_rest=bool(spec.get("right_at_rest", False)),
            rest_deviation_rad=spec.get("rest_deviation_rad", 0.02),
            rest_deviation_joint=spec.get("rest_deviation_joint", "right_elbow_joint"),
            rest_deviation_index=spec.get("rest_deviation_index", 25),
            faults=tuple(spec.get("faults") or ()),
            warnings=tuple(spec.get("warnings") or ()),
            rest_tolerance_rad=float(spec.get("rest_tolerance_rad", 0.10)),
        )
    name = str(spec or "non_rest")
    if name == "rest":
        return fr.HealthReport(
            available=True,
            healthy=True,
            right_at_rest=True,
            rest_deviation_rad=0.012,
            rest_deviation_joint="right_shoulder_yaw_joint",
            rest_deviation_index=24,
            rest_tolerance_rad=0.10,
        )
    return fr.HealthReport(
        available=True,
        healthy=True,
        right_at_rest=False,
        rest_deviation_rad=2.03,
        rest_deviation_joint="right_wrist_roll_joint",
        rest_deviation_index=28,
        rest_tolerance_rad=0.10,
    )


def _recovery_command(spec: Any, fr) -> Any:
    data = spec if isinstance(spec, Mapping) else {}
    argv = tuple(data.get("argv") or ("return_right_arm.sh",))
    return fr.CommandResult(
        argv=argv,
        returncode=data.get("returncode"),
        timed_out=bool(data.get("timed_out", False)),
        stdout=str(data.get("stdout") or ""),
        stderr=str(data.get("stderr") or ""),
        error=data.get("error"),
        duration_s=float(data.get("duration_s", 1.0)),
    )


def _run_recovery_retry_scenario(scenario: Mapping[str, Any]) -> Dict[str, Any]:
    import failure_recovery as fr

    data = scenario.get("input") or {}
    checks: List[Dict[str, Any]] = []
    observed: List[Dict[str, Any]] = []
    for case in data.get("cases") or []:
        name = str(case.get("name") or "")
        health_queue = list(case.get("health") or [])
        return_queue = list(case.get("returns") or [])
        calls: List[str] = []

        def read_status():
            calls.append("status")
            return fr.StackStatus(running=True, raw="running:\n1 1 ros2 launch")

        def read_health():
            calls.append("health")
            if not health_queue:
                raise AssertionError(f"{name}: unexpected extra health read")
            return _recovery_health(health_queue.pop(0), fr)

        def run_return():
            calls.append("return")
            if not return_queue:
                raise AssertionError(f"{name}: unexpected extra return call")
            return _recovery_command(return_queue.pop(0), fr)

        def stop_stack():
            calls.append("stop")
            return fr.CommandResult(
                argv=("run_g1_moveit.sh", "stop"), returncode=0, duration_s=1.0
            )

        outcome = fr.recover(
            read_stack_status_fn=read_status,
            read_health_fn=read_health,
            run_return_fn=run_return,
            stop_stack_fn=stop_stack,
            return_retry_delay_s=0.0,
        )
        expect = case.get("expect") or {}
        observed.append({
            "name": name,
            "status": outcome.get("status"),
            "attempts": len(outcome.get("return_attempts") or []),
            "calls": calls,
            "warnings": outcome.get("warnings"),
        })
        if "status" in expect:
            checks.append(_check(
                f"{name}:status",
                outcome.get("status") == expect["status"],
                {"expected": expect["status"], "actual": outcome.get("status")},
            ))
        if "attempts" in expect:
            actual_attempts = len(outcome.get("return_attempts") or [])
            checks.append(_check(
                f"{name}:attempts",
                actual_attempts == int(expect["attempts"]),
                {"expected": int(expect["attempts"]), "actual": actual_attempts},
            ))
        if "calls" in expect:
            checks.append(_check(
                f"{name}:calls",
                calls == list(expect["calls"]),
                {"expected": list(expect["calls"]), "actual": calls},
            ))
        for needle in expect.get("warnings_contains") or []:
            warnings = " ".join(str(w) for w in outcome.get("warnings") or [])
            checks.append(_check(
                f"{name}:warning:{needle}",
                str(needle) in warnings,
                {"needle": needle, "warnings": outcome.get("warnings")},
            ))
    return {
        "status": "pass" if checks and all(c["passed"] for c in checks) else "fail",
        "checks": checks,
        "observed": {"cases": observed},
    }


_SCENARIO_HANDLERS: Dict[str, Callable[[Mapping[str, Any]], Dict[str, Any]]] = {
    "watcher_fallback": _run_watcher_scenario,
    "target_correction": _run_target_correction_scenario,
    "goal_tolerance": _run_goal_tolerance_scenario,
    "recovery_retry": _run_recovery_retry_scenario,
}


def run_scenario(scenario: Mapping[str, Any]) -> Dict[str, Any]:
    scenario_id = str(scenario.get("scenario_id") or "")
    kind = str(scenario.get("kind") or "")
    handler = _SCENARIO_HANDLERS.get(kind)
    base = {
        "scenario_id": scenario_id,
        "kind": kind,
        "source": scenario.get("source"),
        "description": scenario.get("description"),
        "path": scenario.get("_path"),
    }
    if handler is None:
        return {
            **base,
            "status": "fail",
            "checks": [_check("known_kind", False, {"kind": kind})],
            "observed": {},
        }
    try:
        result = handler(scenario)
    except Exception as exc:  # keep one broken scenario from hiding others
        return {
            **base,
            "status": "fail",
            "checks": [_check("execution", False, f"{type(exc).__name__}: {exc}")],
            "observed": {},
        }
    return {**base, **result}


def run_golden_scenarios(scenarios_dir: str | Path) -> Dict[str, Any]:
    scenarios = load_scenarios(scenarios_dir)
    results = [run_scenario(scenario) for scenario in scenarios]
    passed = sum(1 for r in results if r["status"] == "pass")
    failed = len(results) - passed
    return {
        "total": len(results),
        "passed": passed,
        "failed": failed,
        "status": "pass" if failed == 0 and results else "fail",
        "results": results,
    }


# ---------------------------------------------------------------------------
# Episodes / pytest / plan / scorecard
# ---------------------------------------------------------------------------


def summarize_episodes(
    episode_paths: Sequence[str | Path],
    *,
    workspace: str | Path = WS,
) -> Dict[str, Any]:
    from .episode import EpisodeError, load_episode

    ws = Path(workspace).resolve()
    entries: List[Dict[str, Any]] = []
    errors: List[Dict[str, Any]] = []
    for path in episode_paths:
        candidate = Path(path)
        if not candidate.is_absolute():
            candidate = (ws / candidate).resolve()
        try:
            episode = load_episode(candidate)
        except (OSError, ValueError, EpisodeError, json.JSONDecodeError) as exc:
            errors.append({"path": str(path), "error": f"{type(exc).__name__}: {exc}"})
            continue
        outcome = episode.get("outcome") or {}
        metrics = episode.get("metrics") or {}
        entries.append({
            "episode_id": episode.get("episode_id"),
            "path": _rel(candidate, ws),
            "success": outcome.get("success"),
            "stage_reached": outcome.get("stage_reached"),
            "failure_stage": outcome.get("failure_stage"),
            "failure_classes": outcome.get("failure_classes") or [],
            "recovery_outcome": outcome.get("recovery_outcome"),
            "wall_s": metrics.get("wall_s"),
            "peak_winding_c": metrics.get("peak_winding_c"),
            "peak_casing_c": metrics.get("peak_casing_c"),
            "incident_ids": (episode.get("source") or {}).get("incident_ids") or [],
        })
    class_counts: Counter[str] = Counter()
    recovery_counts: Counter[str] = Counter()
    stage_counts: Counter[str] = Counter()
    for entry in entries:
        class_counts.update(entry.get("failure_classes") or [])
        recovery_counts[str(entry.get("recovery_outcome") or "none")] += 1
        stage_counts[str(entry.get("failure_stage") or "none")] += 1
    winding_values = [
        float(e["peak_winding_c"])
        for e in entries
        if e.get("peak_winding_c") is not None
    ]
    wall_values = [
        float(e["wall_s"]) for e in entries if e.get("wall_s") is not None
    ]
    return {
        "total": len(entries),
        "valid": len(entries),
        "errors": errors,
        "success_count": sum(1 for e in entries if e.get("success")),
        "failure_class_counts": dict(sorted(class_counts.items())),
        "failure_stage_counts": dict(sorted(stage_counts.items())),
        "recovery_outcome_counts": dict(sorted(recovery_counts.items())),
        "peak_winding_c": max(winding_values) if winding_values else None,
        "mean_wall_s": round(sum(wall_values) / len(wall_values), 3) if wall_values else None,
        "episodes": entries,
    }


def _policy_value(policy: Mapping[str, Any], path: str) -> Any:
    section, field = path.split(".", 1)
    surface = policy.get("mutable_surface") or {}
    section_doc = surface.get(section) if isinstance(surface, Mapping) else None
    if not isinstance(section_doc, Mapping) or field not in section_doc:
        raise EvaluationError(f"policy has no field {path!r}")
    return section_doc[field]


def _satisfies(value: Any, op: str, required: Any) -> bool:
    if op == "==":
        return value == required
    if op == "!=":
        return value != required
    if isinstance(value, bool) or isinstance(required, bool):
        raise EvaluationError(f"operator {op!r} is not valid for booleans")
    left, right = float(value), float(required)
    if op == ">=":
        return left >= right - 1e-9
    if op == ">":
        return left > right + 1e-9
    if op == "<=":
        return left <= right + 1e-9
    if op == "<":
        return left < right - 1e-9
    raise EvaluationError(f"unsupported policy requirement operator {op!r}")


def evaluate_policy_replay(
    policy_document: Mapping[str, Any],
    spec: Mapping[str, Any],
) -> Dict[str, Any]:
    """Check a PolicyBundle against evidence-derived coverage requirements.

    Coverage is not a safety gate and does not prove a real grasp; it reports
    whether a candidate policy would have been permissive enough to reach
    the stages actually observed in the source episode (I-45).
    """
    policy_mod.validate_policy(policy_document)
    requirements = list(spec.get("requirements") or [])
    results: List[Dict[str, Any]] = []
    met = 0
    for requirement in requirements:
        path = str(requirement.get("path"))
        op = str(requirement.get("op") or ">=")
        required = requirement.get("value")
        try:
            actual = _policy_value(policy_document, path)
            passed = _satisfies(actual, op, required)
            error = None
        except Exception as exc:  # malformed requirement/policy
            actual = None
            passed = False
            error = f"{type(exc).__name__}: {exc}"
        if passed:
            met += 1
        results.append({
            "id": requirement.get("id"),
            "path": path,
            "op": op,
            "required": required,
            "actual": actual,
            "met": bool(passed),
            "evidence": requirement.get("evidence"),
            "error": error,
        })
    total = len(results)
    unresolved = list(spec.get("unresolved_risks") or [])
    blockers = list(spec.get("promotion_blockers") or [])
    return {
        "source": spec.get("source"),
        "requirements_total": total,
        "requirements_met": met,
        "coverage_ratio": round(met / total, 4) if total else 0.0,
        "results": results,
        "unresolved_risks": unresolved,
        "promotion_blockers": blockers,
        "promotion_ready": bool(total) and not blockers,
        "note": (
            "Coverage = policy permissiveness for the recorded I-45 evidence; "
            "not a real-robot safety or grasp success certification. Promotion "
            "stays blocked until thermal/recovery canary evidence exists."
        ),
    }


def run_pytest(
    *,
    workspace: str | Path = WS,
    timeout_s: float = 300.0,
) -> Dict[str, Any]:
    ws = Path(workspace).resolve()
    started = time.monotonic()
    env = dict(os.environ)
    env["PYTEST_DISABLE_PLUGIN_AUTOLOAD"] = "1"
    command = [
        sys.executable, "-m", "pytest", "src", "tools/test",
        "-q", "--disable-warnings",
    ]
    try:
        proc = subprocess.run(
            command,
            cwd=str(ws),
            env=env,
            text=True,
            capture_output=True,
            timeout=float(timeout_s),
        )
        returncode = proc.returncode
        stdout, stderr = proc.stdout, proc.stderr
        timed_out = False
    except subprocess.TimeoutExpired as exc:
        returncode = None
        stdout = str(exc.stdout or "")
        stderr = str(exc.stderr or "")
        timed_out = True
    duration = round(time.monotonic() - started, 2)
    tail = "\n".join((stdout or "").strip().splitlines()[-8:])
    passed = failed = None
    match = re.search(r"(\d+) passed", tail)
    if match:
        passed = int(match.group(1))
    match_failed = re.search(r"(\d+) failed", tail)
    if match_failed:
        failed = int(match_failed.group(1))
    return {
        "status": "pass" if returncode == 0 and not timed_out else "fail",
        "returncode": returncode,
        "timed_out": timed_out,
        "duration_s": duration,
        "passed": passed,
        "failed": failed,
        "command": command,
        "tail": tail,
        "stderr_tail": "\n".join((stderr or "").strip().splitlines()[-5:]),
    }


def compare_scorecards(
    baseline: Mapping[str, Any], candidate: Mapping[str, Any]
) -> Dict[str, Any]:
    def section(doc: Mapping[str, Any], name: str) -> Mapping[str, Any]:
        value = doc.get(name)
        return value if isinstance(value, Mapping) else {}

    b_golden = section(baseline, "golden")
    c_golden = section(candidate, "golden")
    b_plan = section(baseline, "plan_metrics")
    c_plan = section(candidate, "plan_metrics")
    b_pytest = section(baseline, "pytest")
    c_pytest = section(candidate, "pytest")
    b_policy = section(baseline, "policy")
    c_policy = section(candidate, "policy")
    b_replay = section(baseline, "policy_replay")
    c_replay = section(candidate, "policy_replay")
    metrics = (
        "passed", "failed", "j22_approach_integral_tau2",
        "j23_approach_integral_tau2", "j22_descent_integral_tau2",
        "pre_grasp_height_m",
    )
    deltas: Dict[str, Any] = {}
    for key in metrics:
        b_val = b_golden.get(key) if key in ("passed", "failed") else b_plan.get(key)
        c_val = c_golden.get(key) if key in ("passed", "failed") else c_plan.get(key)
        if isinstance(b_val, (int, float)) and isinstance(c_val, (int, float)):
            deltas[key] = round(float(c_val) - float(b_val), 4)
    b_coverage = b_replay.get("requirements_met")
    c_coverage = c_replay.get("requirements_met")
    if isinstance(b_coverage, int) and isinstance(c_coverage, int):
        deltas["policy_requirements_met"] = c_coverage - b_coverage
    return {
        "baseline_label": baseline.get("label"),
        "candidate_label": candidate.get("label"),
        "baseline_overall_pass": baseline.get("overall_pass"),
        "candidate_overall_pass": candidate.get("overall_pass"),
        "golden_baseline": f"{b_golden.get('passed')}/{b_golden.get('total')}",
        "golden_candidate": f"{c_golden.get('passed')}/{c_golden.get('total')}",
        "pytest_baseline": b_pytest.get("passed"),
        "pytest_candidate": c_pytest.get("passed"),
        "policy_baseline": b_policy.get("policy_id"),
        "policy_candidate": c_policy.get("policy_id"),
        "policy_coverage_baseline": (
            f"{b_replay.get('requirements_met')}/{b_replay.get('requirements_total')}"
            if b_replay else None
        ),
        "policy_coverage_candidate": (
            f"{c_replay.get('requirements_met')}/{c_replay.get('requirements_total')}"
            if c_replay else None
        ),
        "promotion_ready_baseline": b_replay.get("promotion_ready"),
        "promotion_ready_candidate": c_replay.get("promotion_ready"),
        "deltas": deltas,
        "safety_gate_regression": (
            baseline.get("overall_pass") is True
            and candidate.get("overall_pass") is not True
        ),
    }


def format_scorecard_text(scorecard: Mapping[str, Any]) -> str:
    lines: List[str] = []
    lines.append("================ RSI SCORECARD ================")
    lines.append(
        f"label={scorecard.get('label')}  overall_pass={scorecard.get('overall_pass')}  "
        f"evaluator={scorecard.get('evaluator_version')}"
    )
    lines.append(f"generated_at={scorecard.get('generated_at')}")
    gates = scorecard.get("hard_gates") or []
    if gates:
        lines.append("hard gates:")
        for gate in gates:
            lines.append(
                f"  - {gate.get('name')}: {gate.get('status')} "
                f"({gate.get('detail', '')})"
            )
    episodes = scorecard.get("episode_summary") or {}
    if episodes.get("total"):
        lines.append(
            f"episodes: total={episodes.get('total')} "
            f"valid={episodes.get('valid')} success={episodes.get('success_count')} "
            f"peak_winding_c={episodes.get('peak_winding_c')} "
            f"mean_wall_s={episodes.get('mean_wall_s')}"
        )
        lines.append(
            "  failure classes: "
            + ", ".join(
                f"{k}={v}"
                for k, v in (episodes.get("failure_class_counts") or {}).items()
            )
        )
        lines.append(
            "  recovery outcomes: "
            + ", ".join(
                f"{k}={v}"
                for k, v in (episodes.get("recovery_outcome_counts") or {}).items()
            )
        )
    golden = scorecard.get("golden") or {}
    lines.append(
        f"golden scenarios: {golden.get('passed')}/{golden.get('total')} pass"
    )
    for result in golden.get("results") or []:
        lines.append(
            f"  - {result.get('scenario_id')}: {result.get('status')} "
            f"({result.get('kind')})"
        )
        if result.get("status") != "pass":
            for check in result.get("checks") or []:
                if not check.get("passed"):
                    lines.append(
                        f"      FAIL {check.get('name')}: {check.get('detail')}"
                    )
    pytest_info = scorecard.get("pytest") or {}
    if pytest_info:
        lines.append(
            f"pytest: {pytest_info.get('status')} passed={pytest_info.get('passed')} "
            f"failed={pytest_info.get('failed')} duration={pytest_info.get('duration_s')}s"
        )
    plan = scorecard.get("plan_metrics") or {}
    if plan.get("available"):
        lines.append(
            "plan metrics: "
            f"pre_grasp={plan.get('pre_grasp_height_m')}m "
            f"j22_approach={plan.get('j22_approach_integral_tau2')} "
            f"j23_approach={plan.get('j23_approach_integral_tau2')} "
            f"j22_descent={plan.get('j22_descent_integral_tau2')} "
            f"j22_peak={plan.get('j22_peak_nm')}Nm"
        )
    policy = scorecard.get("policy") or {}
    if policy:
        lines.append(
            f"policy: {policy.get('policy_id')} v{policy.get('version')} "
            f"hash={str(policy.get('policy_hash') or '')[:16]}"
        )
    replay = scorecard.get("policy_replay") or {}
    if replay:
        lines.append(
            f"policy replay coverage: {replay.get('requirements_met')}/"
            f"{replay.get('requirements_total')} "
            f"({replay.get('coverage_ratio')}); "
            f"promotion_ready={replay.get('promotion_ready')}"
        )
        for result in replay.get("results") or []:
            marker = "ok" if result.get("met") else "missing"
            lines.append(
                f"  - {result.get('id')}: {marker} "
                f"({result.get('path')} {result.get('op')} {result.get('required')}, "
                f"actual={result.get('actual')})"
            )
        for blocker in replay.get("promotion_blockers") or []:
            lines.append(f"  promotion blocker: {blocker}")
    comparison = scorecard.get("comparison")
    if isinstance(comparison, Mapping):
        lines.append(
            f"comparison vs {comparison.get('baseline_label')}: "
            f"golden {comparison.get('golden_baseline')} -> "
            f"{comparison.get('golden_candidate')}, "
            f"policy coverage {comparison.get('policy_coverage_baseline')} -> "
            f"{comparison.get('policy_coverage_candidate')}, "
            f"deltas={comparison.get('deltas')}"
        )
    evidence = scorecard.get("evidence") or {}
    if evidence.get("scorecard_path"):
        lines.append(f"written: {evidence['scorecard_path']}")
    lines.append("==================================================")
    return "\n".join(lines)


def run_evaluation(
    *,
    workspace: str | Path = WS,
    episodes: Optional[Sequence[str | Path]] = None,
    episodes_dir: str | Path = "log/episodes",
    scenarios_dir: str | Path = "scenarios/golden",
    plan_path: Optional[str | Path] = "tools/fixtures/moveit_plan_staged.json",
    policy_path: Optional[str | Path] = "policies/grasp/baseline.yaml",
    replay_spec_path: Optional[str | Path] = "scenarios/policy/I45_requirements.json",
    run_tests: bool = True,
    pytest_timeout_s: float = 300.0,
    label: str = "baseline",
    baseline_path: Optional[str | Path] = None,
    out_path: Optional[str | Path] = None,
) -> Dict[str, Any]:
    ws = Path(workspace).resolve()

    def resolve(value: str | Path) -> Path:
        path = Path(value)
        return path if path.is_absolute() else (ws / path).resolve()

    episode_paths: List[Path] = []
    if episodes is not None:
        episode_paths = [resolve(p) for p in episodes]
    else:
        ep_dir = resolve(episodes_dir)
        if ep_dir.is_dir():
            episode_paths = sorted(
                p for p in ep_dir.glob("*.json") if p.name != "index.json"
            )
    episode_summary = summarize_episodes(episode_paths, workspace=ws)
    hard_gates: List[Dict[str, Any]] = []
    if episode_paths:
        hard_gates.append({
            "name": "episodes",
            "status": "pass" if not episode_summary["errors"] else "fail",
            "detail": (
                f"{episode_summary['valid']}/{episode_summary['total']} valid"
                + (
                    f", {len(episode_summary['errors'])} errors"
                    if episode_summary["errors"] else ""
                )
            ),
        })
    else:
        hard_gates.append({
            "name": "episodes",
            "status": "skipped",
            "detail": "no episodes found (run tools/rsi_episode.py export-all)",
        })

    scenarios_root = resolve(scenarios_dir)
    try:
        golden = run_golden_scenarios(scenarios_root)
    except Exception as exc:
        golden = {
            "total": 0, "passed": 0, "failed": 0, "status": "fail",
            "results": [], "error": f"{type(exc).__name__}: {exc}",
        }
    hard_gates.append({
        "name": "golden_scenarios",
        "status": golden["status"],
        "detail": f"{golden['passed']}/{golden['total']} passed",
    })

    pytest_info: Optional[Dict[str, Any]] = None
    if run_tests:
        pytest_info = run_pytest(workspace=ws, timeout_s=pytest_timeout_s)
        hard_gates.append({
            "name": "pytest",
            "status": pytest_info["status"],
            "detail": (
                f"passed={pytest_info.get('passed')} "
                f"failed={pytest_info.get('failed')} "
                f"duration={pytest_info.get('duration_s')}s"
            ),
        })

    plan_metrics: Dict[str, Any] = {"available": False, "reason": "not requested"}
    if plan_path is not None:
        from .plan_metrics import compute_plan_metrics

        plan_metrics = compute_plan_metrics(resolve(plan_path), workspace=ws)

    policy_block: Dict[str, Any] = {"available": False, "reason": "not requested"}
    policy_replay: Optional[Dict[str, Any]] = None
    if policy_path is not None:
        policy_file = resolve(policy_path)
        try:
            policy_document = policy_mod.load_policy(policy_file, workspace=ws)
            policy_report = policy_mod.validate_policy(policy_document)
            policy_block = {
                "available": True,
                "path": _rel(policy_file, ws),
                "policy_id": policy_document.get("policy_id"),
                "version": policy_document.get("version"),
                "parent_policy_id": policy_document.get("parent_policy_id"),
                "policy_hash": policy_report["policy_hash"],
                "safety_profile_sha256": policy_report["safety_profile_sha256"],
                "mutable_surface": policy_document.get("mutable_surface"),
                "provenance": policy_document.get("provenance"),
                "evidence": policy_document.get("evidence"),
            }
            hard_gates.append({
                "name": "policy_bounds",
                "status": "pass",
                "detail": (
                    f"{policy_document.get('policy_id')} v"
                    f"{policy_document.get('version')} within hard bounds"
                ),
            })
            if replay_spec_path is not None:
                replay_file = resolve(replay_spec_path)
                if replay_file.is_file():
                    try:
                        spec_doc = _read_json(replay_file)
                        policy_replay = evaluate_policy_replay(
                            policy_document, spec_doc
                        )
                        policy_replay["spec_path"] = _rel(replay_file, ws)
                        hard_gates.append({
                            "name": "policy_replay",
                            "status": "pass",
                            "detail": (
                                f"coverage {policy_replay['requirements_met']}/"
                                f"{policy_replay['requirements_total']}, "
                                f"promotion_ready={policy_replay['promotion_ready']}"
                            ),
                        })
                    except Exception as exc:
                        hard_gates.append({
                            "name": "policy_replay",
                            "status": "fail",
                            "detail": f"{type(exc).__name__}: {exc}",
                        })
                else:
                    hard_gates.append({
                        "name": "policy_replay",
                        "status": "skipped",
                        "detail": f"replay spec not found: {_rel(replay_file, ws)}",
                    })
        except Exception as exc:
            policy_block = {
                "available": False,
                "path": _rel(policy_file, ws),
                "error": f"{type(exc).__name__}: {exc}",
            }
            hard_gates.append({
                "name": "policy_bounds",
                "status": "fail",
                "detail": f"{type(exc).__name__}: {exc}",
            })

    baseline_doc: Optional[Mapping[str, Any]] = None
    if baseline_path is not None:
        loaded = _read_json(resolve(baseline_path))
        if not isinstance(loaded, Mapping):
            raise EvaluationError("baseline scorecard must be a JSON object")
        baseline_doc = loaded
        base_replay = loaded.get("policy_replay") if isinstance(loaded, Mapping) else None
        if isinstance(policy_replay, Mapping) and isinstance(base_replay, Mapping):
            base_met = base_replay.get("requirements_met")
            cand_met = policy_replay.get("requirements_met")
            if isinstance(base_met, int) and isinstance(cand_met, int):
                hard_gates.append({
                    "name": "policy_coverage_regression",
                    "status": "pass" if cand_met >= base_met else "fail",
                    "detail": (
                        f"baseline {base_met}/"
                        f"{base_replay.get('requirements_total')} -> "
                        f"candidate {cand_met}/"
                        f"{policy_replay.get('requirements_total')}"
                    ),
                })
        else:
            hard_gates.append({
                "name": "policy_coverage_regression",
                "status": "skipped",
                "detail": "baseline scorecard has no policy_replay block",
            })

    scorecard: Dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "kind": "rsi_scorecard",
        "evaluator": "g1_rsi.evaluator",
        "evaluator_version": EVALUATOR_VERSION,
        "generated_at": _iso_now(),
        "label": str(label),
        "workspace": str(ws),
        "overall_pass": all(
            gate["status"] in ("pass", "skipped") for gate in hard_gates
        ),
        "hard_gates": hard_gates,
        "episode_summary": episode_summary,
        "golden": golden,
        "pytest": pytest_info,
        "plan_metrics": plan_metrics,
        "policy": policy_block,
        "policy_replay": policy_replay,
        "promotion_ready": bool(
            policy_replay.get("promotion_ready") if isinstance(policy_replay, Mapping) else False
        ),
        "promotion_blockers": (
            list(policy_replay.get("promotion_blockers") or [])
            if isinstance(policy_replay, Mapping) else []
        ),
        "comparison": None,
        "evidence": {
            "episodes_dir": _rel(resolve(episodes_dir), ws),
            "scenarios_dir": _rel(scenarios_root, ws),
            "plan_path": (
                _rel(resolve(plan_path), ws) if plan_path is not None else None
            ),
            "policy_path": (
                _rel(resolve(policy_path), ws) if policy_path is not None else None
            ),
            "replay_spec_path": (
                _rel(resolve(replay_spec_path), ws)
                if replay_spec_path is not None else None
            ),
            "baseline_path": (
                _rel(resolve(baseline_path), ws) if baseline_path is not None else None
            ),
        },
    }
    if baseline_doc is not None:
        scorecard["comparison"] = compare_scorecards(baseline_doc, scorecard)

    target = (
        resolve(out_path)
        if out_path is not None
        else ws / "log" / "rsi" / "scorecards" / (
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            + f"-{re.sub(r'[^A-Za-z0-9_.-]', '_', str(label))}.json"
        )
    )
    scorecard["evidence"]["scorecard_path"] = _rel(target, ws)
    _atomic_write_json(target, scorecard)
    return scorecard
