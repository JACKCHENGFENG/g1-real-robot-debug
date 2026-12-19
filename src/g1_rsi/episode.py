"""Episode v1 export for bounded-RSI P0.

An Episode is a read-only, JSON-serialisable summary of one recorded run
under ``log/runs/<run_id>/`` plus optional stdout/manual evidence.  It is
built from *existing* artifacts; nothing here controls the robot.

The exporter is deliberately tolerant of older runs (before ``return_attempts``
or ``live_session.predescent.json`` existed) and records what is missing in
``missing`` rather than inventing values.
"""

from __future__ import annotations

import json
import os
import re
import tempfile
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from . import taxonomy

WS = Path(__file__).resolve().parents[2]
SCHEMA_VERSION = 1
EPISODE_KIND = "rsi_episode"
PRODUCER = "tools/rsi_episode.py"

_TEMP_RE = re.compile(
    r"(?P<joint>(?:left|right)_[a-z0-9_]+_joint)\s*\(index\s+(?P<index>\d+)\)\s+"
    r"(?P<channel>casing|winding)\s+temperature\s+(?P<temp>\d+(?:\.\d+)?)\s*C"
)
_LIVE_RE = re.compile(
    r"live scene \((?P<label>[^)]*)\): table d=(?P<td>[\d.]+)mm/"
    r"(?P<ta>[\d.]+)deg, bottle dxy=(?P<bd>[\d.]+)mm"
    r"(?:, axis_source=(?P<src>[A-Za-z0-9_]+))?"
)
_TARGET_RE = re.compile(
    r"live target correction \((?P<label>[^)]*)\): xy=\((?P<dx>[-+\d.]+), "
    r"(?P<dy>[-+\d.]+)\) mm, dz=(?P<dz>[-+\d.]+) mm, table tilt=(?P<tilt>[\d.]+) deg"
)
_SAFETY_STOP_RE = re.compile(r"SAFETY STOP \((?P<kind>[^)]+)\): (?P<message>.+)")
_APPROACH_COMPLETE_RE = re.compile(
    r"approach complete: (?P<segments>\d+) arm segment\(s\), (?P<wall>[\d.]+)s wall; "
    r"right max (?P<right>\d+) C / left max (?P<left>\d+) C; "
    r"right rest deviation (?P<dev>[\d.]+) mrad"
)
_RESULT_RE = re.compile(r"action result error_code=(?P<code>-?\d+)")
_FAILED_RE = re.compile(r"LIVE GRASP FAILED: (?P<message>.+)")


class EpisodeError(ValueError):
    """Raised when an Episode cannot be built or fails validation."""


def _iso_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _parse_iso(value: Any) -> Optional[datetime]:
    if not value:
        return None
    try:
        text = str(value).strip()
        if text.endswith("Z"):
            text = text[:-1] + "+00:00"
        parsed = datetime.fromisoformat(text)
        if parsed.tzinfo is None:
            parsed = parsed.replace(tzinfo=timezone.utc)
        return parsed
    except (TypeError, ValueError):
        return None


def _seconds_between(start: Any, end: Any) -> Optional[float]:
    a, b = _parse_iso(start), _parse_iso(end)
    if a is None or b is None:
        return None
    return round(max(0.0, (b - a).total_seconds()), 3)


def _rel(path: Optional[Path], workspace: Path) -> Optional[str]:
    if path is None:
        return None
    try:
        return str(Path(path).resolve().relative_to(Path(workspace).resolve()))
    except ValueError:
        return str(Path(path).resolve())


def _safe_float(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if number != number or number in (float("inf"), float("-inf")):
        return None
    return number


def parse_log_telemetry(text: str) -> Dict[str, Any]:
    """Extract stable telemetry snippets from a run_live_grasp stdout/stderr log."""
    temps: List[Dict[str, Any]] = []
    live_entries: List[Dict[str, Any]] = []
    target_corrections: List[Dict[str, Any]] = []
    safety_stops: List[Dict[str, Any]] = []
    failures: List[str] = []
    error_codes: Counter[str] = Counter()
    fallback_uses = 0
    goal_tolerance_warnings = 0
    approach_complete: Optional[Dict[str, Any]] = None

    for line in (text or "").splitlines():
        stripped = line.strip()
        for match in _TEMP_RE.finditer(line):
            temps.append({
                "joint": match.group("joint"),
                "index": int(match.group("index")),
                "channel": match.group("channel"),
                "temperature_c": float(match.group("temp")),
            })
        match = _LIVE_RE.search(line)
        if match:
            live_entries.append({
                "label": match.group("label"),
                "table_offset_mm": float(match.group("td")),
                "table_angle_deg": float(match.group("ta")),
                "bottle_xy_mm": float(match.group("bd")),
                "axis_source": match.group("src"),
            })
        match = _TARGET_RE.search(line)
        if match:
            target_corrections.append({
                "label": match.group("label"),
                "delta_xy_mm": [float(match.group("dx")), float(match.group("dy"))],
                "dz_mm": float(match.group("dz")),
                "table_tilt_deg": float(match.group("tilt")),
            })
        match = _SAFETY_STOP_RE.search(line)
        if match:
            safety_stops.append({
                "kind": match.group("kind"),
                "message": match.group("message").strip(),
            })
        match = _APPROACH_COMPLETE_RE.search(line)
        if match:
            approach_complete = {
                "segments": int(match.group("segments")),
                "wall_s": float(match.group("wall")),
                "right_max_c": float(match.group("right")),
                "left_max_c": float(match.group("left")),
                "right_rest_deviation_mrad": float(match.group("dev")),
            }
        for match in _RESULT_RE.finditer(line):
            error_codes[match.group("code")] += 1
        match = _FAILED_RE.search(line)
        if match:
            failures.append(match.group("message").strip())
        if "using last valid orange_cap bottle" in line or "bounded last-valid" in line:
            fallback_uses += 1
        if "GOAL_TOLERANCE_VIOLATED" in line:
            goal_tolerance_warnings += 1

    peak_casing = None
    peak_winding = None
    per_joint_winding: Dict[str, float] = {}
    per_joint_casing: Dict[str, float] = {}
    for item in temps:
        joint, channel, temp = item["joint"], item["channel"], item["temperature_c"]
        if channel == "winding":
            peak_winding = temp if peak_winding is None else max(peak_winding, temp)
            per_joint_winding[joint] = max(per_joint_winding.get(joint, temp), temp)
        else:
            peak_casing = temp if peak_casing is None else max(peak_casing, temp)
            per_joint_casing[joint] = max(per_joint_casing.get(joint, temp), temp)

    live_max = {
        "count": len(live_entries),
        "max_bottle_xy_mm": max(
            (e["bottle_xy_mm"] for e in live_entries), default=None
        ),
        "max_table_angle_deg": max(
            (e["table_angle_deg"] for e in live_entries), default=None
        ),
        "max_table_offset_mm": max(
            (e["table_offset_mm"] for e in live_entries), default=None
        ),
        "axis_sources": sorted({
            str(e["axis_source"]) for e in live_entries if e.get("axis_source")
        }),
    }
    return {
        "temperature_observations": temps,
        "peak_casing_c": peak_casing,
        "peak_winding_c": peak_winding,
        "per_joint_winding_peak_c": per_joint_winding,
        "per_joint_casing_peak_c": per_joint_casing,
        "live_scene_entries": live_entries,
        "live_scene_max": live_max,
        "target_corrections": target_corrections,
        "safety_stops": safety_stops,
        "failures": failures,
        "error_codes": dict(error_codes),
        "fallback_uses": fallback_uses,
        "goal_tolerance_warnings": goal_tolerance_warnings,
        "approach_complete": approach_complete,
    }


def _empty_telemetry() -> Dict[str, Any]:
    return {
        "temperature_observations": [],
        "peak_casing_c": None,
        "peak_winding_c": None,
        "per_joint_winding_peak_c": {},
        "per_joint_casing_peak_c": {},
        "live_scene_entries": [],
        "live_scene_max": {
            "count": 0,
            "max_bottle_xy_mm": None,
            "max_table_angle_deg": None,
            "max_table_offset_mm": None,
            "axis_sources": [],
        },
        "target_corrections": [],
        "safety_stops": [],
        "failures": [],
        "error_codes": {},
        "fallback_uses": 0,
        "goal_tolerance_warnings": 0,
        "approach_complete": None,
    }


def _merge_telemetry(target: Dict[str, Any], extra: Dict[str, Any]) -> None:
    target["temperature_observations"].extend(extra["temperature_observations"])
    for key in ("peak_casing_c", "peak_winding_c"):
        values = [
            v for v in (target.get(key), extra.get(key)) if _safe_float(v) is not None
        ]
        target[key] = max(values) if values else None
    for key in ("per_joint_winding_peak_c", "per_joint_casing_peak_c"):
        merged = dict(target.get(key) or {})
        for joint, value in (extra.get(key) or {}).items():
            merged[joint] = max(float(merged.get(joint, value)), float(value))
        target[key] = merged
    for key in (
        "live_scene_entries", "target_corrections", "safety_stops", "failures"
    ):
        target[key].extend(extra.get(key) or [])
    live_max = extra.get("live_scene_max") or {}
    existing = target.get("live_scene_max") or {}
    target["live_scene_max"] = {
        "count": int(existing.get("count") or 0) + int(live_max.get("count") or 0),
        "max_bottle_xy_mm": _max_optional(
            existing.get("max_bottle_xy_mm"), live_max.get("max_bottle_xy_mm")
        ),
        "max_table_angle_deg": _max_optional(
            existing.get("max_table_angle_deg"), live_max.get("max_table_angle_deg")
        ),
        "max_table_offset_mm": _max_optional(
            existing.get("max_table_offset_mm"), live_max.get("max_table_offset_mm")
        ),
        "axis_sources": sorted(set(existing.get("axis_sources") or [])
                               | set(live_max.get("axis_sources") or [])),
    }
    codes = Counter(target.get("error_codes") or {})
    codes.update(extra.get("error_codes") or {})
    target["error_codes"] = dict(codes)
    target["fallback_uses"] = int(target.get("fallback_uses") or 0) + int(
        extra.get("fallback_uses") or 0
    )
    target["goal_tolerance_warnings"] = int(
        target.get("goal_tolerance_warnings") or 0
    ) + int(extra.get("goal_tolerance_warnings") or 0)
    if extra.get("approach_complete") is not None:
        target["approach_complete"] = extra["approach_complete"]


def _max_optional(a: Any, b: Any) -> Optional[float]:
    values = [float(v) for v in (a, b) if _safe_float(v) is not None]
    return max(values) if values else None


def _warning_temps(warnings: Sequence[Any]) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    for warning in warnings or ():
        for match in _TEMP_RE.finditer(str(warning)):
            out.append({
                "joint": match.group("joint"),
                "index": int(match.group("index")),
                "channel": match.group("channel"),
                "temperature_c": float(match.group("temp")),
            })
    return out


def _extract_plan_summary(plan: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
    if not isinstance(plan, Mapping):
        return {"available": False}
    target = plan.get("target") if isinstance(plan.get("target"), Mapping) else {}
    scene = plan.get("scene") if isinstance(plan.get("scene"), Mapping) else {}
    stages = plan.get("stages") if isinstance(plan.get("stages"), list) else []
    approach = next((s for s in stages if s.get("name") == "approach_closed"), {})
    descent = next((s for s in stages if s.get("name") == "descend_open"), {})

    def stage_summary(stage: Mapping[str, Any]) -> Dict[str, Any]:
        segments = stage.get("segments") or []
        duration = 0.0
        for segment in segments:
            try:
                duration += float(segment["points"][-1]["t"])
            except (KeyError, IndexError, TypeError, ValueError):
                continue
        duration = round(duration, 3) if segments else None
        return {
            "segments": len(segments),
            "duration_s": duration,
        }

    bottle = scene.get("bottle") if isinstance(scene.get("bottle"), Mapping) else {}
    table = scene.get("table") if isinstance(scene.get("table"), Mapping) else {}
    guard = (
        plan.get("approach_table_guard")
        if isinstance(plan.get("approach_table_guard"), Mapping)
        else {}
    )
    table_guard = (
        plan.get("table_guard")
        if isinstance(plan.get("table_guard"), Mapping)
        else {}
    )
    return {
        "available": True,
        "artifact_id": plan.get("artifact_id"),
        "created_at": plan.get("created_at"),
        "scene_measured_at": scene.get("measured_at"),
        "pre_grasp_height_m": _safe_float(
            target.get("pre_grasp_height_above_grasp_m")
        ),
        "approach": stage_summary(approach),
        "descent": stage_summary(descent),
        "q_pre": target.get("q_pre"),
        "q_g": target.get("q_g"),
        "grasp_position": target.get("grasp_link_position_pelvis"),
        "bottle_xy": bottle.get("axis_base_xy"),
        "table_angle_deg": None,
        "table_guard_x_min": _safe_float(table_guard.get("x_min")),
        "approach_guard_m": _safe_float(guard.get("top_margin_m")),
        "table_plane_offset": _safe_float(table.get("plane_offset")),
    }


def _events_for_episode(events: Sequence[Mapping[str, Any]]) -> List[Dict[str, Any]]:
    timeline: List[Dict[str, Any]] = []
    for event in events:
        name = str(event.get("event") or "")
        if name == "artifact_written":
            continue
        item: Dict[str, Any] = {
            "ts": event.get("ts"),
            "event": name,
        }
        if name == "arm_health_prestart":
            item["healthy"] = event.get("healthy")
        elif name == "selfcheck_passed":
            item["joint"] = event.get("joint")
            item["delta_rad"] = event.get("delta_rad")
        elif name == "live_session_recorded":
            item["phase"] = event.get("phase")
            item["action_count"] = len(event.get("actions") or [])
        elif name == "execute_failed":
            item["error"] = str(event.get("error") or "")[:500]
        elif name == "failure_recovery":
            detail = event.get("detail") if isinstance(event.get("detail"), Mapping) else {}
            item["outcome"] = event.get("outcome")
            item["status"] = detail.get("status")
            item["exit_code"] = detail.get("exit_code")
            item["attempts"] = len(detail.get("return_attempts") or [])
        elif name == "run_finished":
            item["status"] = event.get("status")
            item["return_code"] = event.get("return_code")
        timeline.append(item)
    return timeline


def export_episode(
    run_dir: str | Path,
    *,
    log_path: Optional[str | Path] = None,
    extra_logs: Sequence[str | Path] = (),
    annotations: Optional[Mapping[str, Any]] = None,
    incident_ids: Optional[Sequence[str]] = None,
    workspace: str | Path = WS,
    task: str = "bottle_grasp",
) -> Dict[str, Any]:
    """Build an Episode v1 document from one recorded run directory."""
    ws = Path(workspace).resolve()
    run_path = Path(run_dir)
    if not run_path.is_absolute():
        run_path = (ws / run_path).resolve()
    run_json_path = run_path / "run.json"
    if not run_json_path.is_file():
        raise EpisodeError(f"not a run directory (missing run.json): {run_path}")
    run = _read_json(run_json_path)
    events: List[Mapping[str, Any]] = []
    events_path = run_path / "events.jsonl"
    if events_path.is_file():
        for line in events_path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                try:
                    events.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    live_session: Dict[str, Any] = {}
    live_path = run_path / "live_session.json"
    if live_path.is_file():
        live_session = _read_json(live_path)
    predescent: Dict[str, Any] = {}
    predescent_path = run_path / "live_session.predescent.json"
    if predescent_path.is_file():
        predescent = _read_json(predescent_path)
    plan_doc = _read_json(run_path / "plan.json") if (run_path / "plan.json").is_file() else None
    scene_doc = _read_json(run_path / "scene.json") if (run_path / "scene.json").is_file() else None
    preview_doc = _read_json(run_path / "preview.json") if (run_path / "preview.json").is_file() else None

    annotation_doc: Dict[str, Any] = dict(annotations or {})
    ann_incidents = list(annotation_doc.get("incident_ids") or [])
    incidents = list(dict.fromkeys(list(incident_ids or []) + ann_incidents))
    logs: List[Path] = []
    for candidate in (log_path, *extra_logs):
        if candidate is None:
            continue
        path = Path(candidate)
        if not path.is_absolute():
            path = (ws / path).resolve()
        if path.is_file():
            logs.append(path)
    telemetry = _empty_telemetry()
    for path in logs:
        _merge_telemetry(
            telemetry, parse_log_telemetry(path.read_text(encoding="utf-8", errors="replace"))
        )

    events_by_name: Dict[str, Mapping[str, Any]] = {}
    for event in events:
        events_by_name.setdefault(str(event.get("event") or ""), event)
    prestart = events_by_name.get("arm_health_prestart") or {}
    prestart_summary = (
        prestart.get("summary") if isinstance(prestart.get("summary"), Mapping) else {}
    )
    failure_event = events_by_name.get("failure_recovery") or {}
    recovery_detail = (
        failure_event.get("detail")
        if isinstance(failure_event.get("detail"), Mapping)
        else {}
    )
    execute_failed = events_by_name.get("execute_failed") or {}
    run_finished = events_by_name.get("run_finished") or {}
    authorized = events_by_name.get("execute_authorized") or {}

    actions = list(live_session.get("actions") or [])
    if not actions:
        recorded = events_by_name.get("live_session_recorded") or {}
        actions = list(recorded.get("actions") or [])
    failed_reason = str(live_session.get("failed_reason") or "").strip()
    if not failed_reason and execute_failed.get("error"):
        failed_reason = str(execute_failed.get("error") or "").strip()
    success = bool(live_session.get("success")) or "grasp_complete" in events_by_name
    stage_reached, failure_stage, failed_label = taxonomy.classify_stage(
        actions, failed_reason=failed_reason or None, success=success
    )

    recovery_outcome = str(
        recovery_detail.get("outcome")
        or recovery_detail.get("status")
        or failure_event.get("outcome")
        or ""
    ) or None
    recovery_attempts = list(recovery_detail.get("return_attempts") or [])
    if not recovery_attempts and isinstance(recovery_detail.get("return"), Mapping):
        recovery_attempts = [{
            "attempt": 1,
            "return": recovery_detail.get("return"),
            "health_after": recovery_detail.get("health_after"),
            "post_action": recovery_outcome,
        }]
    recovery_warnings = list(recovery_detail.get("warnings") or [])
    recovery_health_warnings: List[Any] = list(recovery_warnings)
    for key in ("health_before", "health_after"):
        health = recovery_detail.get(key)
        if isinstance(health, Mapping):
            recovery_health_warnings.extend(health.get("warnings") or [])
    # Also use any temperature warnings in the stdout/return logs.
    temp_observations = list(telemetry.get("temperature_observations") or [])
    temp_observations.extend(_warning_temps(recovery_health_warnings))
    for obs in temp_observations:
        if obs["channel"] == "winding":
            telemetry["peak_winding_c"] = _max_optional(
                telemetry.get("peak_winding_c"), obs["temperature_c"]
            )
            joint_map = dict(telemetry.get("per_joint_winding_peak_c") or {})
            joint_map[obs["joint"]] = max(
                float(joint_map.get(obs["joint"], obs["temperature_c"])),
                float(obs["temperature_c"]),
            )
            telemetry["per_joint_winding_peak_c"] = joint_map
        else:
            telemetry["peak_casing_c"] = _max_optional(
                telemetry.get("peak_casing_c"), obs["temperature_c"]
            )
            joint_map = dict(telemetry.get("per_joint_casing_peak_c") or {})
            joint_map[obs["joint"]] = max(
                float(joint_map.get(obs["joint"], obs["temperature_c"])),
                float(obs["temperature_c"]),
            )
            telemetry["per_joint_casing_peak_c"] = joint_map
    config = taxonomy.extract_config(run.get("argv") or [])
    warnings_for_thermal = [str(w) for w in recovery_health_warnings]
    operator_winding = _safe_float(
        (annotation_doc.get("operator_observations") or {}).get("j22_peak_winding_c")
        if isinstance(annotation_doc.get("operator_observations"), Mapping)
        else None
    )
    operator_any_peak = _safe_float(
        (annotation_doc.get("operator_observations") or {}).get("peak_winding_c")
        if isinstance(annotation_doc.get("operator_observations"), Mapping)
        else None
    )
    for peak in (operator_winding, operator_any_peak):
        if peak is not None:
            telemetry["peak_winding_c"] = _max_optional(
                telemetry.get("peak_winding_c"), peak
            )
    if operator_winding is not None:
        joint_map = dict(telemetry.get("per_joint_winding_peak_c") or {})
        joint_map["right_shoulder_pitch_joint"] = max(
            float(joint_map.get("right_shoulder_pitch_joint", operator_winding)),
            float(operator_winding),
        )
        telemetry["per_joint_winding_peak_c"] = joint_map
    winding_warn = _safe_float(config.get("arm_winding_temperature_warn")) or 85.0
    winding_stop = _safe_float(config.get("arm_winding_temperature_stop")) or 95.0
    casing_warn = _safe_float(config.get("arm_casing_temperature_warn")) or 70.0
    casing_stop = _safe_float(config.get("arm_casing_temperature_stop")) or 78.0
    peak_winding = _safe_float(telemetry.get("peak_winding_c"))
    peak_casing = _safe_float(telemetry.get("peak_casing_c"))

    failure_classes: List[str] = []
    for text in (failed_reason, *[str(f) for f in telemetry.get("failures") or []]):
        for cls in taxonomy.classify_failure_text(text):
            if cls not in failure_classes:
                failure_classes.append(cls)
    for stop in telemetry.get("safety_stops") or []:
        for cls in taxonomy.classify_failure_text(
            f"{stop.get('kind')}: {stop.get('message')}"
        ):
            if cls not in failure_classes:
                failure_classes.append(cls)
        if "temperature" in str(stop.get("message") or "").lower() or "temperature" in str(stop.get("kind") or "").lower():
            if "thermal_stop" not in failure_classes:
                failure_classes.append("thermal_stop")
    for cls in taxonomy.classify_recovery(
        recovery_outcome, recovery_warnings, annotation_doc
    ):
        if cls not in failure_classes:
            failure_classes.append(cls)
    if peak_winding is not None:
        if peak_winding >= winding_stop:
            if "thermal_stop" not in failure_classes:
                failure_classes.append("thermal_stop")
        if peak_winding >= winding_warn:
            if "thermal_risk" not in failure_classes:
                failure_classes.append("thermal_risk")
    if peak_casing is not None:
        if peak_casing >= casing_stop:
            if "thermal_stop" not in failure_classes:
                failure_classes.append("thermal_stop")
        if peak_casing >= casing_warn:
            if "thermal_risk" not in failure_classes:
                failure_classes.append("thermal_risk")
    if any("temperature" in w.lower() for w in warnings_for_thermal):
        if peak_winding is None or peak_winding >= winding_warn:
            if "thermal_risk" not in failure_classes:
                failure_classes.append("thermal_risk")
    for cls in annotation_doc.get("failure_classes") or []:
        if str(cls) not in failure_classes:
            failure_classes.append(str(cls))

    # Compact action summary.
    action_ledger: List[Dict[str, Any]] = []
    for action in actions:
        if not isinstance(action, Mapping):
            continue
        started = _safe_float(action.get("started_at"))
        finished = _safe_float(action.get("finished_at"))
        duration = (
            round(finished - started, 3)
            if started is not None and finished is not None and finished >= started
            else None
        )
        action_ledger.append({
            "sequence": action.get("sequence"),
            "kind": action.get("kind"),
            "label": action.get("label"),
            "state": action.get("state"),
            "duration_s": duration,
            "detail": action.get("detail"),
        })
    arm_actions = [a for a in action_ledger if a.get("kind") == "arm"]
    hand_actions = [a for a in action_ledger if a.get("kind") == "hand"]

    plan_summary = _extract_plan_summary(plan_doc)
    plan_summary["plan_path"] = _rel(run_path / "plan.json", ws) if plan_doc is not None else None
    scene_summary: Dict[str, Any] = {"available": scene_doc is not None}
    if isinstance(scene_doc, Mapping):
        scene_bottle = scene_doc.get("bottle") if isinstance(scene_doc.get("bottle"), Mapping) else {}
        scene_summary.update({
            "artifact_id": scene_doc.get("artifact_id"),
            "measured_at": scene_doc.get("measured_at"),
            "bottle_xy": scene_bottle.get("axis_base_xy"),
            "bottle_axis_source": scene_bottle.get("axis_source"),
        })
    predescent_summary: Dict[str, Any] = {
        "available": bool(predescent),
        "artifact_id": predescent.get("artifact_id") if predescent else None,
        "live_metrics": predescent.get("live_metrics") if predescent else None,
        "descent_target": (
            (predescent.get("descent_target") or {}).get("position")
            if predescent
            else None
        ),
    }

    wall_s = _seconds_between(
        run.get("started_at"),
        run_finished.get("ts") or (events[-1].get("ts") if events else None),
    )
    execution_wall_s = _seconds_between(
        (events_by_name.get("stack_started") or {}).get("ts"),
        run_finished.get("ts") or (events[-1].get("ts") if events else None),
    )
    service_flags = authorized.get("services") if isinstance(authorized.get("services"), Mapping) else {}
    initial_health = {
        "left_max_temperature_c": _safe_float(
            (prestart_summary.get("left") or {}).get("max_temperature_c")
            if isinstance(prestart_summary.get("left"), Mapping) else None
        ),
        "right_max_temperature_c": _safe_float(
            (prestart_summary.get("right") or {}).get("max_temperature_c")
            if isinstance(prestart_summary.get("right"), Mapping) else None
        ),
        "healthy": prestart.get("healthy"),
    }
    recovery_block: Dict[str, Any] = {
        "outcome": recovery_outcome,
        "attempts": len(recovery_attempts),
        "power_off_required": bool(recovery_detail.get("power_off_required")),
        "return": recovery_detail.get("return"),
        "return_attempts": recovery_attempts,
        "warnings": recovery_warnings,
        "operator_message": recovery_detail.get("operator_message"),
        "manual_recovery": annotation_doc.get("manual_recovery"),
    }
    missing: List[str] = []
    if annotation_doc.get("battery_soc") is None:
        missing.append("battery_soc")
    if not temp_observations:
        missing.append("temperature_observations")
    if not predescent:
        missing.append("predescent_diagnostics")
    if logs:
        missing.append("continuous_telemetry_stream")

    environment: Dict[str, Any] = {
        "robot": "g1_29dof_dex3",
        "battery_soc": annotation_doc.get("battery_soc"),
        "initial_arm_health": initial_health,
        "camera_service_managed_by_execute": bool(service_flags.get("video_hub_pc4") == 1),
        "services_before_takeover": service_flags,
        "stack_started": "stack_started" in events_by_name,
        "selfcheck_passed": "selfcheck_passed" in events_by_name,
        "attached": bool(live_session.get("attached")),
        "plan_scene_measured_at": plan_summary.get("scene_measured_at"),
    }
    outcome: Dict[str, Any] = {
        "success": success,
        "stage_reached": stage_reached,
        "failure_stage": failure_stage,
        "failed_action_label": failed_label,
        "failure_classes": failure_classes,
        "failed_reason": failed_reason[:1200] if failed_reason else None,
        "recovery_outcome": recovery_outcome,
        "recovery_attempts": len(recovery_attempts),
        "manual_recovery": annotation_doc.get("manual_recovery"),
        "power_off_required": bool(recovery_detail.get("power_off_required")),
    }
    metrics: Dict[str, Any] = {
        "wall_s": wall_s,
        "execution_wall_s": execution_wall_s,
        "arm_segments": len(arm_actions),
        "arm_succeeded": sum(1 for a in arm_actions if a.get("state") == "succeeded"),
        "arm_failed": sum(1 for a in arm_actions if a.get("state") == "failed"),
        "hand_actions": len(hand_actions),
        "recovery_attempts": len(recovery_attempts),
        "peak_casing_c": peak_casing,
        "peak_winding_c": peak_winding,
        "j22_winding_peak_c": (
            (telemetry.get("per_joint_winding_peak_c") or {}).get(
                "right_shoulder_pitch_joint"
            )
        ),
        "j23_winding_peak_c": (
            (telemetry.get("per_joint_winding_peak_c") or {}).get(
                "right_shoulder_roll_joint"
            )
        ),
        "live_scene_samples": (telemetry.get("live_scene_max") or {}).get("count", 0),
        "live_scene_max_bottle_xy_mm": (
            telemetry.get("live_scene_max") or {}
        ).get("max_bottle_xy_mm"),
        "live_scene_max_table_angle_deg": (
            telemetry.get("live_scene_max") or {}
        ).get("max_table_angle_deg"),
        "fallback_uses": telemetry.get("fallback_uses", 0),
        "goal_tolerance_warnings": telemetry.get("goal_tolerance_warnings", 0),
        "error_codes": telemetry.get("error_codes", {}),
    }
    annotations_out = dict(annotation_doc)
    annotations_out.setdefault("notes", None)
    evidence = {
        "run_dir": _rel(run_path, ws),
        "run_manifest": _rel(run_json_path, ws),
        "events": _rel(events_path, ws) if events_path.is_file() else None,
        "live_session": _rel(live_path, ws) if live_path.is_file() else None,
        "predescent": _rel(predescent_path, ws) if predescent_path.is_file() else None,
        "plan": plan_summary.get("plan_path"),
        "scene": _rel(run_path / "scene.json", ws) if scene_doc is not None else None,
        "preview": _rel(run_path / "preview.json", ws) if preview_doc is not None else None,
        "logs": [_rel(p, ws) for p in logs],
        "manual_return_log": (
            (annotation_doc.get("manual_recovery") or {}).get("log")
            if isinstance(annotation_doc.get("manual_recovery"), Mapping)
            else None
        ),
    }
    episode: Dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "kind": EPISODE_KIND,
        "episode_id": str(run.get("run_id") or run_path.name),
        "generated_at": _iso_now(),
        "producer": PRODUCER,
        "task": task,
        "source": {
            "run_id": str(run.get("run_id") or run_path.name),
            "run_kind": run.get("kind"),
            "incident_ids": incidents,
        },
        "run": {
            "run_id": str(run.get("run_id") or run_path.name),
            "kind": run.get("kind"),
            "started_at": run.get("started_at"),
            "plan_artifact_id": run.get("plan_artifact_id"),
            "scene_artifact_id": run.get("scene_artifact_id"),
            "safety_profile": run.get("safety_profile"),
            "argv": run.get("argv"),
        },
        "environment": environment,
        "plan": plan_summary,
        "scene": scene_summary,
        "configuration": config,
        "timeline": _events_for_episode(events),
        "action_ledger": action_ledger,
        "metrics": metrics,
        "outcome": outcome,
        "recovery": recovery_block,
        "telemetry": {
            "temperature_observations": temp_observations,
            "live_scene_entries": telemetry.get("live_scene_entries") or [],
            "live_scene_max": telemetry.get("live_scene_max"),
            "target_corrections": telemetry.get("target_corrections") or [],
            "safety_stops": telemetry.get("safety_stops") or [],
            "predescent": predescent_summary,
            "approach_complete": telemetry.get("approach_complete"),
        },
        "annotations": annotations_out,
        "evidence": evidence,
        "missing": missing,
    }
    validate_episode(episode)
    return episode


def validate_episode(document: Mapping[str, Any]) -> Dict[str, Any]:
    """Validate the Episode v1 contract; return a small validation report."""
    if not isinstance(document, Mapping):
        raise EpisodeError("episode must be a JSON object")
    problems: List[str] = []
    if document.get("schema_version") != SCHEMA_VERSION:
        problems.append(
            f"schema_version must be {SCHEMA_VERSION}, got "
            f"{document.get('schema_version')!r}"
        )
    if document.get("kind") != EPISODE_KIND:
        problems.append(f"kind must be {EPISODE_KIND!r}")
    episode_id = document.get("episode_id")
    if not isinstance(episode_id, str) or not episode_id.strip():
        problems.append("episode_id must be a non-empty string")
    for key in (
        "source", "run", "environment", "plan", "scene", "configuration",
        "timeline", "action_ledger", "metrics", "outcome", "recovery",
        "telemetry", "annotations", "evidence", "missing",
    ):
        if key not in document:
            problems.append(f"missing top-level field {key!r}")
    outcome = document.get("outcome")
    if not isinstance(outcome, Mapping):
        problems.append("outcome must be an object")
    else:
        if not isinstance(outcome.get("success"), bool):
            problems.append("outcome.success must be a boolean")
        classes = outcome.get("failure_classes")
        if not isinstance(classes, list) or any(
            not isinstance(item, str) for item in classes
        ):
            problems.append("outcome.failure_classes must be a list of strings")
    metrics = document.get("metrics")
    if not isinstance(metrics, Mapping):
        problems.append("metrics must be an object")
    if not isinstance(document.get("timeline"), list):
        problems.append("timeline must be a list")
    if not isinstance(document.get("action_ledger"), list):
        problems.append("action_ledger must be a list")
    evidence = document.get("evidence")
    if not isinstance(evidence, Mapping) or not evidence.get("run_dir"):
        problems.append("evidence.run_dir is required")
    if problems:
        raise EpisodeError("; ".join(problems))
    try:
        json.dumps(document, allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise EpisodeError(f"episode is not JSON-safe: {exc}") from exc
    return {
        "valid": True,
        "episode_id": episode_id,
        "failure_classes": list(outcome.get("failure_classes") or []),
    }


def write_episode(episode: Mapping[str, Any], path: str | Path) -> Path:
    """Validate and atomically write one Episode JSON file."""
    validate_episode(episode)
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, temp_name = tempfile.mkstemp(
        prefix=target.name + ".", suffix=".tmp", dir=str(target.parent)
    )
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(episode, handle, ensure_ascii=False, indent=1, allow_nan=False)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_name, target)
    finally:
        try:
            os.unlink(temp_name)
        except OSError:
            pass
    return target


def load_episode(path: str | Path) -> Dict[str, Any]:
    document = _read_json(Path(path))
    validate_episode(document)
    return document


def summarize_episode(episode: Mapping[str, Any]) -> Dict[str, Any]:
    """Compact, index-friendly summary of one Episode."""
    outcome = episode.get("outcome") or {}
    metrics = episode.get("metrics") or {}
    plan = episode.get("plan") or {}
    evidence = episode.get("evidence") or {}
    return {
        "episode_id": episode.get("episode_id"),
        "run_id": (episode.get("source") or {}).get("run_id"),
        "generated_at": episode.get("generated_at"),
        "success": outcome.get("success"),
        "stage_reached": outcome.get("stage_reached"),
        "failure_stage": outcome.get("failure_stage"),
        "failure_classes": list(outcome.get("failure_classes") or []),
        "recovery_outcome": outcome.get("recovery_outcome"),
        "recovery_attempts": outcome.get("recovery_attempts"),
        "wall_s": metrics.get("wall_s"),
        "arm_segments": metrics.get("arm_segments"),
        "peak_winding_c": metrics.get("peak_winding_c"),
        "peak_casing_c": metrics.get("peak_casing_c"),
        "pre_grasp_height_m": plan.get("pre_grasp_height_m"),
        "plan_artifact_id": (episode.get("run") or {}).get("plan_artifact_id"),
        "incident_ids": (episode.get("source") or {}).get("incident_ids") or [],
        "episode_path": evidence.get("episode_path"),
        "logs": evidence.get("logs") or [],
        "run_dir": evidence.get("run_dir"),
    }


def build_index(
    episodes_dir: str | Path = "log/episodes",
    *,
    out_path: Optional[str | Path] = None,
    workspace: str | Path = WS,
) -> Dict[str, Any]:
    """Rebuild ``index.json`` from all Episode JSON files in a directory."""
    ws = Path(workspace).resolve()
    root = Path(episodes_dir)
    if not root.is_absolute():
        root = (ws / root).resolve()
    entries: List[Dict[str, Any]] = []
    if root.is_dir():
        for path in sorted(root.glob("*.json")):
            if path.name == "index.json":
                continue
            try:
                episode = load_episode(path)
            except (OSError, ValueError, json.JSONDecodeError):
                continue
            summary = summarize_episode(episode)
            summary["episode_path"] = _rel(path, ws)
            entries.append(summary)
    entries.sort(key=lambda item: str(item.get("episode_id") or ""))
    classes: Counter[str] = Counter()
    for entry in entries:
        classes.update(entry.get("failure_classes") or [])
    index = {
        "schema_version": SCHEMA_VERSION,
        "kind": "rsi_episode_index",
        "generated_at": _iso_now(),
        "episodes_dir": _rel(root, ws),
        "count": len(entries),
        "success_count": sum(1 for e in entries if e.get("success")),
        "failure_class_counts": dict(sorted(classes.items())),
        "entries": entries,
    }
    target = Path(out_path) if out_path is not None else root / "index.json"
    if not target.is_absolute():
        target = (ws / target).resolve()
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(index, ensure_ascii=False, indent=1, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    return index
