"""Failure/stage taxonomy and configuration extraction for RSI episodes.

Pure Python; no ROS, no robot access.  The taxonomy is intentionally
conservative: it labels what the recorded evidence says, and leaves
``unknown`` / ``other`` when the evidence is ambiguous.  Labels are an
indexing aid for diagnosis, not a safety decision.
"""

from __future__ import annotations

import re
from collections.abc import Mapping, Sequence
from typing import Any, Dict, List, Tuple

SCHEMA_VERSION = 1

# Ordered from most specific to most generic.  The first matching pattern
# contributes its class; related classes can also be added by dedicated rules.
FAILURE_PATTERNS: Tuple[Tuple[str, str], ...] = (
    (r"motion guard \(live_scene\)", "motion_guard_live_scene"),
    (r"bottle cent(?:re|er) differs|bottle[- ]centre outlier", "perception_outlier"),
    (r"orange[- ]cap|orange cap|anchor fell back|body_known_radius|"
     r"body-fit centre is not trusted|anchor occlusion", "perception_anchor"),
    (r"live scene.*(?:unreachable|timed? ?out|error|stale)|"
     r"live scene service", "perception_service"),
    (r"table (?:height|offset|edge|guard)|table.*differs|table.*collision|"
     r"table guard", "table_guard"),
    (r"torque estimate", "motion_guard_torque"),
    (r"tracking error|tracking .*exceed", "motion_guard_tracking"),
    (r"speed .*exceed|measured .*speed", "motion_guard_speed"),
    (r"temperature|winding|overheat", "thermal"),
    (r"hand state stale|/lowstate.*stale|state stale|no /lowstate", "sensor_stale"),
    (r"error_code\s*=\s*-5|GOAL_TOLERANCE_VIOLATED", "controller_goal_tolerance"),
    (r"error_code\s*=\s*-2|plan_kinematic_path|planning failed|"
     r"ompl.*fail", "planning_failed"),
    (r"error_code\s*=\s*-[0-9]+", "controller_action_failed"),
    (r"hand.*(?:fail|stall|not open|not closed|jam)", "hand_failure"),
    (r"service (?:unavailable|timeout)|timed out|unreachable", "service_unavailable"),
)

WARNING_JOINT_RE = re.compile(
    r"(?P<joint>(?:left|right)_[a-z0-9_]+_joint)\s*\(index\s+(?P<index>\d+)\)\s+"
    r"(?P<channel>casing|winding)\s+temperature\s+(?P<temp>\d+(?:\.\d+)?)\s*C"
)

STAGE_ORDER = (
    "startup",
    "approach",
    "q_pre",
    "hand_open",
    "descent",
    "grasp_close",
    "complete",
)

CONFIG_FLAGS_WITH_VALUE = {
    "--handover-rest-tolerance",
    "--live-table-angle-tol-deg",
    "--live-scene-anchor-grace-s",
    "--checkpoint-tolerance",
    "--live-scene-anchor-retries",
    "--live-scene-anchor-retry-delay-s",
    "--open-settle-s",
    "--arm-casing-temperature-warn",
    "--arm-casing-temperature-stop",
    "--arm-winding-temperature-warn",
    "--arm-winding-temperature-stop",
    "--arm-temperature-warn",
    "--arm-temperature-stop",
    "--scene-max-age-s",
    "--recovery-timeout",
    "--live-timeout",
    "--post-run-hold-s",
}


def classify_failure_text(text: str | None) -> List[str]:
    """Return failure classes found in one free-text error/reason."""
    if not text:
        return []
    lowered = str(text).lower()
    classes: List[str] = []
    for pattern, cls in FAILURE_PATTERNS:
        if re.search(pattern, lowered) and cls not in classes:
            classes.append(cls)
    return classes


def classify_recovery(
    recovery_outcome: str | None,
    recovery_warnings: Sequence[str] = (),
    annotations: Mapping[str, Any] | None = None,
) -> List[str]:
    """Add classes implied by the failure-recovery outcome."""
    classes: List[str] = []
    outcome = str(recovery_outcome or "")
    if outcome == "left_engaged":
        classes.append("recovery_failed")
    elif outcome in ("stack_stopped", "stack_stop_failed"):
        classes.append("recovery_stopped_stack")
    for warning in recovery_warnings:
        if (
            "winding temperature" in str(warning)
            or "casing temperature" in str(warning)
        ):
            if "recovery_thermal_warning" not in classes:
                classes.append("recovery_thermal_warning")
            break
    if isinstance(annotations, Mapping):
        for item in annotations.get("failure_classes") or []:
            text = str(item)
            if text and text not in classes:
                classes.append(text)
    return classes


def _label_to_stage(label: str, kind: str | None = None) -> str:
    text = str(label or "").lower()
    if "descent" in text:
        return "descent"
    if "q_pre" in text or "pre-grasp" in text or "pre_grasp" in text:
        return "q_pre"
    if "approach" in text or "checkpoint" in text:
        return "approach"
    if "hand" in text:
        if "close" in text or "grasp" in text:
            return "grasp_close"
        if "open" in text:
            return "hand_open"
    if kind == "hand":
        return "hand_open"
    return "startup"


def classify_stage(
    actions: Sequence[Mapping[str, Any]],
    *,
    failed_reason: str | None = None,
    success: bool = False,
) -> Tuple[str, str | None, str | None]:
    """Return ``(stage_reached, failure_stage, failed_action_label)``.

    ``stage_reached`` is the last stage with a successful action; a failed
    action appears only in ``failure_stage``.
    """
    reached = "startup"
    failure_stage: str | None = None
    failed_label: str | None = None
    for action in actions or ():
        if not isinstance(action, Mapping):
            continue
        label = str(action.get("label") or "")
        kind = action.get("kind")
        state = str(action.get("state") or "").lower()
        stage = _label_to_stage(label, str(kind) if kind is not None else None)
        if state == "succeeded":
            if stage in STAGE_ORDER and STAGE_ORDER.index(stage) > STAGE_ORDER.index(reached):
                reached = stage
        elif state in ("failed", "aborted", "cancelled", "error"):
            failure_stage = stage
            failed_label = label
    if failure_stage is None and failed_reason:
        if "hand" in str(failed_reason).lower() and "open" in str(failed_reason).lower():
            failure_stage = "hand_open"
        elif "descent" in str(failed_reason).lower():
            failure_stage = "descent"
        elif "q_pre" in str(failed_reason).lower():
            failure_stage = "q_pre"
        elif "approach" in str(failed_reason).lower():
            failure_stage = "approach"
        else:
            failure_stage = "startup"
    if success:
        reached = "complete" if not actions else "grasp_close"
        failure_stage = None
    return reached, failure_stage, failed_label


def extract_config(argv: Sequence[str]) -> Dict[str, Any]:
    """Extract recognised CLI flags from ``run.json``'s argv (best effort)."""
    config: Dict[str, Any] = {}
    args = [str(v) for v in (argv or ())]
    index = 0
    while index < len(args):
        token = args[index]
        if token.startswith("--"):
            key = token[2:].replace("-", "_")
            if "=" in key:
                name, value = key.split("=", 1)
                config[name] = _coerce(value)
                index += 1
                continue
            if index + 1 < len(args) and args[index + 1] and not args[index + 1].startswith("--"):
                if token in CONFIG_FLAGS_WITH_VALUE or _looks_numeric(args[index + 1]):
                    config[key] = _coerce(args[index + 1])
                    index += 2
                    continue
            config[key] = True
        index += 1
    return config


def _coerce(value: str) -> Any:
    try:
        if value.lower() in ("true", "false"):
            return value.lower() == "true"
        if "." in value or "e" in value.lower():
            return float(value)
        return int(value)
    except ValueError:
        return value


def _looks_numeric(value: str) -> bool:
    try:
        float(value)
        return True
    except ValueError:
        return False
