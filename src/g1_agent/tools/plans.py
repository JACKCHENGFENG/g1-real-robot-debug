"""Read-only inspection of saved MoveIt plans."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping

from g1_core.world import WorldProvider, WorldSnapshot

from ..world.joints import BODY_JOINT_NAMES
from .base import (
    Tool,
    ToolArgumentError,
    ToolRisk,
    ToolSpec,
    object_schema,
)

DEFAULT_PLAN = "moveit_plan_staged.json"
_PLAN_PATH_SCHEMA = {
    "type": "string",
    "description": (
        "JSON filename relative to tools/fixtures; defaults to "
        f"{DEFAULT_PLAN!r}."
    ),
}


def _resolve_plan(fixtures_dir: Path, path_value: str | None) -> Path:
    root = fixtures_dir.expanduser().resolve()
    name = path_value or DEFAULT_PLAN
    candidate_path = Path(name)
    if candidate_path.is_absolute():
        raise ToolArgumentError("plan path must be relative to tools/fixtures")
    candidate = (root / candidate_path).resolve()
    try:
        candidate.relative_to(root)
    except ValueError as exc:
        raise ToolArgumentError("plan path must stay inside tools/fixtures") from exc
    if candidate.suffix.lower() != ".json":
        raise ToolArgumentError("plan file must be a .json file")
    if not candidate.is_file():
        raise FileNotFoundError(f"plan not found: {candidate}")
    return candidate


def _load_plan(fixtures_dir: Path, path_value: str | None) -> tuple[Path, dict[str, Any]]:
    path = _resolve_plan(fixtures_dir, path_value)
    import json

    from g1_core.artifacts import ArtifactError, validate_plan_document

    document = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(document, dict):
        raise ValueError(f"{path} must contain a JSON object")
    try:
        validate_plan_document(document)
    except ArtifactError as exc:
        raise ValueError(f"{path} failed artifact verification: {exc}") from exc
    return path, document


def _summarize_stage(stage: Mapping[str, Any]) -> dict[str, Any]:
    segments = stage.get("segments") or []
    return {
        "name": stage.get("name"),
        "kind": stage.get("kind"),
        "hand": stage.get("hand"),
        "points": len(stage.get("points") or []),
        "segments": [
            {
                "name": segment.get("name"),
                "duration_s": segment.get("duration_s"),
                "points": len(segment.get("points") or []),
                "validation": segment.get("validation"),
            }
            for segment in segments
            if isinstance(segment, Mapping)
        ],
        "validation": stage.get("validation"),
    }


def _plan_summary(path: Path, document: Mapping[str, Any]) -> dict[str, Any]:
    start_state = document.get("start_state") if isinstance(document.get("start_state"), Mapping) else {}
    stages = document.get("stages") if isinstance(document.get("stages"), list) else []
    return {
        "path": path.name,
        "schema_version": document.get("schema_version"),
        "kind": document.get("kind"),
        "artifact_id": document.get("artifact_id"),
        "created_at": document.get("created_at"),
        "method": document.get("method"),
        "target": document.get("target"),
        "hand": document.get("hand"),
        "hand_actions": document.get("hand_actions"),
        "joint_count": len(document.get("joint_names") or []),
        "stage_count": len(stages),
        "stages": [
            _summarize_stage(stage) for stage in stages if isinstance(stage, Mapping)
        ],
        "start_state": {
            "joint_count": len(start_state.get("joint_names") or []),
            "checked_valid_in_moveit": start_state.get("checked_valid_in_moveit"),
        },
        "validation": document.get("validation"),
    }


def build_read_plan_tool(fixtures_dir: str | Path) -> Tool:
    fixtures_path = Path(fixtures_dir).expanduser().resolve()

    def handler(arguments, _context):
        path, document = _load_plan(fixtures_path, arguments.get("path"))
        return _plan_summary(path, document)

    return Tool(
        spec=ToolSpec(
            name="read_staged_plan",
            description=(
                "Read a saved staged plan from tools/fixtures and return its "
                "metadata, target, stages and start-state fingerprint count. "
                "Read-only; never executes the plan."
            ),
            input_schema=object_schema({"path": _PLAN_PATH_SCHEMA}),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )


def _current_joints(snapshot: WorldSnapshot) -> dict[str, float]:
    pose = snapshot.observations.get("pose")
    hands = snapshot.observations.get("hands")
    if pose is None or not isinstance(pose.data, Mapping):
        raise RuntimeError(f"pose snapshot unavailable: {pose.error if pose else 'missing'}")
    if hands is None or not isinstance(hands.data, Mapping):
        raise RuntimeError(f"hand snapshot unavailable: {hands.error if hands else 'missing'}")

    q = pose.data.get("q")
    if not isinstance(q, list) or len(q) != len(BODY_JOINT_NAMES):
        raise RuntimeError(
            f"current_pose.json must contain {len(BODY_JOINT_NAMES)} body angles"
        )
    current = {name: float(value) for name, value in zip(BODY_JOINT_NAMES, q)}

    fingers = hands.data.get("fingers")
    if not isinstance(fingers, list) or not fingers:
        raise RuntimeError("current_hands.json has no finger-name list")
    for side in ("left", "right"):
        values = hands.data.get(side)
        if not isinstance(values, list) or len(values) != len(fingers):
            raise RuntimeError(f"current_hands.json has an incomplete {side} hand")
        for finger, value in zip(fingers, values):
            current[f"{side}_hand_{finger}_joint"] = float(value)
    return current


def build_check_plan_start_state_tool(
    world: WorldProvider,
    fixtures_dir: str | Path,
    *,
    tolerance_rad: float = 0.05,
) -> Tool:
    fixtures_path = Path(fixtures_dir).expanduser().resolve()

    def handler(arguments, _context):
        path, document = _load_plan(fixtures_path, arguments.get("path"))
        start_state = document.get("start_state")
        if not isinstance(start_state, Mapping):
            raise ValueError(f"{path.name} has no start_state mapping")
        names = start_state.get("joint_names")
        positions = start_state.get("positions")
        if not isinstance(names, list) or not isinstance(positions, list):
            raise ValueError(f"{path.name} start_state has no joint_names/positions")
        if len(names) != len(positions):
            raise ValueError(f"{path.name} start_state names/positions differ in length")

        snapshot = world.snapshot()
        current = _current_joints(snapshot)
        missing = [name for name in names if name not in current]
        deviations = [
            (abs(current[name] - float(position)), name)
            for name, position in zip(names, positions)
            if name in current
        ]
        if not deviations:
            raise RuntimeError("no plan start-state joint could be compared with the snapshot")
        max_delta, worst_joint = max(deviations, key=lambda item: item[0])
        over_tolerance = sorted(
            (
                {"joint": name, "delta_rad": round(delta, 6)}
                for delta, name in deviations
                if delta > tolerance_rad
            ),
            key=lambda item: item["delta_rad"],
            reverse=True,
        )
        pose = snapshot.observations["pose"]
        hands = snapshot.observations["hands"]
        return {
            "plan": path.name,
            "created_at": document.get("created_at"),
            "basis": "timestamped fixture snapshot, not live /lowstate",
            "live": False,
            "pose_timestamp": pose.timestamp,
            "pose_age_s": pose.age_s,
            "hands_timestamp": hands.timestamp,
            "hands_age_s": hands.age_s,
            "stale_observations": snapshot.stale_observations,
            "tolerance_rad": tolerance_rad,
            "joints_compared": len(deviations),
            "missing_joints": missing,
            "max_delta_rad": round(max_delta, 6),
            "worst_joint": worst_joint,
            "within_tolerance": max_delta <= tolerance_rad,
            "over_tolerance": over_tolerance,
            "note": (
                "Advisory check against fixtures. Live preflight and MoveIt "
                "state validity remain authoritative."
            ),
        }

    return Tool(
        spec=ToolSpec(
            name="check_plan_start_state",
            description=(
                "Compare a saved plan's full start_state with the fixture-backed "
                "pose and hand snapshot. Returns max deviation and stale markers. "
                "Read-only and not a substitute for live preflight."
            ),
            input_schema=object_schema({"path": _PLAN_PATH_SCHEMA}),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )
