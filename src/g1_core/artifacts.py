"""Versioned artifact helpers for plans, scenes and previews.

The files under ``tools/fixtures`` are exchanged between shell scripts,
planners, executors and the agent.  They used to be informal JSON documents.
This module makes that boundary explicit without invalidating existing
fixtures: old documents are accepted, new documents carry a schema version,
kind and content-derived ``artifact_id``.  Any edit after the fact changes
the id, so a stale or hand-edited plan is detectable.

The id is the SHA-256 of the canonical JSON document with the top-level
``artifact_id`` field removed.  It therefore binds the plan to its embedded
scene, start state, target and safety profile.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import subprocess
import tempfile
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any, Optional

from .safety_profile import (
    DEFAULT_SAFETY_PROFILE,
    SafetyProfile,
    SafetyProfileError,
    verify_profile_descriptor,
)

SCHEMA_VERSION = 1
PLAN_KINDS = frozenset({"staged_plan", "return_plan", "grasp_plan"})


class ArtifactError(ValueError):
    """An artifact is malformed, edited, or incompatible with current policy."""


def canonical_json(document: Mapping[str, Any]) -> str:
    """Stable JSON text used for content hashes (never for pretty printing)."""
    try:
        return json.dumps(
            document, sort_keys=True, separators=(",", ":"),
            ensure_ascii=False, allow_nan=False,
        )
    except (TypeError, ValueError) as exc:
        raise ArtifactError(f"document is not canonical JSON: {exc}") from exc


def content_sha256(document: Mapping[str, Any]) -> str:
    return hashlib.sha256(canonical_json(document).encode("utf-8")).hexdigest()


def file_sha256(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def artifact_id(document: Mapping[str, Any]) -> str:
    """Content hash of an artifact, excluding the id field itself."""
    if not isinstance(document, Mapping):
        raise ArtifactError("artifact must be a JSON object")
    body = dict(document)
    body.pop("artifact_id", None)
    return content_sha256(body)


def git_revision(workspace: str | Path) -> dict[str, Any]:
    """Best-effort code provenance for plans and run manifests.

    A missing git or a source export is not an error: provenance simply
    reports that it could not be determined.  Callers must not make safety
    decisions from this helper; it is an audit aid.
    """
    root = Path(workspace)
    result: dict[str, Any] = {"root": str(root)}
    try:
        completed = subprocess.run(
            ["git", "-C", str(root), "rev-parse", "HEAD"],
            check=False, capture_output=True, text=True, timeout=2.0,
        )
        if completed.returncode == 0 and completed.stdout.strip():
            result["commit"] = completed.stdout.strip()
            dirty = subprocess.run(
                ["git", "-C", str(root), "status", "--porcelain",
                 "--untracked-files=no"],
                check=False, capture_output=True, text=True, timeout=2.0,
            )
            if dirty.returncode == 0:
                result["dirty"] = bool(dirty.stdout.strip())
        else:
            result["commit"] = None
    except (OSError, subprocess.SubprocessError):
        result["commit"] = None
    return result


def annotate_artifact(
    document: Mapping[str, Any],
    *,
    kind: str,
    producer: Optional[str] = None,
    safety_profile: Optional[SafetyProfile] = None,
    provenance: Optional[Mapping[str, Any]] = None,
) -> dict[str, Any]:
    """Return a deep copy annotated with schema, kind and content id."""
    if not isinstance(document, Mapping):
        raise ArtifactError("artifact must be a JSON object")
    out = copy.deepcopy(dict(document))
    out["schema_version"] = SCHEMA_VERSION
    out["kind"] = str(kind)
    if producer is not None:
        out["producer"] = str(producer)
    if safety_profile is not None:
        out["safety_profile"] = safety_profile.descriptor()
    if provenance is not None:
        out["provenance"] = copy.deepcopy(dict(provenance))
    out.pop("artifact_id", None)
    out["artifact_id"] = content_sha256(out)
    return out


def verify_artifact(
    document: Mapping[str, Any],
    *,
    expected_kind: Optional[str] = None,
    check_profile: bool = True,
) -> dict[str, Any]:
    """Verify schema/kind/id/profile; old schema-less documents pass.

    Returning a summary instead of only raising makes it easy for preflight to
    print what it verified.  ``has_artifact_id`` distinguishes a verified new
    artifact from a legacy document.
    """
    if not isinstance(document, Mapping):
        raise ArtifactError("artifact must be a JSON object")
    version = document.get("schema_version")
    if version is not None and version != SCHEMA_VERSION:
        raise ArtifactError(
            f"unsupported artifact schema_version {version!r}; "
            f"expected {SCHEMA_VERSION}"
        )
    recorded_kind = document.get("kind")
    if expected_kind is not None and recorded_kind is not None:
        if expected_kind in PLAN_KINDS and recorded_kind not in PLAN_KINDS:
            raise ArtifactError(
                f"artifact kind {recorded_kind!r} is not a plan kind"
            )
        if recorded_kind != expected_kind:
            raise ArtifactError(
                f"artifact kind is {recorded_kind!r}, expected {expected_kind!r}"
            )
    recorded_id = document.get("artifact_id")
    if recorded_id is not None:
        actual_id = artifact_id(document)
        if recorded_id != actual_id:
            raise ArtifactError(
                "artifact content does not match its recorded artifact_id; "
                "it was edited after generation"
            )
    if check_profile and "safety_profile" in document:
        try:
            verify_profile_descriptor(
                document["safety_profile"], DEFAULT_SAFETY_PROFILE
            )
        except SafetyProfileError as exc:
            raise ArtifactError(str(exc)) from exc
    return {
        "schema_version": version,
        "kind": recorded_kind,
        "artifact_id": recorded_id,
        "has_artifact_id": recorded_id is not None,
        "has_safety_profile": "safety_profile" in document,
    }


def _validate_vector(value: Any, length: int, label: str) -> None:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise ArtifactError(f"{label} is not a list")
    if len(value) != length:
        raise ArtifactError(f"{label} has {len(value)} entries, expected {length}")
    for index, entry in enumerate(value):
        if isinstance(entry, bool) or not isinstance(entry, (int, float)):
            raise ArtifactError(f"{label}[{index}] is not a number")
        if not math.isfinite(float(entry)):
            raise ArtifactError(f"{label}[{index}] is not finite")


def _validate_points(points: Any, joint_count: int, label: str) -> None:
    if not isinstance(points, Sequence) or isinstance(points, (str, bytes)):
        raise ArtifactError(f"{label} points is not a list")
    if len(points) < 2:
        raise ArtifactError(f"{label} needs at least two points")
    previous_t: Optional[float] = None
    for index, point in enumerate(points):
        if not isinstance(point, Mapping):
            raise ArtifactError(f"{label} point {index} is not an object")
        t = point.get("t")
        if isinstance(t, bool) or not isinstance(t, (int, float)):
            raise ArtifactError(f"{label} point {index} has no numeric t")
        t = float(t)
        if not math.isfinite(t):
            raise ArtifactError(f"{label} point {index} has non-finite t")
        if previous_t is not None and t <= previous_t:
            raise ArtifactError(f"{label} timestamps are not strictly increasing")
        previous_t = t
        _validate_vector(
            point.get("q"), joint_count, f"{label} point {index} q"
        )


def validate_plan_document(
    document: Mapping[str, Any],
    *,
    require_schema: bool = False,
    check_profile: bool = True,
) -> dict[str, Any]:
    """Structural validation shared by every staged-plan consumer.

    This checks the invariants needed to execute a saved plan safely; it does
    not replace the MoveIt/geometry checks.  Existing plans predate
    ``schema_version`` and remain loadable unless ``require_schema`` is set.
    """
    summary = verify_artifact(
        document, expected_kind=document.get("kind"), check_profile=check_profile
    )
    if require_schema and document.get("schema_version") is None:
        raise ArtifactError("artifact has no schema_version")
    joint_names = document.get("joint_names")
    if (
        not isinstance(joint_names, Sequence)
        or isinstance(joint_names, (str, bytes))
        or not joint_names
    ):
        raise ArtifactError("plan has no joint_names list")
    if not all(isinstance(name, str) and name for name in joint_names):
        raise ArtifactError("plan joint_names must be non-empty strings")
    if len(set(joint_names)) != len(joint_names):
        raise ArtifactError("plan joint_names contains duplicates")

    stages = document.get("stages")
    if (
        not isinstance(stages, Sequence)
        or isinstance(stages, (str, bytes))
        or not stages
    ):
        raise ArtifactError("plan has no stages list")
    stage_names: set[str] = set()
    for stage_index, stage in enumerate(stages):
        if not isinstance(stage, Mapping):
            raise ArtifactError(f"stage {stage_index} is not an object")
        name = stage.get("name")
        if not isinstance(name, str) or not name:
            raise ArtifactError(f"stage {stage_index} has no name")
        if name in stage_names:
            raise ArtifactError(f"duplicate stage name {name!r}")
        stage_names.add(name)
        segments = stage.get("segments")
        if (
            not isinstance(segments, Sequence)
            or isinstance(segments, (str, bytes))
            or not segments
        ):
            raise ArtifactError(f"stage {name!r} has no segments")
        for segment_index, segment in enumerate(segments):
            if not isinstance(segment, Mapping):
                raise ArtifactError(
                    f"stage {name!r} segment {segment_index} is not an object"
                )
            _validate_points(
                segment.get("points"), len(joint_names),
                f"stage {name!r} segment {segment_index}",
            )
        if "points" in stage:
            _validate_points(
                stage["points"], len(joint_names), f"stage {name!r}"
            )

    hand_actions = document.get("hand_actions", [])
    if not isinstance(hand_actions, Sequence) or isinstance(hand_actions, (str, bytes)):
        raise ArtifactError("hand_actions must be a list")
    for index, action in enumerate(hand_actions):
        if not isinstance(action, Mapping):
            raise ArtifactError(f"hand action {index} is not an object")
        if action.get("after") not in stage_names:
            raise ArtifactError(
                f"hand action {index} references unknown stage "
                f"{action.get('after')!r}"
            )
        if action.get("side") not in ("left", "right"):
            raise ArtifactError(f"hand action {index} has invalid side")
        if action.get("action") not in ("open", "close"):
            raise ArtifactError(f"hand action {index} has invalid action")

    start = document.get("start_state")
    if start is not None:
        if not isinstance(start, Mapping):
            raise ArtifactError("start_state must be an object")
        names = start.get("joint_names")
        positions = start.get("positions")
        if not isinstance(names, Sequence) or isinstance(names, (str, bytes)):
            raise ArtifactError("start_state joint_names must be a list")
        if not all(isinstance(name, str) and name for name in names):
            raise ArtifactError("start_state joint_names must be strings")
        if len(set(names)) != len(names):
            raise ArtifactError("start_state joint_names contains duplicates")
        _validate_vector(
            positions, len(names), "start_state positions"
        )
    summary["joint_count"] = len(joint_names)
    summary["stage_count"] = len(stages)
    return summary


def validate_scene_document(document: Mapping[str, Any]) -> None:
    """Validate the shared table/bottle measurement consumed by the planners."""
    if not isinstance(document, Mapping):
        raise ArtifactError("scene must be a JSON object")
    table = document.get("table")
    bottle = document.get("bottle")
    if not isinstance(table, Mapping):
        raise ArtifactError("scene has no table object")
    if not isinstance(bottle, Mapping):
        raise ArtifactError("scene has no bottle object")
    normal = table.get("plane_normal")
    _validate_vector(normal, 3, "table.plane_normal")
    if abs(float(normal[2])) < 1e-6:
        raise ArtifactError("table.plane_normal is horizontal")
    offset = table.get("plane_offset")
    if isinstance(offset, bool) or not isinstance(offset, (int, float)):
        raise ArtifactError("table.plane_offset is not numeric")
    if not math.isfinite(float(offset)):
        raise ArtifactError("table.plane_offset is not finite")
    for key in ("x_min", "x_max", "y_min", "y_max"):
        value = table.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ArtifactError(f"table.{key} is not numeric")
        if not math.isfinite(float(value)):
            raise ArtifactError(f"table.{key} is not finite")
    if float(table["x_max"]) <= float(table["x_min"]):
        raise ArtifactError("table x range is empty")
    if float(table["y_max"]) <= float(table["y_min"]):
        raise ArtifactError("table y range is empty")
    _validate_vector(bottle.get("axis_base_xy"), 2, "bottle.axis_base_xy")
    radius = bottle.get("body_radius_m")
    if isinstance(radius, bool) or not isinstance(radius, (int, float)):
        raise ArtifactError("bottle.body_radius_m is not numeric")
    if not math.isfinite(float(radius)) or float(radius) <= 0.0:
        raise ArtifactError("bottle.body_radius_m must be finite and > 0")


def write_json_atomic(path: str | Path, document: Any) -> None:
    """Write JSON via a temporary file in the same directory, then rename."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    try:
        text = json.dumps(document, indent=1, allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ArtifactError(f"cannot serialize JSON: {exc}") from exc
    fd, temporary = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=str(target.parent)
    )
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(text)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, target)
    finally:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass
