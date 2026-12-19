"""Versioned PolicyBundle schema for P1 (bounded RSI).

A PolicyBundle describes the **mutable task policy** around the frozen
``SafetyProfile``.  It can only set parameters inside hard-coded, conservative
bounds; it cannot loosen the safety profile, kp/kd, joint limits, the single
``/arm_sdk`` owner or the approval gate.  The bundle is data, not code.

P1 stays offline: load/validate/diff/propose/map-to-CLI-flags only.  Applying a
bundle to a real run requires explicit operator confirmation and is wired
separately in the execution gateway.
"""

from __future__ import annotations

import copy
import hashlib
import json
import re
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

WS = Path(__file__).resolve().parents[2]
SCHEMA_VERSION = 1
KIND = "grasp_policy"
POLICY_DIR = Path("policies") / "grasp"

try:
    from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE
except Exception:  # pragma: no cover - allows pure import without src on path
    DEFAULT_SAFETY_PROFILE = None

# Numeric bounds are deliberately narrower than the CLI's independent
# overrides: a policy bundle must not become a back door to relaxing safety.
# ``mutable_surface`` only contains parameters already exposed as operator
# overrides in tools/grasp_session.py + tools/failure_recovery.py.
POLICY_BOUNDS: Dict[str, Tuple[float, float]] = {
    "grasp.pre_grasp_height_m": (0.18, 0.25),
    "grasp.approach_table_top_margin_m": (0.15, 0.20),
    "grasp.checkpoint_tolerance_rad": (0.05, 0.08),
    "grasp.live_table_angle_tol_deg": (2.0, 4.0),
    "perception.live_scene_anchor_grace_s": (0.0, 20.0),
    "perception.live_scene_anchor_retries": (0, 4),
    "perception.live_scene_anchor_retry_delay_s": (0.0, 2.0),
    "perception.open_settle_s": (0.0, 1.0),
    "recovery.return_attempts": (1, 3),
    "recovery.return_retry_delay_s": (0.0, 2.0),
}
POLICY_BOOL_FIELDS = {
    "grasp.live_target_correction",
    "grasp.direct_approach",
}
POLICY_INT_FIELDS = {
    "perception.live_scene_anchor_retries",
    "recovery.return_attempts",
}
POLICY_ALLOWED_SECTIONS = {
    "grasp": {
        "pre_grasp_height_m", "approach_table_top_margin_m",
        "checkpoint_tolerance_rad", "live_table_angle_tol_deg",
        "live_target_correction", "direct_approach",
    },
    "perception": {
        "live_scene_anchor_grace_s", "live_scene_anchor_retries",
        "live_scene_anchor_retry_delay_s", "open_settle_s",
    },
    "recovery": {"return_attempts", "return_retry_delay_s"},
}
_POLICY_ID_RE = re.compile(r"^[a-z][a-z0-9_.-]{2,79}$")


class PolicyError(ValueError):
    """Raised when a PolicyBundle is malformed, stale or out of bounds."""


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def current_safety_sha() -> str:
    if DEFAULT_SAFETY_PROFILE is None:
        raise PolicyError("g1_core.safety_profile is unavailable")
    return DEFAULT_SAFETY_PROFILE.sha256()


def canonical_policy_json(document: Mapping[str, Any]) -> str:
    return json.dumps(
        document, sort_keys=True, separators=(",", ":"), ensure_ascii=False,
        allow_nan=False,
    )


def policy_hash(document: Mapping[str, Any]) -> str:
    """Content hash of the bundle (excluding provenance/derived hash)."""
    payload = copy.deepcopy(dict(document))
    payload.pop("policy_hash", None)
    payload.pop("derived_from_policy_hash", None)
    payload.pop("provenance", None)
    return hashlib.sha256(
        canonical_policy_json(payload).encode("utf-8")
    ).hexdigest()


def default_policy_document() -> Dict[str, Any]:
    """Baseline policy matching the pre-P1 CLI defaults / I-45 preparation."""
    return {
        "schema_version": SCHEMA_VERSION,
        "kind": KIND,
        "policy_id": "grasp.baseline.v0",
        "version": 0,
        "parent_policy_id": None,
        "description": (
            "Baseline task policy: conservative defaults before any I-45 "
            "override (anchor grace off, checkpoint tolerance 0.05, "
            "table-angle tolerance 2 deg, target correction off)."
        ),
        "safety_profile_sha256": current_safety_sha(),
        "mutable_surface": {
            "grasp": {
                "pre_grasp_height_m": 0.25,
                "approach_table_top_margin_m": 0.20,
                "checkpoint_tolerance_rad": 0.05,
                "live_table_angle_tol_deg": 2.0,
                "live_target_correction": False,
                "direct_approach": False,
            },
            "perception": {
                "live_scene_anchor_grace_s": 0.0,
                "live_scene_anchor_retries": 2,
                "live_scene_anchor_retry_delay_s": 0.4,
                "open_settle_s": 0.5,
            },
            "recovery": {
                "return_attempts": 2,
                "return_retry_delay_s": 0.5,
            },
        },
        "evidence": {
            "notes": "Defaults mirror tools/grasp_session.py and "
                     "run_live_grasp defaults; no candidate evidence yet.",
        },
        "provenance": {"created_at": _now(), "author": "g1_rsi.policy"},
    }


def _lookup(surface: Mapping[str, Any], path: str) -> Any:
    section, field = path.split(".", 1)
    section_doc = surface.get(section)
    if not isinstance(section_doc, Mapping):
        raise PolicyError(f"missing policy section {section!r}")
    if field not in section_doc:
        raise PolicyError(f"missing policy field {path!r}")
    return section_doc[field]


def _validate_field(path: str, value: Any) -> None:
    if path in POLICY_BOOL_FIELDS:
        if not isinstance(value, bool):
            raise PolicyError(f"{path} must be a boolean, got {value!r}")
        return
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PolicyError(f"{path} must be a number, got {value!r}")
    number = float(value)
    if number != number or number in (float("inf"), float("-inf")):
        raise PolicyError(f"{path} must be finite, got {value!r}")
    low, high = POLICY_BOUNDS[path]
    if number < low - 1e-9 or number > high + 1e-9:
        raise PolicyError(
            f"{path}={value!r} is outside the allowed policy range "
            f"[{low:g}, {high:g}]"
        )
    if path in POLICY_INT_FIELDS and int(number) != number:
        raise PolicyError(f"{path} must be an integer, got {value!r}")


def validate_policy(
    document: Mapping[str, Any],
    *,
    current_safety_sha256: Optional[str] = None,
) -> Dict[str, Any]:
    """Validate a PolicyBundle against schema + hard bounds + safety hash."""
    if not isinstance(document, Mapping):
        raise PolicyError("policy bundle must be a JSON/YAML object")
    if document.get("schema_version") != SCHEMA_VERSION:
        raise PolicyError(
            f"schema_version must be {SCHEMA_VERSION}, got "
            f"{document.get('schema_version')!r}"
        )
    if document.get("kind") != KIND:
        raise PolicyError(f"kind must be {KIND!r}")
    policy_id = document.get("policy_id")
    if not isinstance(policy_id, str) or not _POLICY_ID_RE.match(policy_id):
        raise PolicyError(
            f"policy_id must match {_POLICY_ID_RE.pattern!r}, got {policy_id!r}"
        )
    version = document.get("version")
    if isinstance(version, bool) or not isinstance(version, int) or version < 0:
        raise PolicyError(f"version must be a non-negative integer, got {version!r}")
    parent = document.get("parent_policy_id")
    if parent is not None and (not isinstance(parent, str) or not parent):
        raise PolicyError("parent_policy_id must be null or a non-empty string")
    expected_sha = current_safety_sha256 or current_safety_sha()
    if document.get("safety_profile_sha256") != expected_sha:
        raise PolicyError(
            "safety_profile_sha256 does not match the active SafetyProfile; "
            "a policy bundle cannot be used with a different safety kernel"
        )
    if not isinstance(document.get("description"), str) or not document["description"].strip():
        raise PolicyError("description must be a non-empty string")
    surface = document.get("mutable_surface")
    if not isinstance(surface, Mapping):
        raise PolicyError("mutable_surface must be an object")
    unknown_sections = set(surface) - set(POLICY_ALLOWED_SECTIONS)
    if unknown_sections:
        raise PolicyError(
            f"unknown mutable_surface sections: {sorted(unknown_sections)}"
        )
    seen: Dict[str, Any] = {}
    for section, allowed in POLICY_ALLOWED_SECTIONS.items():
        section_doc = surface.get(section)
        if not isinstance(section_doc, Mapping):
            raise PolicyError(f"mutable_surface.{section} must be an object")
        unknown = set(section_doc) - allowed
        if unknown:
            raise PolicyError(
                f"unknown mutable_surface.{section} fields: {sorted(unknown)}"
            )
        missing = allowed - set(section_doc)
        if missing:
            raise PolicyError(
                f"missing mutable_surface.{section} fields: {sorted(missing)}"
            )
        for field in sorted(allowed):
            path = f"{section}.{field}"
            value = section_doc[field]
            _validate_field(path, value)
            if path in POLICY_INT_FIELDS:
                value = int(value)
            elif isinstance(value, (int, float)) and not isinstance(value, bool):
                value = float(value)
            seen[path] = value
    evidence = document.get("evidence")
    if evidence is not None and not isinstance(evidence, Mapping):
        raise PolicyError("evidence must be an object when present")
    provenance = document.get("provenance")
    if provenance is not None and not isinstance(provenance, Mapping):
        raise PolicyError("provenance must be an object when present")
    stored_hash = document.get("policy_hash")
    computed = policy_hash(document)
    if stored_hash is not None and stored_hash != computed:
        raise PolicyError("policy_hash does not match the bundle content")
    return {
        "valid": True,
        "policy_id": policy_id,
        "version": version,
        "policy_hash": computed,
        "safety_profile_sha256": expected_sha,
        "fields": seen,
    }


def _resolve(path: str | Path, workspace: str | Path = WS) -> Path:
    candidate = Path(path)
    return candidate if candidate.is_absolute() else (Path(workspace).resolve() / candidate)


def load_policy(
    path: str | Path,
    *,
    workspace: str | Path = WS,
    current_safety_sha256: Optional[str] = None,
) -> Dict[str, Any]:
    """Load YAML (or JSON) policy bundle and validate it."""
    resolved = _resolve(path, workspace)
    try:
        text = resolved.read_text(encoding="utf-8")
    except OSError as exc:
        raise PolicyError(f"cannot read policy bundle {path}: {exc}") from exc
    try:
        if resolved.suffix.lower() == ".json":
            document = json.loads(text)
        else:
            import yaml

            document = yaml.safe_load(text)
    except Exception as exc:
        raise PolicyError(f"cannot parse policy bundle {path}: {exc}") from exc
    if not isinstance(document, Mapping):
        raise PolicyError(f"policy bundle {path} must parse to an object")
    document = dict(document)
    validate_policy(document, current_safety_sha256=current_safety_sha256)
    return document


def dump_policy_yaml(document: Mapping[str, Any]) -> str:
    import yaml

    validate_policy(document)
    return yaml.safe_dump(
        dict(document), sort_keys=False, allow_unicode=True, default_flow_style=False
    )


def list_policies(
    *, workspace: str | Path = WS, directory: str | Path = POLICY_DIR
) -> List[Dict[str, Any]]:
    root = _resolve(directory, workspace)
    entries: List[Dict[str, Any]] = []
    if not root.is_dir():
        return entries
    for path in sorted(list(root.glob("*.yaml")) + list(root.glob("*.yml")) + list(root.glob("*.json"))):
        try:
            document = load_policy(path, workspace=workspace)
            report = validate_policy(document)
        except PolicyError as exc:
            entries.append({
                "path": str(path.relative_to(Path(workspace).resolve())) if path.is_relative_to(Path(workspace).resolve()) else str(path),
                "valid": False,
                "error": str(exc),
            })
            continue
        entries.append({
            "path": str(path.relative_to(Path(workspace).resolve())) if path.is_relative_to(Path(workspace).resolve()) else str(path),
            "valid": True,
            "policy_id": document.get("policy_id"),
            "version": document.get("version"),
            "parent_policy_id": document.get("parent_policy_id"),
            "policy_hash": report["policy_hash"],
            "description": document.get("description"),
        })
    return entries


def apply_policy_changes(
    base: Mapping[str, Any], changes: Mapping[str, Any]
) -> Dict[str, Any]:
    """Return a deep-copied bundle with dot-path ``changes`` applied."""
    if not isinstance(changes, Mapping) or not changes:
        raise PolicyError("changes must be a non-empty object of dot-path -> value")
    candidate = copy.deepcopy(dict(base))
    surface = candidate.get("mutable_surface")
    if not isinstance(surface, dict):
        raise PolicyError("base policy has no mutable_surface")
    for raw_path, value in changes.items():
        path = str(raw_path)
        if "." not in path:
            raise PolicyError(
                f"change path {path!r} must be section.field (e.g. grasp.checkpoint_tolerance_rad)"
            )
        section, field = path.split(".", 1)
        if section not in POLICY_ALLOWED_SECTIONS or field not in POLICY_ALLOWED_SECTIONS[section]:
            raise PolicyError(f"change path {path!r} is not a mutable policy field")
        _validate_field(path, value)
        if path in POLICY_INT_FIELDS:
            value = int(value)
        elif isinstance(value, (int, float)) and not isinstance(value, bool):
            value = float(value)
        surface[section][field] = value
    return candidate


def build_candidate_policy(
    base: Mapping[str, Any],
    changes: Mapping[str, Any],
    *,
    policy_id: Optional[str] = None,
    rationale: Optional[str] = None,
    evidence_episode_ids: Sequence[str] = (),
    author: str = "g1_rsi.policy",
    now: Optional[str] = None,
) -> Dict[str, Any]:
    """Create a validated child PolicyBundle from a base + bounded changes."""
    validate_policy(base)
    candidate = apply_policy_changes(base, changes)
    # The base content hash is no longer valid after changing any field; a
    # candidate's hash is (re)computed by the caller only after final edits.
    candidate.pop("policy_hash", None)
    next_version = int(base.get("version", 0)) + 1
    parent_id = str(base.get("policy_id"))
    if policy_id is None:
        suffix = re.sub(r"[^a-z0-9]+", "_", parent_id.lower()).strip("_")
        policy_id = f"grasp.candidate.{suffix}.v{next_version}"
    candidate["policy_id"] = policy_id
    candidate["version"] = next_version
    candidate["parent_policy_id"] = parent_id
    candidate["derived_from_policy_hash"] = policy_hash(base)
    if rationale:
        candidate["description"] = str(rationale)
    evidence = dict(candidate.get("evidence") or {})
    if evidence_episode_ids:
        evidence["episode_ids"] = list(dict.fromkeys(str(v) for v in evidence_episode_ids))
    if rationale:
        evidence["rationale"] = str(rationale)
    candidate["evidence"] = evidence
    candidate["provenance"] = {
        "created_at": now or _now(),
        "author": author,
        "base_policy_id": parent_id,
        "base_policy_hash": policy_hash(base),
    }
    validate_policy(candidate)
    return candidate


def diff_policies(
    base: Mapping[str, Any], candidate: Mapping[str, Any]
) -> List[Dict[str, Any]]:
    """Return a list of changed mutable fields (path, base, candidate)."""
    changes: List[Dict[str, Any]] = []
    for section, allowed in POLICY_ALLOWED_SECTIONS.items():
        base_section = ((base.get("mutable_surface") or {}).get(section) or {})
        cand_section = ((candidate.get("mutable_surface") or {}).get(section) or {})
        for field in sorted(allowed):
            path = f"{section}.{field}"
            before = base_section.get(field)
            after = cand_section.get(field)
            if before != after:
                changes.append({"path": path, "base": before, "candidate": after})
    return changes


def policy_to_flags(document: Mapping[str, Any]) -> Dict[str, List[str]]:
    """Map a validated bundle to operator-approved CLI flags.

    ``prepare`` and ``execute`` flags are consumed by
    ``tools/grasp_session.py``; ``failure_recovery`` by
    ``tools/failure_recovery.py``.  ``live_runner_only`` lists internal live
    flags which currently remain defaults unless passed explicitly; they are
    recorded so the mapping is honest rather than silently ignored.
    """
    validate_policy(document)
    surface = document["mutable_surface"]
    grasp = surface["grasp"]
    perception = surface["perception"]
    recovery = surface["recovery"]
    prepare: List[str] = [
        "--pre-grasp-height", f"{float(grasp['pre_grasp_height_m']):g}",
        "--approach-table-top-margin",
        f"{float(grasp['approach_table_top_margin_m']):g}",
    ]
    execute: List[str] = [
        "--checkpoint-tolerance", f"{float(grasp['checkpoint_tolerance_rad']):g}",
        "--live-table-angle-tol-deg",
        f"{float(grasp['live_table_angle_tol_deg']):g}",
        "--live-scene-anchor-grace-s",
        f"{float(perception['live_scene_anchor_grace_s']):g}",
    ]
    if bool(grasp.get("live_target_correction")):
        execute.append("--live-target-correction")
    if bool(grasp.get("direct_approach")):
        execute.append("--direct-approach")
    failure_recovery: List[str] = [
        "--return-attempts", str(int(recovery["return_attempts"])),
        "--return-retry-delay", f"{float(recovery['return_retry_delay_s']):g}",
    ]
    live_runner_only: List[str] = []
    if int(perception["live_scene_anchor_retries"]) != 2:
        live_runner_only += [
            "--live-scene-anchor-retries",
            str(int(perception["live_scene_anchor_retries"])),
        ]
    if float(perception["live_scene_anchor_retry_delay_s"]) != 0.4:
        live_runner_only += [
            "--live-scene-anchor-retry-delay-s",
            f"{float(perception['live_scene_anchor_retry_delay_s']):g}",
        ]
    if float(perception["open_settle_s"]) != 0.5:
        live_runner_only += [
            "--open-settle-s", f"{float(perception['open_settle_s']):g}",
        ]
    return {
        "prepare": prepare,
        "execute": execute,
        "failure_recovery": failure_recovery,
        "live_runner_only": live_runner_only,
    }
