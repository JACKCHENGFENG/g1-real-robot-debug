"""Artifact hashing, validation and atomic-write behaviour."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from g1_core.artifacts import (
    ArtifactError,
    annotate_artifact,
    artifact_id,
    canonical_json,
    git_revision,
    validate_plan_document,
    validate_scene_document,
    verify_artifact,
    write_json_atomic,
)
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE

WORKSPACE = Path(__file__).resolve().parents[3]
FIXTURES = WORKSPACE / "tools" / "fixtures"


def _plan() -> dict:
    return {
        "created_at": "2026-12-18T00:00:00+00:00",
        "joint_names": ["a", "b"],
        "hand_actions": [{"after": "approach", "side": "right", "action": "close"}],
        "stages": [
            {
                "name": "approach",
                "segments": [
                    {
                        "name": "seg_1",
                        "points": [
                            {"t": 0.0, "q": [0.0, 0.0]},
                            {"t": 1.0, "q": [0.1, 0.0]},
                        ],
                    }
                ],
            }
        ],
        "start_state": {
            "joint_names": ["a", "b"],
            "positions": [0.0, 0.0],
        },
    }


def test_canonical_json_ignores_key_order_and_ids_ignore_the_id_field():
    first = {"b": 1, "a": [1, 2]}
    second = {"a": [1, 2], "b": 1}
    assert canonical_json(first) == canonical_json(second)
    annotated = annotate_artifact(
        _plan(), kind="staged_plan", safety_profile=DEFAULT_SAFETY_PROFILE
    )
    assert annotated["artifact_id"] == artifact_id(annotated)
    assert verify_artifact(annotated)["has_artifact_id"] is True


def test_tampering_or_profile_mismatch_is_rejected():
    annotated = annotate_artifact(
        _plan(), kind="staged_plan", safety_profile=DEFAULT_SAFETY_PROFILE
    )
    tampered = dict(annotated)
    tampered["joint_names"] = ["a", "c"]
    with pytest.raises(ArtifactError, match="edited after generation"):
        verify_artifact(tampered)

    other_profile = DEFAULT_SAFETY_PROFILE.with_overrides(
        max_excursion_rad=0.55
    )
    foreign = annotate_artifact(
        _plan(), kind="staged_plan", safety_profile=other_profile
    )
    with pytest.raises(ArtifactError, match="different safety profile"):
        validate_plan_document(foreign)


def test_legacy_plan_still_validates():
    validate_plan_document(_plan(), require_schema=False)
    with pytest.raises(ArtifactError, match="schema_version"):
        validate_plan_document(_plan(), require_schema=True)


def test_checked_in_fixture_loads_as_an_annotated_plan():
    fixture = json.loads(
        (FIXTURES / "moveit_plan_staged.json").read_text(encoding="utf-8")
    )
    summary = validate_plan_document(fixture)
    assert summary["joint_count"] == len(fixture["joint_names"])
    assert summary["stage_count"] == len(fixture["stages"])
    assert summary["has_artifact_id"] is True
    assert summary["has_safety_profile"] is True


@pytest.mark.parametrize(
    "mutate, match",
    [
        (
            lambda plan: plan["stages"][0]["segments"][0]["points"].__setitem__(
                1, {"t": 0.0, "q": [0.1, 0.0]}
            ),
            "strictly increasing",
        ),
        (
            lambda plan: plan["stages"][0]["segments"][0]["points"][0].__setitem__(
                "q", [0.0]
            ),
            "expected 2",
        ),
        (
            lambda plan: plan["hand_actions"][0].__setitem__(
                "after", "missing"
            ),
            "unknown stage",
        ),
        (
            lambda plan: plan["start_state"].__setitem__(
                "positions", [0.0]
            ),
            "expected 2",
        ),
    ],
)
def test_plan_structure_errors_are_caught(mutate, match):
    plan = _plan()
    mutate(plan)
    with pytest.raises(ArtifactError, match=match):
        validate_plan_document(plan)


def test_scene_validator_accepts_the_current_fixture_and_rejects_bad_geometry():
    scene = json.loads(
        (FIXTURES / "bottle_scene.json").read_text(encoding="utf-8")
    )
    validate_scene_document(scene)
    bad = json.loads(json.dumps(scene))
    bad["table"]["plane_normal"] = [0.0, 0.0, 0.0]
    with pytest.raises(ArtifactError, match="horizontal"):
        validate_scene_document(bad)
    bad = json.loads(json.dumps(scene))
    bad["bottle"]["body_radius_m"] = 0.0
    with pytest.raises(ArtifactError, match="finite and > 0"):
        validate_scene_document(bad)


def test_write_json_atomic_replaces_content_and_git_revision_is_safe(tmp_path):
    target = tmp_path / "nested" / "artifact.json"
    write_json_atomic(target, {"a": 1})
    write_json_atomic(target, {"a": 2})
    assert json.loads(target.read_text(encoding="utf-8")) == {"a": 2}
    assert not list(target.parent.glob(".*.tmp"))
    revision = git_revision(WORKSPACE)
    assert "commit" in revision
