"""The shared g1_core contracts are enforced at the executor boundary."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from g1_core.artifacts import annotate_artifact
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE
from g1_moveit import staged_executor as se

WORKSPACE = Path(__file__).resolve().parents[3]
FIXTURES = WORKSPACE / "tools" / "fixtures"


def _write(path: Path, plan: dict) -> Path:
    path.write_text(json.dumps(plan), encoding="utf-8")
    return path


def _minimal_plan() -> dict:
    return {
        "joint_names": ["right_elbow_joint"],
        "hand_actions": [],
        "stages": [
            {
                "name": "approach",
                "segments": [
                    {
                        "name": "approach_1",
                        "points": [
                            {"t": 0.0, "q": [0.0]},
                            {"t": 1.0, "q": [0.1]},
                        ],
                    }
                ],
            }
        ],
    }


def test_load_plan_accepts_the_current_fixture_and_new_annotated_plans(tmp_path):
    assert "stages" in se.load_plan(FIXTURES / "moveit_plan_staged.json")
    plan = annotate_artifact(
        _minimal_plan(),
        kind="staged_plan",
        safety_profile=DEFAULT_SAFETY_PROFILE,
    )
    assert se.load_plan(_write(tmp_path / "plan.json", plan)) == plan


def test_load_plan_rejects_an_edited_plan(tmp_path):
    plan = annotate_artifact(
        _minimal_plan(),
        kind="staged_plan",
        safety_profile=DEFAULT_SAFETY_PROFILE,
    )
    plan["joint_names"] = ["right_wrist_roll_joint"]
    path = _write(tmp_path / "edited.json", plan)
    with pytest.raises(ValueError, match="artifact_id"):
        se.load_plan(path)


def test_load_plan_rejects_a_plan_from_a_different_safety_profile(tmp_path):
    other = DEFAULT_SAFETY_PROFILE.with_overrides(max_excursion_rad=0.55)
    plan = annotate_artifact(
        _minimal_plan(), kind="staged_plan", safety_profile=other
    )
    path = _write(tmp_path / "foreign.json", plan)
    with pytest.raises(ValueError, match="different safety profile"):
        se.load_plan(path)
