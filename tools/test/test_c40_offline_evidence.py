"""I-48 C40 retract-then-forward: offline evidence stays self-consistent.

The C40 plan/replay were produced offline (never run on the real robot).  These
checks keep the committed evidence honest: the plan really is a
retract-then-forward plan with the final close point un-retracted, its
artifact id and safety profile still match, and the recorded MuJoCo replay
still shows a three-finger contact with a plausible lift.  This is a static
check of the artifacts, not a physics guarantee (see docs/mujoco.md).
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest

WS = Path(__file__).resolve().parents[2]
C40 = WS / "tools/fixtures/grasp_2026-12-19_retract20/c40_offline"
PLAN_PATH = C40 / "plan_C40.json"
REPLAY_PATH = C40 / "replay_C40.log"


@pytest.fixture(scope="module")
def plan() -> dict:
    with PLAN_PATH.open(encoding="utf-8") as fh:
        return json.load(fh)


def test_c40_plan_is_retract_then_forward(plan):
    target = plan["target"]
    assert target["descent_retract_x_m"] == pytest.approx(0.04)
    assert target["pre_grasp_retract_x_m"] == pytest.approx(0.04)
    # The whole point of C40: the final close point is NOT retracted.
    assert target["target_retract_x_m"] == pytest.approx(0.0)
    # Mutually exclusive modes are not mixed.
    assert not (
        target["descent_retract_x_m"] > 0.0
        and target["target_retract_x_m"] > 0.0
    )


def test_c40_plan_artifact_and_safety_profile_are_intact(plan):
    from g1_core.artifacts import artifact_id as compute_artifact_id

    assert plan["schema_version"] == 1
    assert plan["kind"] == "staged_plan"
    stored = plan.get("artifact_id")
    assert stored, "C40 plan must carry an artifact_id"
    # artifact_id() excludes the field itself, so pass the full document.
    assert compute_artifact_id(plan) == stored

    profile = plan["safety_profile"]
    from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE

    assert profile["sha256"] == DEFAULT_SAFETY_PROFILE.sha256()


def test_c40_plan_stages_are_validated_and_cover_two_descent_phases(plan):
    validation = plan["validation"]
    assert validation.get("current_state_valid") is True
    assert validation.get("pre_grasp_closed_hand_valid") is True
    assert validation.get("pre_grasp_open_hand_valid_descent_guard") is True
    assert validation.get("q_g_fk_err_m", 1.0) < 1e-3
    assert validation.get("q_pre_fk_err_m", 1.0) < 1e-3

    stages = plan["stages"]
    names = [stage.get("name") or stage.get("label") for stage in stages]
    # Approach, then an open-hand descent; the two descent pieces are created
    # at runtime by descend() when descent_retract_x_m > 0.
    assert any("approach" in str(name) for name in names)
    assert any("descend" in str(name) for name in names)


def test_c40_replay_log_shows_three_finger_grasp_and_plausible_lift():
    text = REPLAY_PATH.read_text(encoding="utf-8")
    assert "---- staged replay report ----" in text
    for finger in ("index_1", "middle_1", "thumb_2"):
        assert finger in text, f"C40 replay lost contact on {finger}"

    match = re.search(r"final: bottle rise ([\d.-]+) mm, tilt ([\d.-]+) deg", text)
    assert match, "C40 replay has no final rise/tilt line"
    rise_mm = float(match.group(1))
    tilt_deg = float(match.group(2))
    # Same sanity window the replay tool enforces; recorded evidence must sit
    # inside it (72.3 mm / 22.4 deg at time of writing).
    assert 20.0 <= rise_mm <= 200.0
    assert 0.0 <= tilt_deg <= 45.0
