"""Tests for PolicyBundle schema, bounds, diffs and I-45 policy replay."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from g1_rsi import evaluator as ev
from g1_rsi import policy as pol

WS = Path(__file__).resolve().parents[3]
BASE = WS / "policies" / "grasp" / "baseline.yaml"
CAND = WS / "policies" / "grasp" / "candidate_grace20.yaml"
REPLAY = WS / "scenarios" / "policy" / "I45_requirements.json"


def test_baseline_policy_loads_and_matches_bounds():
    doc = pol.load_policy(BASE, workspace=WS)
    report = pol.validate_policy(doc)
    assert doc["policy_id"] == "grasp.baseline.v0"
    assert doc["parent_policy_id"] is None
    assert report["policy_hash"] == doc["policy_hash"]
    assert report["safety_profile_sha256"] == pol.current_safety_sha()
    assert doc["mutable_surface"]["perception"]["live_scene_anchor_grace_s"] == 0.0
    assert doc["mutable_surface"]["grasp"]["checkpoint_tolerance_rad"] == 0.05
    assert doc["mutable_surface"]["recovery"]["return_attempts"] == 2


def test_candidate_policy_is_a_bounded_child_of_baseline():
    base = pol.load_policy(BASE, workspace=WS)
    cand = pol.load_policy(CAND, workspace=WS)
    assert cand["parent_policy_id"] == "grasp.baseline.v0"
    assert cand["version"] == 1
    assert cand["derived_from_policy_hash"] == pol.policy_hash(base)
    diff = {item["path"]: (item["base"], item["candidate"]) for item in pol.diff_policies(base, cand)}
    assert diff == {
        "grasp.checkpoint_tolerance_rad": (0.05, 0.08),
        "grasp.live_table_angle_tol_deg": (2.0, 4.0),
        "grasp.live_target_correction": (False, True),
        "perception.live_scene_anchor_grace_s": (0.0, 20.0),
    }
    flags = pol.policy_to_flags(cand)
    assert "--checkpoint-tolerance" in flags["execute"]
    assert "0.08" in flags["execute"]
    assert "--live-target-correction" in flags["execute"]
    assert "20" in flags["execute"]
    assert flags["failure_recovery"] == ["--return-attempts", "2", "--return-retry-delay", "0.5"]
    assert flags["prepare"] == [
        "--pre-grasp-height", "0.25", "--approach-table-top-margin", "0.2",
    ]


def test_policy_validation_rejects_unsafe_or_stale_bundles():
    base = pol.load_policy(BASE, workspace=WS)

    stale = copy.deepcopy(base)
    stale["safety_profile_sha256"] = "0" * 64
    with pytest.raises(pol.PolicyError, match="SafetyProfile"):
        pol.validate_policy(stale)

    with pytest.raises(pol.PolicyError, match="outside the allowed policy range"):
        pol.apply_policy_changes(base, {
            "perception.live_scene_anchor_grace_s": 25.0,
        })

    with pytest.raises(pol.PolicyError, match="outside the allowed policy range"):
        pol.apply_policy_changes(base, {
            "grasp.checkpoint_tolerance_rad": 0.12,
        })

    unknown = copy.deepcopy(base)
    unknown["mutable_surface"]["safety"] = {"torque_limit_scale": 1.0}
    unknown.pop("policy_hash", None)
    with pytest.raises(pol.PolicyError, match="unknown mutable_surface sections"):
        pol.validate_policy(unknown)

    with pytest.raises(pol.PolicyError, match="boolean"):
        pol.apply_policy_changes(base, {
            "grasp.live_target_correction": 1,
        })

    with pytest.raises(pol.PolicyError, match="integer"):
        pol.apply_policy_changes(base, {
            "recovery.return_attempts": 1.5,
        })

    tampered = copy.deepcopy(base)
    tampered["mutable_surface"]["grasp"]["checkpoint_tolerance_rad"] = 0.08
    with pytest.raises(pol.PolicyError, match="policy_hash"):
        pol.validate_policy(tampered)


def test_build_candidate_policy_and_reject_unknown_change_paths():
    base = pol.load_policy(BASE, workspace=WS)
    child = pol.build_candidate_policy(
        base,
        {"recovery.return_attempts": 3, "perception.live_scene_anchor_grace_s": 10.0},
        policy_id="grasp.candidate.test.v1",
        rationale="test child",
        evidence_episode_ids=["ep-1"],
    )
    assert child["parent_policy_id"] == "grasp.baseline.v0"
    assert child["version"] == 1
    assert child["provenance"]["base_policy_hash"] == pol.policy_hash(base)
    assert child["evidence"]["episode_ids"] == ["ep-1"]
    pol.validate_policy(child)
    with pytest.raises(pol.PolicyError, match="not a mutable policy field"):
        pol.build_candidate_policy(base, {"safety.live_table_margin_m": 0.0})
    with pytest.raises(pol.PolicyError, match="not a mutable policy field"):
        pol.build_candidate_policy(base, {"grasp.unknown_field": 1})
    with pytest.raises(pol.PolicyError, match="non-empty"):
        pol.build_candidate_policy(base, {})


def test_i45_policy_replay_separates_baseline_from_candidate():
    replay_spec = json.loads(REPLAY.read_text(encoding="utf-8"))
    base = pol.load_policy(BASE, workspace=WS)
    cand = pol.load_policy(CAND, workspace=WS)
    base_replay = ev.evaluate_policy_replay(base, replay_spec)
    cand_replay = ev.evaluate_policy_replay(cand, replay_spec)
    assert base_replay["requirements_total"] == 7
    assert base_replay["requirements_met"] == 2
    assert base_replay["coverage_ratio"] == pytest.approx(2 / 7, abs=1e-3)
    assert cand_replay["requirements_met"] == 7
    assert cand_replay["coverage_ratio"] == 1.0
    assert base_replay["promotion_ready"] is False
    assert cand_replay["promotion_ready"] is False
    # I-49: full 7/7 coverage is necessary but NOT sufficient for promotion.
    # Both blockers represent real-robot evidence that does not exist offline;
    # keep them pinned so nobody reads 7/7 as a safety/grasp certification.
    assert set(cand_replay["promotion_blockers"]) == {
        "thermal_peak_114c", "auto_return_retry_real_unverified",
    }
    missing = {
        r["id"] for r in base_replay["results"] if not r["met"]
    }
    assert {
        "q_pre_goal_tolerance_51mrad", "anchor_occlusion_grace_7.49s",
        "descent_outlier_grace_8s", "table_tilt_2.98deg", "target_correction",
    } <= missing
    assert all(r["met"] for r in cand_replay["results"])


def test_list_policies_reports_valid_bundles():
    entries = pol.list_policies(workspace=WS)
    by_id = {entry.get("policy_id"): entry for entry in entries if entry.get("valid")}
    assert "grasp.baseline.v0" in by_id
    assert "grasp.candidate.grace20.v1" in by_id
    assert by_id["grasp.candidate.grace20.v1"]["parent_policy_id"] == "grasp.baseline.v0"
