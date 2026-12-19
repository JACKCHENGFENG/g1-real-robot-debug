"""CLI and candidate-comparison tests for P1 policy tooling."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

from g1_rsi import evaluator as ev

WS = Path(__file__).resolve().parents[3]
BASE = WS / "policies" / "grasp" / "baseline.yaml"
CAND = WS / "policies" / "grasp" / "candidate_grace20.yaml"
GOLDEN = WS / "scenarios" / "golden"


def _run(argv):
    return subprocess.run(
        [sys.executable, *argv], cwd=str(WS), text=True, capture_output=True, timeout=120,
    )


def test_policy_cli_list_show_diff_flags_and_propose(tmp_path):
    listed = _run([str(WS / "tools" / "rsi_policy.py"), "list"])
    assert listed.returncode == 0, listed.stderr
    ids = {item["policy_id"] for item in json.loads(listed.stdout) if item.get("valid")}
    assert {"grasp.baseline.v0", "grasp.candidate.grace20.v1"} <= ids

    shown = _run([str(WS / "tools" / "rsi_policy.py"), "show", "--policy", str(CAND)])
    assert shown.returncode == 0, shown.stderr
    payload = json.loads(shown.stdout)
    assert payload["policy_id"] == "grasp.candidate.grace20.v1"
    assert payload["flags"]["failure_recovery"] == [
        "--return-attempts", "2", "--return-retry-delay", "0.5",
    ]

    diff = _run([
        str(WS / "tools" / "rsi_policy.py"), "diff",
        "--base", str(BASE), "--candidate", str(CAND),
    ])
    assert diff.returncode == 0, diff.stderr
    changes = {item["path"] for item in json.loads(diff.stdout)["changes"]}
    assert changes == {
        "grasp.checkpoint_tolerance_rad",
        "grasp.live_table_angle_tol_deg",
        "grasp.live_target_correction",
        "perception.live_scene_anchor_grace_s",
    }

    out_dir = tmp_path / "proposals"
    proposal = _run([
        str(WS / "tools" / "rsi_policy.py"), "propose",
        "--base", str(BASE),
        "--set", "perception.live_scene_anchor_grace_s=15.0",
        "--set", "recovery.return_attempts=3",
        "--policy-id", "grasp.candidate.cli_test.v1",
        "--rationale", "CLI proposal test",
        "--episode", "ep-1",
        "--out", str(out_dir / "candidate.yaml"),
        "--json",
    ])
    assert proposal.returncode == 0, proposal.stderr
    body = json.loads(proposal.stdout)
    assert body["policy_id"] == "grasp.candidate.cli_test.v1"
    assert body["promotion_ready"] is False
    assert len(body["changes"]) == 2
    # Only grace + return attempts changed; q_pre/tilt/target still baseline.
    assert body["policy_replay"]["requirements_met"] == 4
    assert (out_dir / "candidate.yaml").is_file()
    assert (out_dir / "candidate.proposal.json").is_file()
    assert "proposal only" in body["note"].lower()

    rejected = _run([
        str(WS / "tools" / "rsi_policy.py"), "propose",
        "--base", str(BASE),
        "--set", "perception.live_scene_anchor_grace_s=25.0",
        "--rationale", "too long",
        "--out", str(out_dir / "bad.yaml"),
    ])
    assert rejected.returncode == 1
    assert "outside the allowed policy range" in rejected.stderr
    assert not (out_dir / "bad.yaml").exists()


def test_candidate_scorecard_improves_coverage_without_safety_regression(tmp_path):
    baseline = ev.run_evaluation(
        workspace=WS,
        episodes=[],
        episodes_dir=tmp_path / "none",
        scenarios_dir=GOLDEN,
        plan_path=None,
        policy_path=BASE,
        replay_spec_path=WS / "scenarios" / "policy" / "I45_requirements.json",
        run_tests=False,
        label="baseline-policy",
        out_path=tmp_path / "baseline.json",
    )
    assert baseline["overall_pass"] is True
    assert baseline["policy"]["policy_id"] == "grasp.baseline.v0"
    assert baseline["policy_replay"]["requirements_met"] == 2
    assert baseline["promotion_ready"] is False

    candidate = ev.run_evaluation(
        workspace=WS,
        episodes=[],
        episodes_dir=tmp_path / "none",
        scenarios_dir=GOLDEN,
        plan_path=None,
        policy_path=CAND,
        replay_spec_path=WS / "scenarios" / "policy" / "I45_requirements.json",
        run_tests=False,
        label="candidate-grace20",
        baseline_path=tmp_path / "baseline.json",
        out_path=tmp_path / "candidate.json",
    )
    assert candidate["overall_pass"] is True
    assert candidate["policy"]["policy_id"] == "grasp.candidate.grace20.v1"
    assert candidate["policy_replay"]["requirements_met"] == 7
    assert candidate["promotion_ready"] is False
    assert "thermal_peak_114c" in candidate["promotion_blockers"]
    gates = {g["name"]: g["status"] for g in candidate["hard_gates"]}
    assert gates["policy_coverage_regression"] == "pass"
    assert gates["golden_scenarios"] == "pass"
    assert gates["policy_bounds"] == "pass"
    comparison = candidate["comparison"]
    assert comparison["policy_coverage_baseline"] == "2/7"
    assert comparison["policy_coverage_candidate"] == "7/7"
    assert comparison["deltas"]["policy_requirements_met"] == 5
    assert comparison["safety_gate_regression"] is False
    assert comparison["promotion_ready_candidate"] is False
    assert "promotion blocker: thermal_peak_114c" in ev.format_scorecard_text(candidate)
