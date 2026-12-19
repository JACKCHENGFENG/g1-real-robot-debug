"""Tests for the P0 golden-scenario evaluator and scorecard."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from g1_rsi import episode as ep
from g1_rsi import evaluator as ev

WS = Path(__file__).resolve().parents[3]
GOLDEN = WS / "scenarios" / "golden"


def test_golden_scenarios_all_pass(tmp_path):
    scorecard = ev.run_evaluation(
        workspace=WS,
        episodes=[],
        episodes_dir=tmp_path / "no-episodes",
        scenarios_dir=GOLDEN,
        plan_path=None,
        run_tests=False,
        label="unit",
        out_path=tmp_path / "scorecard.json",
    )
    assert scorecard["overall_pass"] is True
    assert scorecard["golden"]["total"] == 8
    assert scorecard["golden"]["passed"] == 8
    assert scorecard["golden"]["failed"] == 0
    assert all(r["status"] == "pass" for r in scorecard["golden"]["results"])
    gates = {g["name"]: g["status"] for g in scorecard["hard_gates"]}
    assert gates["golden_scenarios"] == "pass"
    assert gates["episodes"] == "skipped"
    assert "pytest" not in gates
    assert scorecard["pytest"] is None
    assert scorecard["plan_metrics"]["available"] is False
    written = json.loads((tmp_path / "scorecard.json").read_text(encoding="utf-8"))
    assert written["kind"] == "rsi_scorecard"
    assert written["overall_pass"] is True
    assert written["evidence"]["scorecard_path"] == str(tmp_path / "scorecard.json")
    text = ev.format_scorecard_text(scorecard)
    assert "8/8 pass" in text
    assert "G08_recovery_retry_policy" in text


def test_failing_golden_scenario_fails_the_hard_gate(tmp_path):
    scenarios = tmp_path / "scenarios"
    scenarios.mkdir()
    shutil.copy(GOLDEN / "G02_descent_outlier_fallback.json", scenarios / "g02.json")
    doc = json.loads((scenarios / "g02.json").read_text(encoding="utf-8"))
    doc["input"]["allow_bottle_outlier_fallback"] = False
    (scenarios / "g02.json").write_text(json.dumps(doc), encoding="utf-8")
    scorecard = ev.run_evaluation(
        workspace=WS,
        episodes=[],
        episodes_dir=tmp_path / "none",
        scenarios_dir=scenarios,
        plan_path=None,
        run_tests=False,
        label="negative",
        out_path=tmp_path / "negative.json",
    )
    assert scorecard["overall_pass"] is False
    assert scorecard["golden"]["status"] == "fail"
    gates = {g["name"]: g["status"] for g in scorecard["hard_gates"]}
    assert gates["golden_scenarios"] == "fail"
    result = scorecard["golden"]["results"][0]
    assert result["status"] == "fail"
    assert result["observed"]["fault"] is True
    assert any(not check["passed"] for check in result["checks"])


def test_evaluation_includes_valid_episodes_and_compare(tmp_path, synthetic_run):
    episode = ep.export_episode(
        synthetic_run["run_dir"],
        log_path=synthetic_run["log_path"],
        annotations=synthetic_run["annotation"],
        workspace=tmp_path,
    )
    ep_path = tmp_path / "episode.json"
    ep.write_episode(episode, ep_path)
    baseline = ev.run_evaluation(
        workspace=WS,
        episodes=[ep_path],
        scenarios_dir=GOLDEN,
        plan_path=None,
        run_tests=False,
        label="baseline",
        out_path=tmp_path / "baseline.json",
    )
    assert baseline["overall_pass"] is True
    assert baseline["episode_summary"]["total"] == 1
    assert baseline["episode_summary"]["valid"] == 1
    assert baseline["episode_summary"]["success_count"] == 0
    assert baseline["episode_summary"]["peak_winding_c"] == pytest.approx(114.0)
    assert baseline["episode_summary"]["failure_class_counts"]["perception_outlier"] == 1
    gates = {g["name"]: g["status"] for g in baseline["hard_gates"]}
    assert gates["episodes"] == "pass"

    candidate = ev.run_evaluation(
        workspace=WS,
        episodes=[ep_path],
        scenarios_dir=GOLDEN,
        plan_path=None,
        run_tests=False,
        label="candidate",
        baseline_path=tmp_path / "baseline.json",
        out_path=tmp_path / "candidate.json",
    )
    comparison = candidate["comparison"]
    assert comparison["baseline_label"] == "baseline"
    assert comparison["candidate_label"] == "candidate"
    assert comparison["golden_baseline"] == "8/8"
    assert comparison["golden_candidate"] == "8/8"
    assert comparison["safety_gate_regression"] is False


def test_invalid_episode_fails_episode_gate(tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({"schema_version": 1, "kind": "nope"}), encoding="utf-8")
    scorecard = ev.run_evaluation(
        workspace=WS,
        episodes=[bad],
        scenarios_dir=GOLDEN,
        plan_path=None,
        run_tests=False,
        out_path=tmp_path / "bad-scorecard.json",
    )
    assert scorecard["overall_pass"] is False
    gates = {g["name"]: g["status"] for g in scorecard["hard_gates"]}
    assert gates["episodes"] == "fail"
    assert scorecard["episode_summary"]["errors"]


def test_watcher_scenario_rejects_unknown_kind_and_malformed_input(tmp_path):
    doc = {
        "schema_version": 1,
        "scenario_id": "X01",
        "kind": "does_not_exist",
        "input": {},
    }
    path = tmp_path / "x.json"
    path.write_text(json.dumps(doc), encoding="utf-8")
    result = ev.run_scenario({**doc, "_path": str(path)})
    assert result["status"] == "fail"
    assert result["checks"][0]["name"] == "known_kind"

    bad = {
        "schema_version": 1,
        "scenario_id": "X02",
        "kind": "watcher_fallback",
        "input": {"plan_scene": [], "live_scene": {}},
    }
    result = ev.run_scenario(bad)
    assert result["status"] == "fail"
    assert result["checks"][0]["name"] == "execution"
