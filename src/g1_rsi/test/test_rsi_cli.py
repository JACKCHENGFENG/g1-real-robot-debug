"""CLI smoke tests for tools/rsi_episode.py and tools/rsi_eval.py."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[3]
GOLDEN = WS / "scenarios" / "golden"


def _run(argv):
    return subprocess.run(
        [sys.executable, *argv],
        cwd=str(WS),
        text=True,
        capture_output=True,
        timeout=120,
    )


def test_rsi_episode_export_and_validate_cli(tmp_path, synthetic_run):
    annotation = tmp_path / "annotation.json"
    annotation.write_text(json.dumps(synthetic_run["annotation"]), encoding="utf-8")
    out = tmp_path / "episode.json"
    proc = _run([
        str(WS / "tools" / "rsi_episode.py"), "export",
        "--run", str(synthetic_run["run_dir"]),
        "--log", str(synthetic_run["log_path"]),
        "--annotation", str(annotation),
        "--out", str(out),
    ])
    assert proc.returncode == 0, proc.stderr
    payload = json.loads(proc.stdout)
    assert payload["episode_id"] == synthetic_run["run_id"]
    assert payload["stage_reached"] == "descent"
    assert payload["peak_winding_c"] == 114.0
    assert out.is_file()

    validate = _run([
        str(WS / "tools" / "rsi_episode.py"), "validate", "--episode", str(out),
    ])
    assert validate.returncode == 0, validate.stderr
    assert json.loads(validate.stdout)["valid"] is True

    shown = _run([
        str(WS / "tools" / "rsi_episode.py"), "show", "--episode", str(out),
    ])
    assert shown.returncode == 0, shown.stderr
    assert json.loads(shown.stdout)["failure_stage"] == "descent"


def test_rsi_eval_cli_no_tests_uses_golden_and_episode(tmp_path, synthetic_run):
    annotation = tmp_path / "annotation.json"
    annotation.write_text(json.dumps(synthetic_run["annotation"]), encoding="utf-8")
    episode = tmp_path / "episode.json"
    export = _run([
        str(WS / "tools" / "rsi_episode.py"), "export",
        "--run", str(synthetic_run["run_dir"]),
        "--log", str(synthetic_run["log_path"]),
        "--annotation", str(annotation),
        "--out", str(episode),
    ])
    assert export.returncode == 0, export.stderr
    out = tmp_path / "scorecard.json"
    proc = _run([
        str(WS / "tools" / "rsi_eval.py"),
        "--no-run-tests", "--skip-plan",
        "--episodes", str(episode),
        "--scenarios", str(GOLDEN),
        "--label", "cli-smoke",
        "--out", str(out),
    ])
    assert proc.returncode == 0, proc.stderr
    assert "overall_pass=True" in proc.stdout
    assert "golden scenarios: 8/8 pass" in proc.stdout
    scorecard = json.loads(out.read_text(encoding="utf-8"))
    assert scorecard["overall_pass"] is True
    assert scorecard["label"] == "cli-smoke"
    assert scorecard["episode_summary"]["total"] == 1
    assert {g["name"]: g["status"] for g in scorecard["hard_gates"]} == {
        "episodes": "pass",
        "golden_scenarios": "pass",
        "policy_bounds": "pass",
        "policy_replay": "pass",
    }
    assert scorecard["pytest"] is None
    assert scorecard["plan_metrics"]["available"] is False
    assert scorecard["policy"]["policy_id"] == "grasp.baseline.v0"
    assert scorecard["policy_replay"]["requirements_met"] == 2
    assert scorecard["policy_replay"]["requirements_total"] == 7


def test_rsi_eval_cli_returns_nonzero_on_failing_golden(tmp_path):
    scenarios = tmp_path / "scenarios"
    scenarios.mkdir()
    source = json.loads((GOLDEN / "G03_approach_outlier_fails_closed.json").read_text(encoding="utf-8"))
    source["input"]["allow_bottle_outlier_fallback"] = True
    (scenarios / "broken.json").write_text(json.dumps(source), encoding="utf-8")
    out = tmp_path / "score.json"
    proc = _run([
        str(WS / "tools" / "rsi_eval.py"),
        "--no-run-tests", "--skip-plan",
        "--episodes-dir", str(tmp_path / "no-episodes"),
        "--scenarios", str(scenarios),
        "--out", str(out),
    ])
    assert proc.returncode == 1
    assert "overall_pass=False" in proc.stdout
    scorecard = json.loads(out.read_text(encoding="utf-8"))
    assert scorecard["overall_pass"] is False
    assert scorecard["golden"]["failed"] == 1
