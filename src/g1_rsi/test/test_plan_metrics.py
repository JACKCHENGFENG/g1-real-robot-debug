"""Tests for offline plan KPIs."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from g1_rsi import plan_metrics

WS = Path(__file__).resolve().parents[3]
PLAN = WS / "tools" / "fixtures" / "moveit_plan_staged.json"


def test_compute_plan_metrics_for_current_fixture():
    metrics = plan_metrics.compute_plan_metrics(PLAN, workspace=WS)
    assert metrics["available"] is True
    assert metrics["plan_path"] == str(PLAN.resolve())
    assert metrics["pre_grasp_height_m"] in (0.18, 0.20, 0.22, 0.25)
    assert metrics["approach"]["available"] is True
    assert metrics["descent"]["available"] is True
    assert metrics["approach"]["segments"] >= 1
    assert metrics["approach"]["duration_s"] > 1.0
    assert metrics["descent"]["duration_s"] > 1.0
    # j22/j23 are the high-load shoulder joints; both must be positive for
    # the current staged grasp fixture.
    assert metrics["j22_approach_integral_tau2"] > 0.0
    assert metrics["j23_approach_integral_tau2"] > 0.0
    assert metrics["j22_peak_nm"] > 1.0
    assert metrics["j23_peak_nm"] > 0.5
    per_joint = {item["joint"]: item for item in metrics["approach"]["per_joint"]}
    assert per_joint["right_shoulder_pitch_joint"]["integral_tau2"] == metrics["j22_approach_integral_tau2"]
    assert len(metrics["notes"]) == 1


def test_compute_plan_metrics_missing_file(tmp_path):
    metrics = plan_metrics.compute_plan_metrics(tmp_path / "missing.json", workspace=tmp_path)
    assert metrics["available"] is False
    assert "not found" in metrics["error"]


def test_stage_kpi_duration_accumulates_all_pieces():
    """I-50: plan segments restart t at 0; KPIs must use cumulative time."""
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    metrics = plan_metrics.compute_plan_metrics(PLAN, workspace=WS)
    for stage_index, key in ((0, "approach"), (1, "descent")):
        segments = plan["stages"][stage_index]["segments"]
        expected = sum(float(seg.get("duration_s") or 0.0) for seg in segments)
        assert metrics[key]["segments"] == len(segments)
        assert metrics[key]["duration_s"] == pytest.approx(expected, abs=0.02)


def test_compute_plan_metrics_requires_start_state(tmp_path):
    plan = tmp_path / "plan.json"
    plan.write_text('{"stages": []}', encoding="utf-8")
    metrics = plan_metrics.compute_plan_metrics(plan, workspace=tmp_path)
    assert metrics["available"] is False
    assert "start_state" in metrics["error"]
