"""Tests for offline plan ranking by torque/duration proxy (P1.5)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from g1_rsi import plan_selection, plan_metrics

WS = Path(__file__).resolve().parents[3]
PLAN = WS / "tools" / "fixtures" / "moveit_plan_staged.json"


def _metrics(tau2, peak, duration):
    """Synthetic compute_plan_metrics-shaped dict with controllable cost."""
    return {
        "available": True,
        "approach": {
            "available": True,
            "j22_integral_tau2": tau2,
            "j23_integral_tau2": tau2 * 0.5,
            "j22_peak_nm": peak,
            "j23_peak_nm": peak * 0.8,
            "duration_s": duration,
        },
        "descent": {
            "available": True,
            "j22_integral_tau2": tau2 * 0.3,
            "j23_integral_tau2": tau2 * 0.2,
            "j22_peak_nm": peak * 0.9,
            "j23_peak_nm": peak * 0.7,
            "duration_s": duration * 0.5,
        },
    }


def test_extract_cost_features_sums_both_stages():
    features = plan_selection.extract_cost_features(_metrics(100.0, 5.0, 20.0))
    assert features["available"] is True
    assert features["tau2_sum"] == pytest.approx(200.0)
    assert features["peak_max_nm"] == pytest.approx(5.0)
    assert features["duration_total_s"] == pytest.approx(30.0)


def test_extract_cost_features_rejects_unavailable_or_missing_stage():
    assert plan_selection.extract_cost_features({"available": False, "error": "bad"}) == {
        "available": False, "reason": "bad",
    }
    broken = _metrics(10.0, 1.0, 2.0)
    broken["descent"]["available"] = False
    assert plan_selection.extract_cost_features(broken)["available"] is False


def test_score_candidates_prefers_lower_torque_and_duration():
    cheap = _metrics(50.0, 2.0, 10.0)
    heavy = _metrics(400.0, 9.0, 60.0)
    decision = plan_selection.score_candidates([
        {"label": "heavy", "features": plan_selection.extract_cost_features(heavy)},
        {"label": "cheap", "features": plan_selection.extract_cost_features(cheap)},
    ])
    assert decision["available"] is True
    assert decision["ranking"][0]["label"] == "cheap"
    assert decision["ranking"][1]["label"] == "heavy"
    assert decision["ranking"][0]["rank"] == 1
    assert 0.0 <= decision["ranking"][0]["score"] < decision["ranking"][1]["score"] <= 1.0


def test_score_candidates_ties_break_on_original_order():
    a = _metrics(100.0, 3.0, 10.0)
    b = _metrics(100.0, 3.0, 10.0)
    decision = plan_selection.score_candidates([
        {"label": "first", "features": plan_selection.extract_cost_features(a)},
        {"label": "second", "features": plan_selection.extract_cost_features(b)},
    ])
    assert [entry["label"] for entry in decision["ranking"]] == ["first", "second"]
    assert decision["ranking"][0]["score"] == decision["ranking"][1]["score"]


def test_score_candidates_drops_unavailable_and_handles_all_rejected():
    good = _metrics(100.0, 3.0, 10.0)
    decision = plan_selection.score_candidates([
        {"label": "bad", "features": {"available": False, "reason": "no metrics"}},
        {"label": "good", "features": plan_selection.extract_cost_features(good)},
    ])
    assert decision["available"] is True
    assert len(decision["ranking"]) == 1
    assert decision["rejected"][0]["reason"] == "no metrics"

    all_bad = plan_selection.score_candidates([
        {"label": "bad", "features": {"available": False, "reason": "x"}},
    ])
    assert all_bad["available"] is False
    assert all_bad["ranking"] == []


def test_validate_weights_rejects_bad_input():
    assert plan_selection.validate_weights() == plan_selection.DEFAULT_WEIGHTS
    with pytest.raises(ValueError):
        plan_selection.validate_weights({"integral_tau2": 1.0})
    with pytest.raises(ValueError):
        plan_selection.validate_weights({**plan_selection.DEFAULT_WEIGHTS, "peak_tau": -1.0})
    with pytest.raises(ValueError):
        plan_selection.validate_weights({k: 0.0 for k in plan_selection.DEFAULT_WEIGHTS})


def test_select_plan_on_identical_fixture_sets_fallback_and_ranking():
    decision = plan_selection.select_plan([PLAN, PLAN], workspace=WS)
    assert decision["available"] is True
    assert decision["selected"] == PLAN
    assert decision["fallback"] == PLAN
    assert len(decision["decision"]["ranking"]) == 2
    assert decision["metrics_by_path"][str(PLAN.resolve())]["available"] is True


def test_select_plan_prefers_lower_cost_copy(tmp_path):
    """A scaled-down copy of the real plan must win over the heavy original."""
    original = plan_metrics.compute_plan_metrics(PLAN, workspace=WS)
    assert original["available"] is True
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    # Scaling durations down lowers duration and integral_tau2 together.
    for stage in plan["stages"]:
        for segment in stage.get("segments") or []:
            for point in segment.get("points") or []:
                if "t" in point:
                    point["t"] = float(point["t"]) * 0.5
    lighter = tmp_path / "lighter.json"
    lighter.write_text(json.dumps(plan), encoding="utf-8")
    decision = plan_selection.select_plan([PLAN, lighter], workspace=WS)
    assert decision["available"] is True
    assert Path(decision["selected"]) == lighter
    assert decision["fallback"] == PLAN
