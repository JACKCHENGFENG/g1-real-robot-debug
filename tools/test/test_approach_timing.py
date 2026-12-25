"""Tests for the offline approach timing breakdown tool (P1.5)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))

import approach_timing as at  # noqa: E402

EVIDENCE = WS / "log" / "g1_agent" / "evidence_2026-12-24_upright_low_grasp"
LOG = EVIDENCE / "grasp_execute_2026-12-24_tilt0_h0085.log"
PLAN = EVIDENCE / "plan_tilt0_h0085_2026-12-24.json"


def test_parse_real_execute_log_breaks_down_59s():
    result = at.parse_execute_log(LOG.read_text(encoding="utf-8"))
    assert result["approach_wall_s"] == 59.0
    assert result["segment_count"] == 10
    assert result["reported_segments"] == 10
    assert result["saved_checkpoints"] == 11
    assert result["active_checkpoints"] == 4
    assert result["planned_holds"] == 4
    assert result["reused_pieces"] == 6
    assert result["scene_refreshes"] == 11
    assert result["motion_s"] == 32.05
    assert result["gate_overhead_s"] == 26.95
    assert result["motion_floor_s"] < result["motion_s"]
    assert abs(result["motion_share"] - 32.05 / 59.0) < 1e-3
    assert all(s["source"] in ("planned", "reused") for s in result["segments"])
    assert result["segments"][0]["tracking_rad"] == 0.039
    assert result["segments"][0]["max_tau_nm"] == 5.62


def test_parse_stops_at_approach_complete_and_handles_empty():
    assert at.parse_execute_log("")["segment_count"] == 0
    assert at.parse_execute_log("")["approach_wall_s"] is None
    text = LOG.read_text(encoding="utf-8")
    head = text.split("approach complete:")[0]
    # Cut right after the first arm segment, then append a synthetic summary.
    first = head.index("  arm approach checkpoint 1/4:")
    second = head.index("  arm ", first + 5)
    truncated = head[:second] + "  approach complete: 1 arm segment(s), 20.0s wall\n"
    result = at.parse_execute_log(truncated)
    assert result["approach_wall_s"] == 20.0
    assert result["reported_segments"] == 1
    assert result["segment_count"] == 1


def test_checkpoint_strategy_bounds_on_real_plan():
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    bounds = at.checkpoint_strategy_bounds(plan)
    strategies = bounds["strategies"]
    assert set(strategies) == {"saved", "forward-stage", "direct"}
    assert strategies["saved"]["checkpoints"] >= 10
    assert strategies["forward-stage"]["checkpoints"] == 4
    assert strategies["direct"]["checkpoints"] == 1
    # Fewer checkpoints means fewer OMPL replan holds, but not fewer motion
    # pieces at the geometric lower bound (the arm still has to travel).
    assert strategies["forward-stage"]["ompl_replan_holds"] < strategies["saved"]["ompl_replan_holds"]
    assert strategies["forward-stage"]["piece_lower_bound"] >= 1
    assert strategies["direct"]["piece_lower_bound"] >= 1
    assert bounds["max_piece_excursion_rad"] == 0.45
    assert bounds["slew_rad_s"] == 0.15
    assert len(bounds["notes"]) == 2


def test_checkpoint_strategy_rejects_invalid_plan():
    import pytest
    with pytest.raises(ValueError):
        at.checkpoint_strategy_bounds({"stages": [], "target": {}})
    with pytest.raises(ValueError):
        at.checkpoint_strategy_bounds({"stages": [{"name": "x"}], "target": {"q_pre": [0] * 7}})


def test_format_report_contains_verdict_and_no_python_dict_dump():
    timing = at.parse_execute_log(LOG.read_text(encoding="utf-8"))
    bounds = at.checkpoint_strategy_bounds(json.loads(PLAN.read_text(encoding="utf-8")))
    report = at.format_report(timing, bounds)
    assert "59.00 s" in report
    assert "32.05 s (10 piece(s))" in report
    assert "compression verdict" in report
    assert "{" not in report  # no raw segment dict leaked into the text report


def test_cli_json_mode(tmp_path):
    out = tmp_path / "report.json"
    import subprocess
    proc = subprocess.run(
        [sys.executable, str(WS / "tools" / "approach_timing.py"),
         "--log", str(LOG), "--plan", str(PLAN), "--json"],
        capture_output=True, text=True, check=True,
    )
    doc = json.loads(proc.stdout)
    assert doc["timing"]["approach_wall_s"] == 59.0
    assert doc["bounds"]["strategies"]["forward-stage"]["checkpoints"] == 4
