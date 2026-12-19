"""Tests for P1 read-only RSI tools in g1_agent (offline, temp workspace)."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from g1_agent.tools.base import ToolContext, ToolRegistry, ToolRisk, validate_arguments
from g1_agent.tools.rsi import (
    build_get_episode_tool,
    build_get_policy_tool,
    build_get_scorecard_tool,
    build_list_episodes_tool,
    build_search_incidents_tool,
    build_suggest_policy_patch_tool,
)

WS = Path(__file__).resolve().parents[3]
CONFIG = WS / "src" / "g1_agent" / "config" / "agent.yaml"


def _minimal_episode(episode_id="ep-1", failure_class="perception_outlier"):
    return {
        "schema_version": 1,
        "kind": "rsi_episode",
        "episode_id": episode_id,
        "generated_at": "2026-12-19T08:00:00+00:00",
        "producer": "tests",
        "task": "bottle_grasp",
        "source": {"run_id": episode_id, "incident_ids": ["I-45"]},
        "run": {"run_id": episode_id, "plan_artifact_id": "plan-sha"},
        "environment": {"battery_soc": None},
        "plan": {"pre_grasp_height_m": 0.25},
        "scene": {"available": True},
        "configuration": {},
        "timeline": [],
        "action_ledger": [],
        "metrics": {"wall_s": 10.0, "peak_winding_c": 114.0},
        "outcome": {
            "success": False,
            "stage_reached": "descent",
            "failure_stage": "descent",
            "failure_classes": [failure_class, "thermal_risk"],
            "recovery_outcome": "left_engaged",
        },
        "recovery": {"outcome": "left_engaged", "attempts": 1, "manual_recovery": None},
        "telemetry": {},
        "annotations": {},
        "evidence": {"run_dir": f"log/runs/{episode_id}"},
        "missing": ["battery_soc"],
    }


@pytest.fixture
def rsi_workspace(tmp_path):
    ws = tmp_path
    (ws / "log" / "episodes").mkdir(parents=True)
    ep1 = _minimal_episode("ep-1", "perception_outlier")
    ep2 = _minimal_episode("ep-2", "sensor_stale")
    for ep in (ep1, ep2):
        (ws / "log" / "episodes" / f"{ep['episode_id']}.json").write_text(
            json.dumps(ep), encoding="utf-8"
        )
    index = {
        "schema_version": 1,
        "kind": "rsi_episode_index",
        "count": 2,
        "success_count": 0,
        "entries": [
            {
                "episode_id": ep["episode_id"], "run_id": ep["episode_id"],
                "success": False, "stage_reached": "descent",
                "failure_stage": "descent",
                "failure_classes": ep["outcome"]["failure_classes"],
                "recovery_outcome": "left_engaged", "wall_s": 10.0,
                "peak_winding_c": 114.0,
            }
            for ep in (ep1, ep2)
        ],
    }
    (ws / "log" / "episodes" / "index.json").write_text(json.dumps(index), encoding="utf-8")
    (ws / "docs").mkdir()
    (ws / "docs" / "incidents.md").write_text(
        "# 事故\n\n## I-45｜25 cm 真机 thermal peak 114C\n\n"
        "q_pre 遮挡，瓶心离群 30.1 mm，自动回位 retrace -5，j22 到 114°C。\n\n"
        "## I-46｜下降段瓶心离群回退\n\n"
        "仅在 descent 段允许最近有效 orange_cap 回退。\n",
        encoding="utf-8",
    )
    (ws / "log" / "rsi" / "scorecards").mkdir(parents=True)
    scorecard = {
        "schema_version": 1,
        "kind": "rsi_scorecard",
        "label": "baseline",
        "overall_pass": True,
        "evaluator_version": "P0-0.1",
        "hard_gates": [{"name": "golden_scenarios", "status": "pass"}],
        "golden": {"total": 8, "passed": 8, "failed": 0, "status": "pass"},
        "pytest": {"status": "pass", "passed": 700, "failed": None, "duration_s": 15.0},
        "policy": {"policy_id": "grasp.baseline.v0", "version": 0, "policy_hash": "abc"},
        "policy_replay": {
            "requirements_total": 7, "requirements_met": 2,
            "coverage_ratio": 0.2857, "promotion_ready": False,
            "promotion_blockers": ["thermal_peak_114c"],
        },
        "episode_summary": {"total": 2, "valid": 2, "success_count": 0},
        "promotion_ready": False,
        "promotion_blockers": ["thermal_peak_114c"],
    }
    (ws / "log" / "rsi" / "scorecards" / "20261219T000000Z-baseline.json").write_text(
        json.dumps(scorecard), encoding="utf-8"
    )
    (ws / "policies" / "grasp").mkdir(parents=True)
    shutil.copy(WS / "policies" / "grasp" / "baseline.yaml", ws / "policies" / "grasp" / "baseline.yaml")
    (ws / "scenarios" / "policy").mkdir(parents=True)
    shutil.copy(
        WS / "scenarios" / "policy" / "I45_requirements.json",
        ws / "scenarios" / "policy" / "I45_requirements.json",
    )
    return ws


def _invoke(tool, arguments, ws):
    validate_arguments(tool.spec, arguments)
    context = ToolContext(workspace=ws)
    return tool.handler(arguments, context)


def test_episode_tools_list_filter_and_get(rsi_workspace):
    ws = rsi_workspace
    listed = _invoke(build_list_episodes_tool(ws), {"limit": 10}, ws)
    assert listed["available"] is True
    assert listed["total"] == 2
    assert listed["returned"] == 2
    filtered = _invoke(
        build_list_episodes_tool(ws), {"failure_class": "sensor_stale"}, ws
    )
    assert filtered["matched"] == 1
    assert filtered["episodes"][0]["episode_id"] == "ep-2"
    got = _invoke(build_get_episode_tool(ws), {"episode_id": "ep-1"}, ws)
    assert got["episode"]["episode_id"] == "ep-1"
    assert got["episode"]["metrics"]["peak_winding_c"] == 114.0
    with pytest.raises(ValueError, match="invalid episode_id"):
        _invoke(build_get_episode_tool(ws), {"episode_id": "../escape"}, ws)
    with pytest.raises(FileNotFoundError):
        _invoke(build_get_episode_tool(ws), {"episode_id": "nope"}, ws)


def test_search_incidents_is_offline_and_limited(rsi_workspace):
    ws = rsi_workspace
    found = _invoke(build_search_incidents_tool(ws), {"query": "114"}, ws)
    assert found["available"] is True
    assert found["returned"] == 1
    assert found["matches"][0]["id"] == "I-45"
    assert "114" in found["matches"][0]["excerpt"]
    found2 = _invoke(build_search_incidents_tool(ws), {"query": "回退", "limit": 1}, ws)
    assert found2["returned"] == 1
    assert found2["matches"][0]["id"] == "I-46"
    assert _invoke(build_search_incidents_tool(ws), {"query": "no-such-term"}, ws)["matches"] == []


def test_scorecard_and_policy_tools_are_read_only(rsi_workspace):
    ws = rsi_workspace
    scorecard = _invoke(build_get_scorecard_tool(ws), {}, ws)
    assert scorecard["available"] is True
    assert scorecard["overall_pass"] is True
    assert scorecard["policy"]["policy_id"] == "grasp.baseline.v0"
    assert scorecard["policy_replay"]["requirements_met"] == 2
    assert scorecard["read_only"] is True
    assert scorecard["promotion_ready"] is False
    with pytest.raises(ValueError, match="plain scorecard"):
        _invoke(build_get_scorecard_tool(ws), {"file": "../x.json"}, ws)

    listing = _invoke(build_get_policy_tool(ws), {}, ws)
    assert any(p.get("policy_id") == "grasp.baseline.v0" for p in listing["policies"])
    policy = _invoke(build_get_policy_tool(ws), {"policy": "grasp.baseline.v0"}, ws)
    assert policy["policy"]["policy_id"] == "grasp.baseline.v0"
    assert policy["flags"]["failure_recovery"] == [
        "--return-attempts", "2", "--return-retry-delay", "0.5",
    ]
    with pytest.raises(ValueError, match="under policies"):
        _invoke(build_get_policy_tool(ws), {"policy": "log/episodes/ep-1.json"}, ws)


def test_suggest_policy_patch_is_in_memory_and_bounded(rsi_workspace):
    ws = rsi_workspace
    before = {str(p) for p in ws.rglob("*") if p.is_file()}
    tool = build_suggest_policy_patch_tool(ws)
    result = _invoke(tool, {
        "changes": {
            "perception.live_scene_anchor_grace_s": 20.0,
            "grasp.checkpoint_tolerance_rad": 0.08,
            "grasp.live_table_angle_tol_deg": 4.0,
            "grasp.live_target_correction": True,
        },
        "rationale": "I-45 coverage test proposal",
        "evidence_episode_ids": ["ep-1"],
    }, ws)
    assert result["proposal_only"] is True
    assert result["written"] is False
    assert result["applied"] is False
    assert result["promotion_ready"] is False
    assert result["validation"]["valid"] is True
    assert result["candidate"]["parent_policy_id"] == "grasp.baseline.v0"
    assert result["policy_replay"]["requirements_met"] == 7
    assert len(result["changes"]) == 4
    after = {str(p) for p in ws.rglob("*") if p.is_file()}
    assert before == after  # no proposal file was written
    with pytest.raises(Exception, match="outside the allowed policy range|PolicyError"):
        _invoke(tool, {
            "changes": {"perception.live_scene_anchor_grace_s": 25.0},
            "rationale": "too long",
        }, ws)


def test_agent_cli_registers_rsi_tools_as_read_only(monkeypatch, capsys):
    from g1_agent.cli import main

    monkeypatch.setenv("G1_WS", str(WS))
    rc = main(["--config", str(CONFIG), "tools", "--json"])
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    names = {item["name"] for item in payload}
    assert {
        "list_episodes", "get_episode", "search_incidents",
        "get_scorecard", "get_policy", "suggest_policy_patch",
    } <= names
    assert all(item["risk"] == "read_only" for item in payload)
    assert not any(item["risk"] != "read_only" for item in payload)
