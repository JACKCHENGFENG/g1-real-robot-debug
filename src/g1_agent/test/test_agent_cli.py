from __future__ import annotations

import json
from pathlib import Path

from g1_agent.app import build_tool_context
from g1_agent.config import AgentConfig
from g1_agent.cli import main
from g1_core.approval import ApprovalToken
from g1_core.artifacts import annotate_artifact
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE

WORKSPACE = Path(__file__).resolve().parents[3]
CONFIG = WORKSPACE / "src" / "g1_agent" / "config" / "agent.yaml"


def test_tools_command_lists_capabilities(monkeypatch, capsys):
    monkeypatch.setenv("G1_WS", str(WORKSPACE))
    rc = main(["--config", str(CONFIG), "tools", "--json"])
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    names = {item["name"] for item in payload}
    assert {
        "get_world_state",
        "run_preflight",
        "read_staged_plan",
        "check_plan_start_state",
        "robot_health",
    } <= names
    assert all(item["risk"] == "read_only" for item in payload)


def test_ask_without_llm_environment_is_a_clean_error(monkeypatch, capsys):
    monkeypatch.setenv("G1_WS", str(WORKSPACE))
    for name in (
        "G1_AGENT_LLM_BASE_URL",
        "G1_AGENT_LLM_MODEL",
        "G1_AGENT_LLM_API_KEY",
    ):
        monkeypatch.delenv(name, raising=False)
    rc = main(["--config", str(CONFIG), "ask", "status"])
    assert rc == 2
    assert "LLM is not configured" in capsys.readouterr().err


def test_approve_issues_a_bound_token_from_an_annotated_plan(
    tmp_path, monkeypatch, capsys
):
    monkeypatch.setenv("G1_WS", str(WORKSPACE))
    plan = json.loads(
        (WORKSPACE / "tools" / "fixtures" / "moveit_plan_staged.json").read_text()
    )
    annotated = annotate_artifact(
        plan, kind="staged_plan", safety_profile=DEFAULT_SAFETY_PROFILE
    )
    plan_path = tmp_path / "plan.json"
    plan_path.write_text(json.dumps(annotated), encoding="utf-8")

    rc = main([
        "--config", str(CONFIG),
        "approve",
        "--plan", str(plan_path),
        "--tool", "run_prepared_plan",
        "--arguments", json.dumps({"speed": 0.1}),
        "--ttl", "60",
        "--out", str(tmp_path / "approval.json"),
    ])
    assert rc == 0
    assert "approval token written" in capsys.readouterr().out
    payload = json.loads((tmp_path / "approval.json").read_text())
    token = ApprovalToken.from_dict(payload)
    token.verify(
        tool="run_prepared_plan",
        arguments={"speed": 0.1},
        artifact_id=annotated["artifact_id"],
    )


def test_approve_refuses_a_plan_without_artifact_id(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("G1_WS", str(WORKSPACE))
    plan = {
        "joint_names": ["right_elbow_joint"],
        "hand_actions": [],
        "stages": [{
            "name": "approach",
            "segments": [{
                "name": "approach_1",
                "points": [
                    {"t": 0.0, "q": [0.5]},
                    {"t": 1.0, "q": [0.6]},
                ],
            }],
        }],
    }
    path = tmp_path / "legacy.json"
    path.write_text(json.dumps(plan), encoding="utf-8")
    rc = main([
        "--config", str(CONFIG), "approve",
        "--plan", str(path), "--tool", "move",
    ])
    assert rc == 1
    assert "no artifact_id" in capsys.readouterr().err


def test_tool_context_reads_approval_and_plan_id_from_environment(
    tmp_path, monkeypatch
):
    monkeypatch.setenv("G1_WS", str(WORKSPACE))
    token = ApprovalToken.issue(
        tool="move", arguments={}, artifact_id="plan-abc", ttl_s=60
    )
    approval_path = tmp_path / "approval.json"
    approval_path.write_text(json.dumps(token.to_dict()), encoding="utf-8")
    monkeypatch.setenv("G1_AGENT_APPROVAL", str(approval_path))
    monkeypatch.setenv("G1_AGENT_PLAN_ARTIFACT_ID", "plan-abc")
    config = AgentConfig.load(CONFIG)
    context = build_tool_context(config)
    assert context.metadata["plan_artifact_id"] == "plan-abc"
    assert context.metadata["approval"]["tool"] == "move"


def test_bad_approval_file_fails_closed_for_ordinary_commands(
    tmp_path, monkeypatch, capsys
):
    monkeypatch.setenv("G1_WS", str(WORKSPACE))
    bad = tmp_path / "bad.json"
    bad.write_text("{not json", encoding="utf-8")
    monkeypatch.setenv("G1_AGENT_APPROVAL", str(bad))
    rc = main(["--config", str(CONFIG), "tools", "--json"])
    assert rc == 2
    assert "agent context error" in capsys.readouterr().err
