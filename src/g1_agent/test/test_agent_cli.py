from __future__ import annotations

import json
from pathlib import Path

from g1_agent.cli import main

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
