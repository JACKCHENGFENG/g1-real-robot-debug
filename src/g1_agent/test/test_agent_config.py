from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from g1_agent.config import AgentConfig

WORKSPACE = Path(__file__).resolve().parents[3]


def test_default_config_is_read_only():
    config = AgentConfig.load(workspace=WORKSPACE)
    assert config.mode == "read_only"
    assert config.max_steps == 8
    assert config.motion_allowlist == ()
    assert config.approved_tools == ()
    assert config.fixtures_dir == WORKSPACE / "tools" / "fixtures"
    assert config.log_dir == WORKSPACE / "log" / "g1_agent"
    assert config.llm_base_url_env == "G1_AGENT_LLM_BASE_URL"


def test_relative_paths_are_resolved_against_workspace(tmp_path):
    workspace = tmp_path / "ws"
    config_path = tmp_path / "agent.yaml"
    config_path.write_text(
        yaml.safe_dump(
            {
                "agent": {"log_dir": "var/agent-log", "max_steps": 3},
                "world": {"fixtures_dir": "state/fixtures", "stale_after_s": 42},
                "safety": {"mode": "read_only"},
            }
        ),
        encoding="utf-8",
    )
    config = AgentConfig.load(config_path, workspace=workspace)
    assert config.log_dir == (workspace / "var" / "agent-log").resolve()
    assert config.fixtures_dir == (workspace / "state" / "fixtures").resolve()
    assert config.max_steps == 3
    assert config.world_stale_after_s == 42
    assert config.config_path == config_path.resolve()


def test_invalid_mode_is_rejected(tmp_path):
    config_path = tmp_path / "agent.yaml"
    config_path.write_text(
        yaml.safe_dump({"safety": {"mode": "yolo"}}), encoding="utf-8"
    )
    with pytest.raises(ValueError, match="safety.mode"):
        AgentConfig.load(config_path, workspace=tmp_path)


def test_approval_must_be_a_subset_of_motion_allowlist(tmp_path):
    config_path = tmp_path / "agent.yaml"
    config_path.write_text(
        yaml.safe_dump(
            {
                "safety": {
                    "mode": "motion",
                    "motion_allowlist": ["grip"],
                    "approved_tools": ["open_hand"],
                }
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="subset"):
        AgentConfig.load(config_path, workspace=tmp_path)
