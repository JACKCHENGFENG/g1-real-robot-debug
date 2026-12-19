"""Composition root for the read-only G1 robot-agent layer."""

from __future__ import annotations

import json
import os
from pathlib import Path

from g1_core.world import WorldProvider

from .config import AgentConfig
from .runtime.agent import AgentRuntime
from .runtime.planner import ChatModel
from .safety.gate import SafetyGate, SafetyPolicy
from .skills import register_skills
from .tools.base import ToolContext, ToolRegistry
from .tools.plans import (
    build_check_plan_start_state_tool,
    build_read_plan_tool,
)
from .tools.preflight import build_preflight_tool
from .tools.rsi import (
    build_get_episode_tool,
    build_get_policy_tool,
    build_get_scorecard_tool,
    build_list_episodes_tool,
    build_search_incidents_tool,
    build_suggest_policy_patch_tool,
)
from .tools.world import build_world_state_tool
from .world.live import LiveWorldProvider
from .world.state import WorldStore


def build_world_store(config: AgentConfig) -> WorldProvider:
    if config.world_source == "live":
        return LiveWorldProvider(
            config.workspace,
            config.fixtures_dir,
            scene_url=config.live_scene_url,
            stale_after_s=config.world_stale_after_s,
            ros_timeout_s=config.live_ros_timeout_s,
            scene_frames=config.live_scene_frames,
            scene_timeout_s=config.live_scene_timeout_s,
        )
    return WorldStore(
        config.workspace,
        config.fixtures_dir,
        stale_after_s=config.world_stale_after_s,
    )


def build_tool_context(config: AgentConfig) -> ToolContext:
    metadata = {
        "config_path": str(config.config_path) if config.config_path else None
    }
    approval_path = os.environ.get("G1_AGENT_APPROVAL")
    if approval_path:
        path = Path(approval_path).expanduser()
        if not path.is_absolute():
            path = config.workspace / path
        metadata["approval"] = json.loads(path.read_text(encoding="utf-8"))
    artifact_id = os.environ.get("G1_AGENT_PLAN_ARTIFACT_ID")
    if artifact_id:
        metadata["plan_artifact_id"] = artifact_id
    return ToolContext(workspace=config.workspace, metadata=metadata)


def build_registry(
    config: AgentConfig, *, world: WorldProvider | None = None
) -> ToolRegistry:
    world_store = world or build_world_store(config)
    registry = ToolRegistry()
    registry.register(build_world_state_tool(world_store))
    registry.register(build_preflight_tool(config.workspace))
    registry.register(build_read_plan_tool(config.fixtures_dir))
    registry.register(
        build_check_plan_start_state_tool(
            world_store,
            config.fixtures_dir,
            tolerance_rad=config.plan_start_tolerance_rad,
        )
    )
    # P1 offline RSI tools (all read-only; suggest_policy_patch is in-memory).
    registry.register(build_list_episodes_tool(config.workspace))
    registry.register(build_get_episode_tool(config.workspace))
    registry.register(build_search_incidents_tool(config.workspace))
    registry.register(build_get_scorecard_tool(config.workspace))
    registry.register(build_get_policy_tool(config.workspace))
    registry.register(build_suggest_policy_patch_tool(config.workspace))
    register_skills(registry, mode=config.mode)
    return registry


def build_safety_gate(config: AgentConfig) -> SafetyGate:
    return SafetyGate(
        SafetyPolicy(
            mode=config.mode,
            motion_allowlist=config.motion_allowlist,
            approved_tools=config.approved_tools,
        )
    )


def build_runtime(
    config: AgentConfig,
    model: ChatModel,
    *,
    registry: ToolRegistry | None = None,
) -> AgentRuntime:
    registry = registry or build_registry(config)
    return AgentRuntime(
        registry=registry,
        safety_gate=build_safety_gate(config),
        model=model,
        context=build_tool_context(config),
        audit_dir=config.log_dir,
        max_steps=config.max_steps,
        max_tool_output_chars=config.max_tool_output_chars,
    )
