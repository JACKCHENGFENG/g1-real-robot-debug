"""Composition root for the read-only G1 robot-agent layer."""

from __future__ import annotations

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
from .tools.world import build_world_state_tool
from .world.state import WorldStore


def build_world_store(config: AgentConfig) -> WorldStore:
    return WorldStore(
        config.workspace,
        config.fixtures_dir,
        stale_after_s=config.world_stale_after_s,
    )


def build_tool_context(config: AgentConfig) -> ToolContext:
    return ToolContext(
        workspace=config.workspace,
        metadata={"config_path": str(config.config_path) if config.config_path else None},
    )


def build_registry(
    config: AgentConfig, *, world: WorldStore | None = None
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
