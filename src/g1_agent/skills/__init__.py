"""Higher-level deterministic skills composed from read-only tools."""

from __future__ import annotations

from ..tools.base import ToolRegistry
from .health import build_robot_health_skill


def register_skills(registry: ToolRegistry, *, mode: str = "read_only") -> None:
    registry.register(build_robot_health_skill(registry, mode=mode))


__all__ = ["register_skills", "build_robot_health_skill"]
