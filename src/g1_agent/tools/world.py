"""Read-only world snapshot capability."""

from __future__ import annotations

from g1_core.world import WorldProvider

from .base import Tool, ToolRisk, ToolSpec, object_schema


def build_world_state_tool(world: WorldProvider) -> Tool:
    def handler(_arguments, _context):
        return world.snapshot().to_dict()

    return Tool(
        spec=ToolSpec(
            name="get_world_state",
            description=(
                "Read the current pose, hand state and measured scene snapshot. "
                "Every observation carries source, timestamp, age, live and "
                "stale flags plus the snapshot mode, so fixture and one-shot "
                "read-only live samples remain distinguishable."
            ),
            input_schema=object_schema(),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )
