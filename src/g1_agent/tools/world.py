"""Read-only world snapshot capability."""

from __future__ import annotations

from ..world.state import WorldStore
from .base import Tool, ToolRisk, ToolSpec, object_schema


def build_world_state_tool(world: WorldStore) -> Tool:
    def handler(_arguments, _context):
        return world.snapshot().to_dict()

    return Tool(
        spec=ToolSpec(
            name="get_world_state",
            description=(
                "Read the current pose, hand state and measured scene snapshot. "
                "Every observation carries timestamp, age and live=false. "
                "This is a fixture snapshot, not live perception."
            ),
            input_schema=object_schema(),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )
