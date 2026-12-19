"""Composite read-only robot health report."""

from __future__ import annotations

from typing import Any

from ..tools.base import Tool, ToolRegistry, ToolResult, ToolRisk, ToolSpec, object_schema


def _clip(text: str, limit: int) -> str:
    if len(text) <= limit:
        return text
    return text[:limit] + f"\n...[truncated {len(text) - limit} characters]"


def _preflight_payload(result: ToolResult) -> dict[str, Any]:
    if not result.ok:
        return {"ok": False, "error": result.error}
    data = result.data if isinstance(result.data, dict) else {}
    output = "\n".join(
        part for part in (data.get("stdout", ""), data.get("stderr", "")) if part
    )
    return {
        "ok": True,
        "exit_code": data.get("exit_code"),
        "output": _clip(output, 8000),
    }


def _world_summary(result: ToolResult) -> dict[str, Any]:
    if not result.ok:
        return {"ok": False, "error": result.error}
    data = result.data if isinstance(result.data, dict) else {}
    observations = data.get("observations") or {}
    return {
        "ok": True,
        "mode": data.get("mode"),
        "live": data.get("live"),
        "stale_observations": data.get("stale_observations"),
        "observations": {
            name: {
                key: observation.get(key)
                for key in (
                    "source",
                    "timestamp",
                    "timestamp_source",
                    "age_s",
                    "live",
                    "stale",
                    "error",
                )
            }
            for name, observation in sorted(observations.items())
            if isinstance(observation, dict)
        },
    }


def build_robot_health_skill(registry: ToolRegistry, *, mode: str = "read_only") -> Tool:
    def handler(_arguments, context):
        preflight = registry.invoke("run_preflight", {}, context)
        world = registry.invoke("get_world_state", {}, context)
        plan = registry.invoke("check_plan_start_state", {}, context)
        world_payload = _world_summary(world)
        if plan.ok:
            plan_payload: dict[str, Any] = plan.data
        else:
            plan_payload = {"ok": False, "error": plan.error}
        if world_payload.get("mode") == "live_read_only":
            world_note = (
                "Live world observations are one-shot read-only samples; "
                "this is not a motion-enabling closed loop."
            )
        else:
            world_note = "World observations are fixture snapshots with live=false."
        return {
            "mode": mode,
            "read_only": mode == "read_only",
            "motion_tools_registered": [
                spec.name
                for spec in registry.specs()
                if spec.risk is not ToolRisk.READ_ONLY
            ],
            "preflight": _preflight_payload(preflight),
            "world": world_payload,
            "plan_start_state": plan_payload,
            "limitations": [
                world_note,
                "No motion capability is registered in this package version.",
                "This report does not replace live preflight or MoveIt state validation.",
            ],
        }

    return Tool(
        spec=ToolSpec(
            name="robot_health",
            description=(
                "Run a composite read-only health report: preflight, timestamped "
                "world freshness, and saved-plan start-state comparison."
            ),
            input_schema=object_schema(),
            risk=ToolRisk.READ_ONLY,
            kind="skill",
        ),
        handler=handler,
    )
