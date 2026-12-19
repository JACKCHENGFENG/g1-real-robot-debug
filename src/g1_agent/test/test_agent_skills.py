from __future__ import annotations

from pathlib import Path

from g1_agent.skills import register_skills
from g1_agent.tools.base import (
    Tool,
    ToolContext,
    ToolRegistry,
    ToolRisk,
    ToolSpec,
    object_schema,
)


def _fix_tool(name, handler):
    return Tool(
        spec=ToolSpec(
            name=name,
            description="test fixture",
            input_schema=object_schema(),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )


def test_robot_health_composes_the_three_read_only_tools(tmp_path):
    registry = ToolRegistry()
    registry.register(
        _fix_tool(
            "run_preflight",
            lambda _args, _ctx: {
                "exit_code": 1,
                "stdout": "BLOCKERS\n  - right hand protection\n",
                "stderr": "",
                "read_only": True,
            },
        )
    )
    registry.register(
        _fix_tool(
            "get_world_state",
            lambda _args, _ctx: {
                "mode": "fixture_snapshot",
                "live": False,
                "stale_observations": ["pose", "scene"],
                "observations": {
                    "pose": {
                        "source": "tools/fixtures/current_pose.json",
                        "timestamp": "2026-12-15T20:25:00+09:00",
                        "timestamp_source": "file_mtime",
                        "age_s": 100.0,
                        "live": False,
                        "stale": True,
                        "error": None,
                        "data": {"q": [0.0] * 29},
                    }
                },
            },
        )
    )
    registry.register(
        _fix_tool(
            "check_plan_start_state",
            lambda _args, _ctx: {
                "plan": "moveit_plan_staged.json",
                "max_delta_rad": 0.12,
                "worst_joint": "right_elbow_joint",
                "within_tolerance": False,
            },
        )
    )
    register_skills(registry, mode="read_only")

    result = registry.invoke(
        "robot_health", {}, ToolContext(workspace=tmp_path)
    )
    assert result.ok
    report = result.data
    assert report["mode"] == "read_only"
    assert report["motion_tools_registered"] == []
    assert report["preflight"]["exit_code"] == 1
    assert "BLOCKERS" in report["preflight"]["output"]
    assert report["world"]["live"] is False
    assert report["world"]["stale_observations"] == ["pose", "scene"]
    assert "data" not in report["world"]["observations"]["pose"]
    assert report["plan_start_state"]["worst_joint"] == "right_elbow_joint"
    assert len(report["limitations"]) == 3


def test_robot_health_describes_live_world_mode_without_pretending_motion(tmp_path):
    registry = ToolRegistry()
    registry.register(
        _fix_tool(
            "run_preflight",
            lambda _args, _ctx: {"exit_code": 0, "stdout": "", "stderr": ""},
        )
    )
    registry.register(
        _fix_tool(
            "get_world_state",
            lambda _args, _ctx: {
                "mode": "live_read_only",
                "live": False,
                "stale_observations": ["scene"],
                "observations": {},
            },
        )
    )
    registry.register(
        _fix_tool(
            "check_plan_start_state",
            lambda _args, _ctx: {"within_tolerance": False},
        )
    )
    register_skills(registry, mode="read_only")
    result = registry.invoke(
        "robot_health", {}, ToolContext(workspace=tmp_path)
    )
    assert result.ok
    assert result.data["world"]["mode"] == "live_read_only"
    assert "one-shot read-only" in result.data["limitations"][0]
    assert "motion-enabling closed loop" in result.data["limitations"][0]
