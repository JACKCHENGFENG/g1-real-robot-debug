from __future__ import annotations

import json
import os
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import pytest

from g1_agent.tools.base import (
    Tool,
    ToolContext,
    ToolRegistry,
    ToolRisk,
    ToolSpec,
    object_schema,
)
from g1_agent.tools.plans import (
    build_check_plan_start_state_tool,
    build_read_plan_tool,
)
from g1_agent.tools.preflight import build_preflight_tool
from g1_agent.world.joints import BODY_JOINT_NAMES
from g1_agent.world.state import WorldStore

NOW = datetime(2026, 12, 16, 0, 0, tzinfo=timezone.utc)
FINGERS = ["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"]
BODY_Q = [0.01 * index for index in range(len(BODY_JOINT_NAMES))]
LEFT_HAND = [0.001 * index for index in range(7)]
RIGHT_HAND = [-0.001 * index for index in range(7)]
ALL_JOINT_NAMES = list(BODY_JOINT_NAMES) + [
    f"left_hand_{finger}_joint" for finger in FINGERS
] + [f"right_hand_{finger}_joint" for finger in FINGERS]
ALL_POSITIONS = BODY_Q + LEFT_HAND + RIGHT_HAND


def _context(tmp_path: Path) -> ToolContext:
    return ToolContext(workspace=tmp_path)


def _echo_tool(risk: ToolRisk = ToolRisk.READ_ONLY) -> tuple[Tool, list[dict[str, Any]]]:
    calls: list[dict[str, Any]] = []

    def handler(arguments, _context):
        calls.append(arguments)
        return {"echo": arguments["value"]}

    spec = ToolSpec(
        name="echo",
        description="Echo a value.",
        input_schema=object_schema(
            {"value": {"type": "string", "minLength": 1}}, required=("value",)
        ),
        risk=risk,
    )
    return Tool(spec=spec, handler=handler), calls


def test_registry_validates_arguments_and_lists_openai_schema(tmp_path):
    tool, calls = _echo_tool()
    registry = ToolRegistry()
    registry.register(tool)

    assert registry.names() == ["echo"]
    assert registry.openai_tools()[0]["function"]["name"] == "echo"
    result = registry.invoke("echo", {"value": "ok"}, _context(tmp_path))
    assert result.ok
    assert result.data == {"echo": "ok"}
    assert calls == [{"value": "ok"}]

    missing = registry.invoke("echo", {}, _context(tmp_path))
    assert missing.ok is False
    assert "required" in missing.error

    extra = registry.invoke("echo", {"value": "ok", "extra": 1}, _context(tmp_path))
    assert extra.ok is False
    assert "additional properties" in extra.error.lower()

    unknown = registry.invoke("nope", {}, _context(tmp_path))
    assert unknown.ok is False
    assert "unknown tool" in unknown.error


def test_registry_rejects_duplicate_tools(tmp_path):
    tool, _ = _echo_tool()
    registry = ToolRegistry()
    registry.register(tool)
    with pytest.raises(ValueError):
        registry.register(tool)


def test_tool_schema_must_be_closed():
    with pytest.raises(ValueError, match="additionalProperties"):
        ToolSpec(
            name="bad",
            description="missing additionalProperties",
            input_schema={"type": "object", "properties": {}},
        )


def test_preflight_tool_runs_the_fixed_script(tmp_path):
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    script = scripts / "ai_preflight.sh"
    script.write_text(
        "#!/usr/bin/env bash\n"
        "echo read-only-ok\n"
        "echo a-warning >&2\n"
        "exit 3\n",
        encoding="utf-8",
    )
    script.chmod(0o755)
    tool = build_preflight_tool(tmp_path)
    payload = tool.handler({}, _context(tmp_path))
    assert payload["exit_code"] == 3
    assert payload["stdout"] == "read-only-ok\n"
    assert payload["stderr"] == "a-warning\n"
    assert payload["read_only"] is True


def _write_plan(fixtures: Path, positions: list[float] | None = None) -> Path:
    fixtures.mkdir(parents=True, exist_ok=True)
    zero_q = [0.0] * len(ALL_JOINT_NAMES)
    plan = {
        "created_at": "2026-12-15T20:26:01+09:00",
        "method": "test plan",
        "target": {"grasp_height_above_table": 0.1},
        "hand": {"approach": "closed", "descent": "open"},
        "hand_actions": [],
        "joint_names": ALL_JOINT_NAMES,
        "stages": [
            {
                "name": "approach",
                "kind": "joint_space",
                "hand": "closed",
                "points": [
                    {"t": 0.0, "q": list(zero_q)},
                    {"t": 1.0, "q": list(zero_q)},
                ],
                "segments": [
                    {
                        "name": "approach_1",
                        "duration_s": 1.0,
                        "points": [
                            {"t": 0.0, "q": list(zero_q)},
                            {"t": 1.0, "q": list(zero_q)},
                        ],
                    }
                ],
                "validation": {"max_excursion_rad": 0.4},
            }
        ],
        "start_state": {
            "joint_names": ALL_JOINT_NAMES,
            "positions": positions if positions is not None else ALL_POSITIONS,
            "checked_valid_in_moveit": True,
        },
        "validation": {"ok": True},
    }
    path = fixtures / "plan.json"
    path.write_text(json.dumps(plan), encoding="utf-8")
    return path


def test_read_plan_tool_summarizes_without_executing(tmp_path):
    fixtures = tmp_path / "fixtures"
    _write_plan(fixtures)
    tool = build_read_plan_tool(fixtures)
    payload = tool.handler({"path": "plan.json"}, _context(tmp_path))
    assert payload["path"] == "plan.json"
    assert payload["stage_count"] == 1
    assert payload["start_state"]["joint_count"] == 43
    assert payload["stages"][0]["segments"][0]["duration_s"] == 1.0


def test_read_plan_tool_refuses_escape_from_fixtures(tmp_path):
    fixtures = tmp_path / "fixtures"
    _write_plan(fixtures)
    tool = build_read_plan_tool(fixtures)
    for path in ("../secret.json", "/etc/passwd", "plan.txt"):
        try:
            tool.handler({"path": path}, _context(tmp_path))
        except Exception as exc:
            assert "plan path" in str(exc) or "plan file" in str(exc)
        else:  # pragma: no cover
            raise AssertionError(f"expected rejection for {path!r}")


def _write_world_fixtures(tmp_path: Path) -> Path:
    fixtures = tmp_path / "fixtures"
    fixtures.mkdir()
    pose = fixtures / "current_pose.json"
    pose.write_text(json.dumps({"q": BODY_Q}), encoding="utf-8")
    os.utime(pose, (NOW.timestamp(), NOW.timestamp()))
    (fixtures / "current_hands.json").write_text(
        json.dumps(
            {
                "saved_at": NOW.isoformat(),
                "fingers": FINGERS,
                "left": LEFT_HAND,
                "right": RIGHT_HAND,
            }
        ),
        encoding="utf-8",
    )
    (fixtures / "bottle_scene.json").write_text(
        json.dumps({"measured_at": NOW.isoformat()}), encoding="utf-8"
    )
    return fixtures


def test_check_plan_start_state_reports_deviation(tmp_path):
    fixtures = _write_world_fixtures(tmp_path)
    positions = list(ALL_POSITIONS)
    positions[BODY_JOINT_NAMES.index("right_elbow_joint")] += 0.123
    _write_plan(fixtures, positions=positions)
    world = WorldStore(tmp_path, fixtures, stale_after_s=300, clock=lambda: NOW)
    tool = build_check_plan_start_state_tool(world, fixtures, tolerance_rad=0.05)
    payload = tool.handler({"path": "plan.json"}, _context(tmp_path))

    assert payload["joints_compared"] == 43
    assert payload["missing_joints"] == []
    assert payload["worst_joint"] == "right_elbow_joint"
    assert payload["max_delta_rad"] == 0.123
    assert payload["within_tolerance"] is False
    assert payload["stale_observations"] == []
    assert payload["live"] is False
    assert payload["over_tolerance"] == [
        {"joint": "right_elbow_joint", "delta_rad": 0.123}
    ]
