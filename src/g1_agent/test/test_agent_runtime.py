from __future__ import annotations

import json
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path

from g1_core.approval import ApprovalToken
from g1_agent.runtime.agent import AgentRuntime
from g1_agent.runtime.planner import AssistantTurn, ToolCall
from g1_agent.safety import SafetyGate, SafetyPolicy
from g1_agent.tools.base import (
    Tool,
    ToolContext,
    ToolRegistry,
    ToolRisk,
    ToolSpec,
    object_schema,
)


class ScriptedModel:
    model_id = "scripted"

    def __init__(self, turns):
        self.turns = list(turns)
        self.calls = []

    def complete(self, messages, tools):
        self.calls.append(
            {"messages": deepcopy(messages), "tools": deepcopy(tools)}
        )
        if not self.turns:
            raise AssertionError("model called after its scripted turns ended")
        return self.turns.pop(0)


def _tool(name, handler, risk=ToolRisk.READ_ONLY, schema=None):
    spec = ToolSpec(
        name=name,
        description="test tool",
        input_schema=schema or object_schema(),
        risk=risk,
    )
    return Tool(spec=spec, handler=handler)


def _runtime(
    tmp_path, model, registry, *, policy=None, max_steps=4, max_chars=16000,
    context_metadata=None,
):
    return AgentRuntime(
        registry=registry,
        safety_gate=SafetyGate(policy or SafetyPolicy()),
        model=model,
        context=ToolContext(workspace=tmp_path, metadata=context_metadata or {}),
        audit_dir=tmp_path / "audit",
        max_steps=max_steps,
        max_tool_output_chars=max_chars,
    )


def _events(result):
    return [
        json.loads(line)["event"]
        for line in result.audit_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]


def test_run_without_tools_returns_answer_and_audit(tmp_path):
    registry = ToolRegistry()
    model = ScriptedModel([AssistantTurn(content="ready")])
    result = _runtime(tmp_path, model, registry).run("status?")

    assert result.answer == "ready"
    assert result.steps == 1
    assert result.tool_calls == 0
    assert result.stopped_reason == "completed"
    assert _events(result) == ["run_started", "assistant", "run_finished"]
    assert model.calls[0]["messages"][0]["role"] == "system"
    assert model.calls[0]["messages"][1]["content"] == "status?"


def test_tool_call_result_is_fed_back_to_model(tmp_path):
    calls = []

    def echo(arguments, _context):
        calls.append(arguments)
        return {"echo": arguments["value"]}

    registry = ToolRegistry()
    registry.register(
        _tool(
            "echo",
            echo,
            schema=object_schema(
                {"value": {"type": "string"}}, required=("value",)
            ),
        )
    )
    model = ScriptedModel(
        [
            AssistantTurn(
                tool_calls=[
                    ToolCall(id="call_1", name="echo", arguments={"value": "hi"})
                ]
            ),
            AssistantTurn(content="done"),
        ]
    )
    result = _runtime(tmp_path, model, registry).run("echo hi")

    assert result.answer == "done"
    assert result.tool_calls == 1
    assert calls == [{"value": "hi"}]
    second_messages = model.calls[1]["messages"]
    tool_message = second_messages[-1]
    assert tool_message["role"] == "tool"
    assert tool_message["tool_call_id"] == "call_1"
    assert '"echo": "hi"' in tool_message["content"]
    assert "tool_call" in _events(result)
    assert "tool_result" in _events(result)


def test_motion_tool_is_denied_in_read_only_mode(tmp_path):
    motion_calls = []

    def move(_arguments, _context):
        motion_calls.append(True)
        return {"moved": True}

    registry = ToolRegistry()
    registry.register(_tool("move", move, risk=ToolRisk.MOTION))
    model = ScriptedModel(
        [
            AssistantTurn(
                tool_calls=[ToolCall(id="call_1", name="move", arguments={})]
            ),
            AssistantTurn(content="motion is disabled"),
        ]
    )
    result = _runtime(tmp_path, model, registry).run("move")

    assert motion_calls == []
    assert result.denied_tool_calls == 1
    assert result.tool_calls == 1
    tool_message = model.calls[1]["messages"][-1]
    assert tool_message["role"] == "tool"
    assert "safety_gate" in tool_message["content"]
    assert "safety_denied" in _events(result)


def test_motion_tool_requires_bound_approval_and_consumes_it_once(tmp_path):
    calls = []

    def move(arguments, _context):
        calls.append(arguments)
        return {"moved": True}

    registry = ToolRegistry()
    registry.register(_tool("move", move, risk=ToolRisk.MOTION))
    token = ApprovalToken.issue(
        tool="move", arguments={}, artifact_id="plan-123",
        ttl_s=60, now=datetime.now(timezone.utc),
    )
    policy = SafetyPolicy(
        mode="motion", motion_allowlist=("move",), approved_tools=("move",)
    )
    model = ScriptedModel(
        [
            AssistantTurn(
                tool_calls=[ToolCall(id="call_1", name="move", arguments={})]
            ),
            AssistantTurn(
                tool_calls=[ToolCall(id="call_2", name="move", arguments={})]
            ),
            AssistantTurn(content="done"),
        ]
    )
    result = _runtime(
        tmp_path, model, registry, policy=policy,
        context_metadata={
            "plan_artifact_id": "plan-123",
            "approval": token.to_dict(),
        },
    ).run("move")

    assert calls == [{}]
    assert result.denied_tool_calls == 1
    assert result.tool_calls == 2
    messages = model.calls[-1]["messages"]
    tool_results = [message for message in messages if message["role"] == "tool"]
    assert "already used" in tool_results[-1]["content"]


def test_invalid_arguments_are_reported_without_calling_handler(tmp_path):
    calls = []

    def echo(arguments, _context):
        calls.append(arguments)
        return {"echo": arguments["value"]}

    registry = ToolRegistry()
    registry.register(
        _tool(
            "echo",
            echo,
            schema=object_schema(
                {"value": {"type": "string"}}, required=("value",)
            ),
        )
    )
    model = ScriptedModel(
        [
            AssistantTurn(
                tool_calls=[
                    ToolCall(
                        id="call_1",
                        name="echo",
                        arguments={},
                        argument_error="arguments are not valid JSON: oops",
                    )
                ]
            ),
            AssistantTurn(content="bad call handled"),
        ]
    )
    result = _runtime(tmp_path, model, registry).run("echo")

    assert calls == []
    assert result.denied_tool_calls == 0
    tool_message = model.calls[1]["messages"][-1]
    assert "invalid arguments" in tool_message["content"]


def test_max_steps_stops_the_loop_and_logs_it(tmp_path):
    registry = ToolRegistry()
    registry.register(_tool("look", lambda _args, _context: {"ok": True}))
    call = AssistantTurn(
        tool_calls=[ToolCall(id="call_1", name="look", arguments={})]
    )
    model = ScriptedModel([call, call, call])
    result = _runtime(tmp_path, model, registry, max_steps=2).run("loop")

    assert result.stopped_reason == "max_steps"
    assert result.steps == 2
    assert result.tool_calls == 2
    assert _events(result)[-1] == "run_stopped"


def test_large_tool_output_is_truncated_but_still_valid_json(tmp_path):
    registry = ToolRegistry()
    registry.register(
        _tool("big", lambda _args, _context: {"text": "x" * 1000})
    )
    model = ScriptedModel(
        [
            AssistantTurn(
                tool_calls=[ToolCall(id="call_1", name="big", arguments={})]
            ),
            AssistantTurn(content="done"),
        ]
    )
    _runtime(tmp_path, model, registry, max_chars=100).run("big")
    tool_message = model.calls[1]["messages"][-1]
    payload = json.loads(tool_message["content"])
    assert payload["truncated"] is True
    assert payload["original_chars"] > 100
