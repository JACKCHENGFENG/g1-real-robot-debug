from __future__ import annotations

from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from g1_core.approval import ApprovalToken
from g1_agent.safety import SafetyGate, SafetyPolicy
from g1_agent.tools.base import ToolContext, ToolRisk, ToolSpec, object_schema


def _spec(name: str, risk: ToolRisk, *, enabled: bool = True) -> ToolSpec:
    return ToolSpec(
        name=name,
        description="test capability",
        input_schema=object_schema(),
        risk=risk,
        enabled=enabled,
    )


def test_read_only_tools_are_allowed_in_every_mode():
    spec = _spec("look", ToolRisk.READ_ONLY)
    for mode in ("read_only", "motion"):
        gate = SafetyGate(SafetyPolicy(mode=mode))
        assert gate.check(spec).allowed is True


def test_motion_is_denied_in_read_only_mode():
    gate = SafetyGate(SafetyPolicy())
    decision = gate.check(_spec("move", ToolRisk.MOTION))
    assert decision.allowed is False
    assert "motion is disabled" in decision.reason


def test_motion_requires_allowlist_and_explicit_approval():
    spec = _spec("move", ToolRisk.MOTION)
    no_allowlist = SafetyGate(SafetyPolicy(mode="motion"))
    assert no_allowlist.check(spec).allowed is False

    not_approved = SafetyGate(
        SafetyPolicy(mode="motion", motion_allowlist=("move",))
    )
    decision = not_approved.check(spec)
    assert decision.allowed is False
    assert "explicit human approval" in decision.reason

    approved = SafetyGate(
        SafetyPolicy(
            mode="motion",
            motion_allowlist=("move",),
            approved_tools=("move",),
        )
    )
    assert approved.check(spec).allowed is True


def test_disabled_tool_is_denied():
    gate = SafetyGate(SafetyPolicy(mode="motion", motion_allowlist=("move",), approved_tools=("move",)))
    decision = gate.check(_spec("move", ToolRisk.MOTION, enabled=False))
    assert decision.allowed is False
    assert "disabled" in decision.reason


def test_policy_rejects_approval_outside_allowlist():
    with pytest.raises(ValueError, match="subset"):
        SafetyPolicy(mode="motion", motion_allowlist=("move",), approved_tools=("grip",))


def test_motion_call_requires_an_argument_and_artifact_bound_token(tmp_path):
    spec = _spec("move", ToolRisk.MOTION)
    gate = SafetyGate(
        SafetyPolicy(
            mode="motion",
            motion_allowlist=("move",),
            approved_tools=("move",),
        )
    )
    now = datetime(2026, 12, 18, 12, 0, tzinfo=timezone.utc)
    arguments = {"delta": 0.1}
    token = ApprovalToken.issue(
        tool="move", arguments=arguments, artifact_id="plan-1",
        ttl_s=60, now=now,
    )
    context = ToolContext(
        workspace=tmp_path,
        metadata={"plan_artifact_id": "plan-1", "approval": token.to_dict()},
    )

    assert gate.check(spec).allowed is True  # static policy alone
    assert gate.check_call(spec, arguments, ToolContext(tmp_path), now=now).allowed is False
    allowed = gate.check_call(spec, arguments, context, now=now)
    assert allowed.allowed is True
    assert "approval" in allowed.reason
    # The same single-use token cannot drive a second call.
    replay = gate.check_call(spec, arguments, context, now=now)
    assert replay.allowed is False
    assert "already used" in replay.reason
    # A different argument or artifact does not match a fresh token.
    other_token = ApprovalToken.issue(
        tool="move", arguments={"delta": 0.2}, artifact_id="plan-1",
        ttl_s=60, now=now,
    )
    other = ToolContext(
        workspace=tmp_path,
        metadata={"plan_artifact_id": "plan-1", "approval": other_token.to_dict()},
    )
    assert gate.check_call(spec, arguments, other, now=now).allowed is False
    wrong_artifact = ToolContext(
        workspace=tmp_path,
        metadata={"plan_artifact_id": "plan-2", "approval": other_token.to_dict()},
    )
    assert gate.check_call(spec, {"delta": 0.2}, wrong_artifact, now=now).allowed is False
    assert gate.check_call(
        spec, arguments, context, now=now + timedelta(seconds=61)
    ).allowed is False
