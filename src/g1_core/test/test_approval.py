"""Approval tokens bind tool, arguments, artifact and expiry."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone

import pytest

from g1_core.approval import (
    ApprovalError,
    ApprovalToken,
    parse_time,
)

NOW = datetime(2026, 12, 18, 12, 0, tzinfo=timezone.utc)


def test_issue_roundtrip_and_exact_call_verification():
    token = ApprovalToken.issue(
        tool="run_prepared_plan",
        arguments={"plan": "grasp.json", "speed": 0.1},
        artifact_id="a" * 64,
        ttl_s=60,
        now=NOW,
    )
    rebuilt = ApprovalToken.from_dict(token.to_dict())
    rebuilt.verify(
        tool="run_prepared_plan",
        arguments={"plan": "grasp.json", "speed": 0.1},
        artifact_id="a" * 64,
        now=NOW + timedelta(seconds=30),
    )
    assert rebuilt.nonce


def test_every_bound_field_is_enforced():
    token = ApprovalToken.issue(
        tool="run_prepared_plan",
        arguments={"plan": "grasp.json"},
        artifact_id="a" * 64,
        ttl_s=60,
        now=NOW,
    )
    with pytest.raises(ApprovalError, match="tool"):
        token.verify(
            tool="other_tool", arguments={"plan": "grasp.json"},
            artifact_id="a" * 64, now=NOW,
        )
    with pytest.raises(ApprovalError, match="artifact"):
        token.verify(
            tool="run_prepared_plan", arguments={"plan": "grasp.json"},
            artifact_id="b" * 64, now=NOW,
        )
    with pytest.raises(ApprovalError, match="arguments"):
        token.verify(
            tool="run_prepared_plan", arguments={"plan": "changed.json"},
            artifact_id="a" * 64, now=NOW,
        )
    with pytest.raises(ApprovalError, match="expired"):
        token.verify(
            tool="run_prepared_plan", arguments={"plan": "grasp.json"},
            artifact_id="a" * 64, now=NOW + timedelta(seconds=60),
        )


def test_malformed_tokens_and_times_are_rejected():
    with pytest.raises(ApprovalError, match="ttl"):
        ApprovalToken.issue(
            tool="move", arguments={}, artifact_id="a" * 64, ttl_s=0
        )
    with pytest.raises(ApprovalError, match="tool"):
        ApprovalToken.issue(
            tool="", arguments={}, artifact_id="a" * 64, ttl_s=10
        )
    with pytest.raises(ApprovalError, match="arguments"):
        ApprovalToken.issue(
            tool="move", arguments=[], artifact_id="a" * 64, ttl_s=10
        )
    with pytest.raises(ApprovalError, match="boolean"):
        ApprovalToken.from_dict({
            "tool": "move", "artifact_id": "a" * 64,
            "arguments_sha256": "0" * 64,
            "expires_at": NOW.isoformat(), "single_use": "false",
        })
    assert parse_time("2026-12-18T12:00:00Z") == NOW
    with pytest.raises(ApprovalError, match="invalid timestamp"):
        parse_time("not a time")
