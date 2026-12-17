from __future__ import annotations

from datetime import datetime, timezone

import pytest

from g1_agent.memory.audit import AuditLog

NOW = datetime(2026, 12, 16, 1, 2, 3, tzinfo=timezone.utc)


def test_audit_writes_append_only_jsonl(tmp_path):
    log = AuditLog(tmp_path / "audit", run_id="run-1", clock=lambda: NOW)
    log.record("run_started", task="test")
    log.record("tool_result", tool="echo", ok=True)

    records = log.read()
    assert [record["event"] for record in records] == ["run_started", "tool_result"]
    assert records[0]["run_id"] == "run-1"
    assert records[0]["ts"] == NOW.isoformat()
    assert records[0]["task"] == "test"
    assert log.path.is_file()
    assert log.path.parent == (tmp_path / "audit").resolve()


def test_audit_rejects_reserved_field_names(tmp_path):
    log = AuditLog(tmp_path, run_id="run-2", clock=lambda: NOW)
    with pytest.raises(ValueError, match="reserved audit field"):
        log.record("started", ts="override")
