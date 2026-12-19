"""Structured, append-only execution records for robot runs.

Every run gets its own directory under the workspace ``log/`` tree with a
``run.json`` manifest and an ``events.jsonl`` stream.  Events are written in
order and flushed immediately; a crash leaves the events already emitted.
The record is an audit trail, not a control channel: nothing reads it to make
a safety decision.

Keeping this pure means the shell wrappers and ROS nodes can adopt it without
pulling ROS into offline tools.
"""

from __future__ import annotations

import hashlib
import json
import os
import secrets
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

from .artifacts import canonical_json, write_json_atomic


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class RunRecorder:
    """Append-only JSONL event log plus a run manifest."""

    def __init__(self, run_dir: str | Path, metadata: Optional[dict] = None):
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.run_id = self.run_dir.name
        self.events_path = self.run_dir / "events.jsonl"
        self.manifest_path = self.run_dir / "run.json"
        self._sequence = 0
        manifest = {
            "schema_version": 1,
            "run_id": self.run_id,
            "started_at": _utc_now(),
            "pid": os.getpid(),
            "argv": list(sys.argv),
        }
        if metadata:
            manifest.update(metadata)
        write_json_atomic(self.manifest_path, manifest)

    @classmethod
    def create(
        cls,
        root: str | Path,
        *,
        kind: str,
        metadata: Optional[dict] = None,
        run_id: Optional[str] = None,
    ) -> "RunRecorder":
        if run_id is None:
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            run_id = (
                f"{stamp}-{kind}-{os.getpid()}-"
                f"{secrets.token_hex(3)}"
            )
        payload = {"kind": str(kind)}
        if metadata:
            payload.update(metadata)
        return cls(Path(root) / run_id, payload)

    def emit(self, event: str, **fields: Any) -> dict:
        self._sequence += 1
        record = {
            "seq": self._sequence,
            "ts": _utc_now(),
            "event": str(event),
        }
        record.update(fields)
        line = json.dumps(record, ensure_ascii=False, allow_nan=False, default=str)
        with open(self.events_path, "a", encoding="utf-8") as handle:
            handle.write(line)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        return record

    def record_artifact(self, name: str, document: Any) -> Path:
        """Save a JSON artifact beside the events and log its content hash."""
        target = self.run_dir / name
        write_json_atomic(target, document)
        self.emit(
            "artifact_written",
            name=name,
            path=str(target),
            sha256=hashlib.sha256(
                canonical_json(document).encode("utf-8")
            ).hexdigest(),
        )
        return target

    def close(self, status: str = "finished", **fields: Any) -> None:
        self.emit("run_finished", status=str(status), **fields)
