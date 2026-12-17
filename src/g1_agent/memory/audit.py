"""Append-only JSONL audit log for every agent run."""

from __future__ import annotations

import json
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable


class AuditLog:
    def __init__(
        self,
        directory: str | Path,
        *,
        run_id: str | None = None,
        clock: Callable[[], datetime] | None = None,
    ) -> None:
        self.directory = Path(directory).expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.run_id = run_id or (
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            + "-"
            + uuid.uuid4().hex[:8]
        )
        self.path = self.directory / f"{self.run_id}.jsonl"
        self._clock = clock or (lambda: datetime.now(timezone.utc))

    def record(self, event: str, **fields: Any) -> None:
        reserved = sorted(set(fields) & {"ts", "run_id"})
        if reserved:
            raise ValueError(f"reserved audit field(s): {reserved}")
        entry: dict[str, Any] = {
            "ts": self._clock().isoformat(),
            "run_id": self.run_id,
            "event": event,
        }
        entry.update(fields)
        with self.path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(entry, ensure_ascii=False, default=str) + "\n")

    def read(self) -> list[dict[str, Any]]:
        if not self.path.is_file():
            return []
        return [
            json.loads(line)
            for line in self.path.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
