"""Fixture-backed world state with explicit freshness and provenance.

This is deliberately *not* a live perception loop. It turns the current
``tools/fixtures`` files into a timestamped snapshot so the agent can reason
about pose, hand state and scene while knowing their age and origin. Every
observation is marked ``live: false``; real-time scene updates remain a
future layer and are required before any motion capability is enabled.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping


def _utc(value: datetime) -> datetime:
    if value.tzinfo is None:
        return value.replace(tzinfo=timezone.utc)
    return value.astimezone(timezone.utc)


def _parse_timestamp(value: str) -> datetime:
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    # Python 3.10's fromisoformat requires the colon in a numeric UTC offset;
    # current_hands.json (written by tools/save_hand_state.py) uses +0900.
    text = re.sub(r"([+-]\d{2})(\d{2})$", r"\1:\2", text)
    return _utc(datetime.fromisoformat(text))


def _display_path(path: Path, workspace: Path) -> str:
    try:
        return str(path.resolve().relative_to(workspace.resolve()))
    except ValueError:
        return str(path)


@dataclass
class Observation:
    name: str
    data: Any
    source: str
    timestamp: str | None
    age_s: float | None
    live: bool = False
    stale: bool = True
    timestamp_source: str = "file_mtime"
    error: str | None = None

    def to_dict(self, *, include_data: bool = True) -> dict[str, Any]:
        result: dict[str, Any] = {
            "source": self.source,
            "timestamp": self.timestamp,
            "timestamp_source": self.timestamp_source,
            "age_s": self.age_s,
            "live": self.live,
            "stale": self.stale,
            "error": self.error,
        }
        if include_data:
            result["data"] = self.data
        return result


@dataclass
class WorldSnapshot:
    captured_at: str
    mode: str
    observations: dict[str, Observation]

    @property
    def live(self) -> bool:
        return bool(self.observations) and all(
            observation.live for observation in self.observations.values()
        )

    @property
    def stale_observations(self) -> list[str]:
        return sorted(
            name for name, observation in self.observations.items() if observation.stale
        )

    def summary(self) -> dict[str, Any]:
        return {
            "captured_at": self.captured_at,
            "mode": self.mode,
            "live": self.live,
            "stale_observations": self.stale_observations,
            "observations": {
                name: observation.to_dict(include_data=False)
                for name, observation in sorted(self.observations.items())
            },
        }

    def to_dict(self, *, include_data: bool = True) -> dict[str, Any]:
        return {
            "captured_at": self.captured_at,
            "mode": self.mode,
            "live": self.live,
            "stale_observations": self.stale_observations,
            "observations": {
                name: observation.to_dict(include_data=include_data)
                for name, observation in sorted(self.observations.items())
            },
        }


class WorldStore:
    """Read fixtures and return one freshness-tagged snapshot."""

    _FILES: Mapping[str, tuple[str, str | None]] = {
        "pose": ("current_pose.json", None),
        "hands": ("current_hands.json", "saved_at"),
        "scene": ("bottle_scene.json", "measured_at"),
    }

    def __init__(
        self,
        workspace: str | Path,
        fixtures_dir: str | Path,
        *,
        stale_after_s: float = 300.0,
        clock: Callable[[], datetime] | None = None,
    ) -> None:
        self.workspace = Path(workspace).expanduser().resolve()
        self.fixtures_dir = Path(fixtures_dir).expanduser().resolve()
        self.stale_after_s = float(stale_after_s)
        self._clock = clock or (lambda: datetime.now(timezone.utc))

    def snapshot(self, *, now: datetime | None = None) -> WorldSnapshot:
        moment = _utc(now or self._clock())
        observations: dict[str, Observation] = {}
        for name, (filename, timestamp_key) in self._FILES.items():
            observations[name] = self._observe(
                name, self.fixtures_dir / filename, timestamp_key, moment
            )
        return WorldSnapshot(
            captured_at=moment.isoformat(),
            mode="fixture_snapshot",
            observations=observations,
        )

    def _observe(
        self,
        name: str,
        path: Path,
        timestamp_key: str | None,
        now: datetime,
    ) -> Observation:
        source = _display_path(path, self.workspace)
        if not path.is_file():
            return Observation(
                name=name,
                data=None,
                source=source,
                timestamp=None,
                age_s=None,
                live=False,
                stale=True,
                error="file not found",
            )

        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001 -- report the malformed fixture
            return Observation(
                name=name,
                data=None,
                source=source,
                timestamp=None,
                age_s=None,
                live=False,
                stale=True,
                error=f"{type(exc).__name__}: {exc}",
            )

        mtime = datetime.fromtimestamp(path.stat().st_mtime, tz=timezone.utc)
        timestamp = mtime
        timestamp_source = "file_mtime"
        error: str | None = None
        raw_timestamp = data.get(timestamp_key) if isinstance(data, dict) and timestamp_key else None
        if isinstance(raw_timestamp, str) and raw_timestamp.strip():
            try:
                timestamp = _parse_timestamp(raw_timestamp)
                timestamp_source = timestamp_key or "metadata"
            except ValueError as exc:
                error = f"could not parse {timestamp_key}: {exc}"
                timestamp = mtime
                timestamp_source = "file_mtime"
        age_s = (now - timestamp).total_seconds()
        stale = error is not None or age_s < 0 or age_s > self.stale_after_s

        return Observation(
            name=name,
            data=data,
            source=source,
            timestamp=timestamp.isoformat(),
            age_s=round(age_s, 3),
            live=False,
            stale=stale,
            timestamp_source=timestamp_source,
            error=error,
        )
