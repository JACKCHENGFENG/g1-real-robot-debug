"""Shared, read-only world snapshot schema.

The agent and any future live executor must describe observations the same
way: what was measured, where it came from, when it was captured, how old it
is, and whether it is live.  Keeping the schema here lets a fixture-backed
provider and a future ROS/camera provider satisfy the same interface without
the agent depending on a particular file layout.

This module contains no I/O.  ``g1_agent.world.state.WorldStore`` is the
default fixture adapter and returns every observation with ``live=False``.
``g1_agent.world.live.LiveWorldProvider`` is an explicitly selected read-only
adapter for one-shot ROS/hand/live-scene sampling; it is not a motion
capability.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from typing import Any, Protocol, runtime_checkable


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
            name for name, observation in self.observations.items()
            if observation.stale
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


@runtime_checkable
class WorldProvider(Protocol):
    """Read-only boundary shared by fixture and future live world sources."""

    def snapshot(self, *, now: datetime | None = None) -> WorldSnapshot:
        ...
