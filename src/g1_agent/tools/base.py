"""Typed tools, schema validation and the tool registry.

This is the boundary agent frameworks put between a model and a robot:
the model may only call registered, described, schema-checked capabilities.
The registry itself does not enforce safety -- ``safety.SafetyGate`` does
that -- but it does refuse unknown tools and malformed arguments.
"""

from __future__ import annotations

import re
import time
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Any, Callable, Mapping

try:
    from jsonschema import Draft202012Validator
except ImportError:  # pragma: no cover -- declared dependency
    Draft202012Validator = None  # type: ignore[assignment, misc]

_NAME_RE = re.compile(r"^[a-z_][a-z0-9_]{0,63}$")


class ToolRisk(str, Enum):
    """How much authority a capability needs."""

    READ_ONLY = "read_only"
    MOTION = "motion"
    EMERGENCY = "emergency"


class ToolArgumentError(ValueError):
    """The model supplied arguments that do not match the tool schema."""


@dataclass(frozen=True)
class ToolSpec:
    name: str
    description: str
    input_schema: dict[str, Any]
    risk: ToolRisk = ToolRisk.READ_ONLY
    kind: str = "tool"
    enabled: bool = True

    def __post_init__(self) -> None:
        if not _NAME_RE.match(self.name):
            raise ValueError(
                f"tool name {self.name!r} must match {_NAME_RE.pattern!r}"
            )
        if not isinstance(self.description, str) or not self.description.strip():
            raise ValueError(f"tool {self.name!r} needs a description")
        if not isinstance(self.input_schema, Mapping):
            raise ValueError(f"tool {self.name!r} input_schema must be a mapping")
        if self.input_schema.get("type") != "object":
            raise ValueError(f"tool {self.name!r} input_schema must be an object schema")
        if self.input_schema.get("additionalProperties") is not False:
            raise ValueError(
                f"tool {self.name!r} input_schema must set additionalProperties: false"
            )
        if self.kind not in ("tool", "skill"):
            raise ValueError(f"tool {self.name!r} kind must be 'tool' or 'skill'")

    def openai_schema(self) -> dict[str, Any]:
        return {
            "type": "function",
            "function": {
                "name": self.name,
                "description": self.description,
                "parameters": self.input_schema,
            },
        }


@dataclass(frozen=True)
class ToolContext:
    """Handed to every handler; facts about the current run, not the robot."""

    workspace: Path
    metadata: Mapping[str, Any] = field(default_factory=dict)


@dataclass
class ToolResult:
    tool: str
    ok: bool
    data: Any = None
    error: str | None = None
    duration_ms: int = 0

    def to_dict(self) -> dict[str, Any]:
        result: dict[str, Any] = {"tool": self.tool, "ok": self.ok}
        if self.ok:
            result["data"] = self.data
        else:
            result["error"] = self.error
        result["duration_ms"] = self.duration_ms
        return result


ToolHandler = Callable[[dict[str, Any], ToolContext], Any]


@dataclass(frozen=True)
class Tool:
    spec: ToolSpec
    handler: ToolHandler


def object_schema(
    properties: Mapping[str, Mapping[str, Any]] | None = None,
    required: tuple[str, ...] = (),
) -> dict[str, Any]:
    """Build a closed object schema for a tool."""
    schema: dict[str, Any] = {
        "type": "object",
        "properties": dict(properties or {}),
        "additionalProperties": False,
    }
    if required:
        schema["required"] = list(required)
    return schema


def validate_arguments(spec: ToolSpec, arguments: Any) -> None:
    if not isinstance(arguments, dict):
        raise ToolArgumentError("arguments must be a JSON object")
    if Draft202012Validator is None:  # pragma: no cover
        if spec.input_schema.get("required"):
            missing = [key for key in spec.input_schema["required"] if key not in arguments]
            if missing:
                raise ToolArgumentError(f"missing required arguments: {missing}")
        return

    validator = Draft202012Validator(spec.input_schema)
    errors = sorted(validator.iter_errors(arguments), key=lambda error: list(error.path))
    if errors:
        error = errors[0]
        location = ".".join(str(part) for part in error.path) or "<root>"
        raise ToolArgumentError(f"{location}: {error.message}")


class ToolRegistry:
    """Name -> Tool map; the stable capability surface for a runtime."""

    def __init__(self) -> None:
        self._tools: dict[str, Tool] = {}

    def register(self, tool: Tool) -> None:
        name = tool.spec.name
        if name in self._tools:
            raise ValueError(f"tool {name!r} is already registered")
        self._tools[name] = tool

    def get(self, name: str) -> Tool | None:
        return self._tools.get(name)

    def names(self, *, enabled_only: bool = True) -> list[str]:
        return sorted(
            name
            for name, tool in self._tools.items()
            if not enabled_only or tool.spec.enabled
        )

    def specs(self, *, enabled_only: bool = True) -> list[ToolSpec]:
        return [
            self._tools[name].spec
            for name in self.names(enabled_only=enabled_only)
        ]

    def openai_tools(self) -> list[dict[str, Any]]:
        return [spec.openai_schema() for spec in self.specs()]

    def invoke(
        self, name: str, arguments: Mapping[str, Any] | None, context: ToolContext
    ) -> ToolResult:
        start = time.perf_counter()
        tool = self.get(name)
        if tool is None:
            return ToolResult(
                tool=name,
                ok=False,
                error=f"unknown tool {name!r}",
                duration_ms=self._elapsed_ms(start),
            )
        if not tool.spec.enabled:
            return ToolResult(
                tool=name,
                ok=False,
                error=f"tool {name!r} is disabled",
                duration_ms=self._elapsed_ms(start),
            )
        try:
            validate_arguments(tool.spec, arguments or {})
            value = tool.handler(dict(arguments or {}), context)
        except ToolArgumentError as exc:
            return ToolResult(
                tool=name,
                ok=False,
                error=f"invalid arguments: {exc}",
                duration_ms=self._elapsed_ms(start),
            )
        except Exception as exc:  # noqa: BLE001 -- tool failures are observations
            return ToolResult(
                tool=name,
                ok=False,
                error=f"{type(exc).__name__}: {exc}",
                duration_ms=self._elapsed_ms(start),
            )
        return ToolResult(
            tool=name,
            ok=True,
            data=value,
            duration_ms=self._elapsed_ms(start),
        )

    @staticmethod
    def _elapsed_ms(start: float) -> int:
        return int(round((time.perf_counter() - start) * 1000))
