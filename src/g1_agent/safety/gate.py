"""A deterministic gate between the model and every tool call.

Read-only tools pass. Anything that can move the robot needs all of:

1. ``mode: motion`` in the configuration;
2. the tool name in ``motion_allowlist``;
3. the tool name in ``approved_tools``, which is the programmatic record of
   explicit human confirmation for this run.

The package currently registers no motion tool, so even a misconfigured
``mode: motion`` cannot move this robot. The gate is here so future skills
cannot forget the policy.
"""

from __future__ import annotations

from dataclasses import dataclass

from ..tools.base import ToolRisk, ToolSpec


@dataclass(frozen=True)
class SafetyPolicy:
    mode: str = "read_only"
    motion_allowlist: tuple[str, ...] = ()
    approved_tools: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.mode not in ("read_only", "motion"):
            raise ValueError("mode must be 'read_only' or 'motion'")
        if not set(self.approved_tools) <= set(self.motion_allowlist):
            raise ValueError(
                "approved_tools must be a subset of motion_allowlist"
            )


@dataclass(frozen=True)
class SafetyDecision:
    allowed: bool
    reason: str
    risk: ToolRisk


class SafetyGate:
    def __init__(self, policy: SafetyPolicy) -> None:
        self.policy = policy

    def check(self, spec: ToolSpec) -> SafetyDecision:
        if not spec.enabled:
            return SafetyDecision(False, f"tool {spec.name!r} is disabled", spec.risk)
        if spec.risk is ToolRisk.READ_ONLY:
            return SafetyDecision(True, "read-only capability", spec.risk)
        if self.policy.mode != "motion":
            return SafetyDecision(
                False,
                f"motion is disabled (agent mode is {self.policy.mode!r})",
                spec.risk,
            )
        if spec.name not in self.policy.motion_allowlist:
            return SafetyDecision(
                False,
                f"tool {spec.name!r} is not in the motion allowlist",
                spec.risk,
            )
        if spec.name not in self.policy.approved_tools:
            return SafetyDecision(
                False,
                f"tool {spec.name!r} requires explicit human approval for this run",
                spec.risk,
            )
        return SafetyDecision(True, "motion allowed by policy and approval", spec.risk)
