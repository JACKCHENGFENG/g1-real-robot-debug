"""A deterministic gate between the model and every tool call.

Read-only tools pass. Anything that can move the robot needs all of:

1. ``mode: motion`` in the configuration;
2. the tool name in ``motion_allowlist``;
3. the tool name in ``approved_tools``, which is the programmatic record of
   explicit human confirmation for this run;
4. for runtime calls, an :class:`g1_core.approval.ApprovalToken` in
   ``context.metadata['approval']`` binding the exact tool, argument hash,
   plan artifact id and expiry to ``context.metadata['plan_artifact_id']``.

The package currently registers no motion tool, so even a misconfigured
``mode: motion`` cannot move this robot. The gate is here so future skills
cannot forget the policy.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from typing import Mapping

from g1_core.approval import ApprovalError, ApprovalToken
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
        self._used_approval_nonces: set[str] = set()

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

    def check_call(
        self,
        spec: ToolSpec,
        arguments: Mapping | None,
        context,
        *,
        now: datetime | None = None,
    ) -> SafetyDecision:
        """Policy check plus an argument/artifact-bound approval for motion.

        ``check`` remains the static capability-policy check used by existing
        callers; the runtime calls this method so a motion tool cannot run
        from a bare tool-name allowlist.  The approval must arrive in
        ``context.metadata["approval"]`` (a token or its dict) and
        ``context.metadata["plan_artifact_id"]`` must name the exact plan.
        """
        base = self.check(spec)
        if not base.allowed or spec.risk is ToolRisk.READ_ONLY:
            return base
        metadata = getattr(context, "metadata", None) or {}
        token_value = metadata.get("approval")
        if token_value is None:
            return SafetyDecision(
                False,
                "motion requires an argument- and artifact-bound approval token",
                spec.risk,
            )
        try:
            token = (
                token_value
                if isinstance(token_value, ApprovalToken)
                else ApprovalToken.from_dict(token_value)
            )
        except (ApprovalError, TypeError, ValueError) as exc:
            return SafetyDecision(
                False, f"invalid motion approval token: {exc}", spec.risk
            )
        artifact_id = metadata.get("plan_artifact_id") or metadata.get("artifact_id")
        if not isinstance(artifact_id, str) or not artifact_id:
            return SafetyDecision(
                False,
                "motion approval requires context.metadata['plan_artifact_id']",
                spec.risk,
            )
        try:
            token.verify(
                tool=spec.name,
                arguments=dict(arguments or {}),
                artifact_id=artifact_id,
                now=now,
            )
        except ApprovalError as exc:
            return SafetyDecision(False, f"motion approval rejected: {exc}", spec.risk)
        if token.single_use:
            if not token.nonce:
                return SafetyDecision(
                    False,
                    "single-use motion approval has no nonce",
                    spec.risk,
                )
            if token.nonce in self._used_approval_nonces:
                return SafetyDecision(
                    False,
                    "motion approval was already used",
                    spec.risk,
                )
            self._used_approval_nonces.add(token.nonce)
        suffix = f" (approval {token.nonce})" if token.nonce else ""
        return SafetyDecision(
            True, f"motion allowed by policy and approval{suffix}", spec.risk
        )
