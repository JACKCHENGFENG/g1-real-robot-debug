"""Argument-, artifact- and expiry-bound motion approvals.

The agent's old motion gate only checked a tool name.  That is too coarse for
a real plan: a human who approved "run the prepared grasp plan" did not
approve every possible argument to the same tool later.  This token records
the exact tool, a hash of the arguments, the plan artifact id and an expiry;
replaying it or changing any of those values fails verification.

Tokens are created by the human/operator side.  The agent only verifies them;
it cannot mint one from model output.
"""

from __future__ import annotations

import secrets
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from typing import Any, Mapping, Optional

from .artifacts import content_sha256


class ApprovalError(ValueError):
    """An approval token is malformed, expired, or does not match the call."""


def utc(value: datetime) -> datetime:
    if value.tzinfo is None:
        return value.replace(tzinfo=timezone.utc)
    return value.astimezone(timezone.utc)


def parse_time(value: Any) -> datetime:
    if isinstance(value, datetime):
        return utc(value)
    if not isinstance(value, str) or not value.strip():
        raise ApprovalError("timestamp must be an ISO string")
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    try:
        return utc(datetime.fromisoformat(text))
    except ValueError as exc:
        raise ApprovalError(f"invalid timestamp {value!r}") from exc


@dataclass(frozen=True)
class ApprovalToken:
    tool: str
    artifact_id: str
    arguments_sha256: str
    expires_at: datetime
    issued_at: Optional[datetime] = None
    nonce: Optional[str] = None
    single_use: bool = True

    def __post_init__(self) -> None:
        if not isinstance(self.tool, str) or not self.tool:
            raise ApprovalError("approval tool must be a non-empty string")
        if not isinstance(self.artifact_id, str) or not self.artifact_id:
            raise ApprovalError("approval artifact_id must be a non-empty string")
        if not isinstance(self.arguments_sha256, str) or not self.arguments_sha256:
            raise ApprovalError("approval arguments_sha256 must not be empty")
        object.__setattr__(self, "expires_at", utc(self.expires_at))
        if self.issued_at is not None:
            object.__setattr__(self, "issued_at", utc(self.issued_at))
            if self.expires_at <= self.issued_at:
                raise ApprovalError("approval expires_at must be after issued_at")
        if self.nonce is not None and (
            not isinstance(self.nonce, str) or not self.nonce
        ):
            raise ApprovalError("approval nonce must be a non-empty string")

    @classmethod
    def issue(
        cls,
        *,
        tool: str,
        arguments: Mapping[str, Any],
        artifact_id: str,
        ttl_s: float,
        now: Optional[datetime] = None,
        nonce: Optional[str] = None,
    ) -> "ApprovalToken":
        if not isinstance(tool, str) or not tool.strip():
            raise ApprovalError("approval tool must be a non-empty string")
        if not isinstance(artifact_id, str) or not artifact_id.strip():
            raise ApprovalError("approval artifact_id must be a non-empty string")
        if not isinstance(arguments, Mapping):
            raise ApprovalError("approval arguments must be a mapping")
        if not isinstance(ttl_s, (int, float)) or not 0.0 < float(ttl_s) < 1e9:
            raise ApprovalError("approval ttl_s must be positive and finite")
        moment = utc(now or datetime.now(timezone.utc))
        try:
            digest = content_sha256(dict(arguments))
        except Exception as exc:
            raise ApprovalError(f"arguments are not hashable: {exc}") from exc
        return cls(
            tool=str(tool),
            artifact_id=str(artifact_id),
            arguments_sha256=digest,
            expires_at=moment + timedelta(seconds=float(ttl_s)),
            issued_at=moment,
            nonce=nonce or secrets.token_hex(8),
        )

    def verify(
        self,
        *,
        tool: str,
        arguments: Mapping[str, Any],
        artifact_id: str,
        now: Optional[datetime] = None,
    ) -> None:
        if self.tool != tool:
            raise ApprovalError(
                f"approval is for tool {self.tool!r}, not {tool!r}"
            )
        if self.artifact_id != artifact_id:
            raise ApprovalError(
                f"approval is bound to artifact {self.artifact_id!r}, "
                f"not {artifact_id!r}"
            )
        if not isinstance(arguments, Mapping):
            raise ApprovalError("approval arguments must be a mapping")
        try:
            digest = content_sha256(dict(arguments))
        except Exception as exc:
            raise ApprovalError(f"arguments are not hashable: {exc}") from exc
        if digest != self.arguments_sha256:
            raise ApprovalError("approval arguments do not match this call")
        moment = utc(now or datetime.now(timezone.utc))
        if moment >= self.expires_at:
            raise ApprovalError(
                f"approval expired at {self.expires_at.isoformat()}"
            )

    def to_dict(self) -> dict[str, Any]:
        result: dict[str, Any] = {
            "tool": self.tool,
            "artifact_id": self.artifact_id,
            "arguments_sha256": self.arguments_sha256,
            "expires_at": self.expires_at.isoformat(),
            "single_use": bool(self.single_use),
        }
        if self.issued_at is not None:
            result["issued_at"] = self.issued_at.isoformat()
        if self.nonce is not None:
            result["nonce"] = self.nonce
        return result

    @classmethod
    def from_dict(cls, value: Mapping[str, Any]) -> "ApprovalToken":
        if not isinstance(value, Mapping):
            raise ApprovalError("approval token must be a mapping")
        single_use = value.get("single_use", True)
        if not isinstance(single_use, bool):
            raise ApprovalError("approval single_use must be a boolean")
        return cls(
            tool=value.get("tool"),
            artifact_id=value.get("artifact_id"),
            arguments_sha256=value.get("arguments_sha256"),
            expires_at=parse_time(value.get("expires_at")),
            issued_at=(
                parse_time(value["issued_at"]) if value.get("issued_at") else None
            ),
            nonce=value.get("nonce"),
            single_use=single_use,
        )
