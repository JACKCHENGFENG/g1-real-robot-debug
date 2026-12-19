"""Explicit ownership-state transitions for the /arm_sdk command session.

The trajectory node already had the right states, but every assignment was an
open-coded string change, so an illegal jump (for example ``idle`` straight to
``running`` without a weight ramp) would only be noticed if someone read the
code.  The legal edges are now data, checked at every transition, and shared
with offline tests.

This models the arm-sdk command owner and, in :class:`MotionSession`, the
higher-level runner.  The runner records every arm and hand action, so a hand
command cannot be issued without a verified engaged stack and a failed action
stops the sequence instead of silently continuing to the next step.
"""

from __future__ import annotations

import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Dict, FrozenSet, List, Optional


class CommandState:
    IDLE = "idle"
    ENGAGING = "engaging"
    RUNNING = "running"
    HOLDING = "holding"
    RELEASING = "releasing"


class SessionTransitionError(ValueError):
    """An ownership transition that would break the /arm_sdk contract."""


#: Self-transitions are accepted by :func:`ensure_transition`; the table lists
#: actual state changes.  In particular:
#: * RUNNING/HOLDING may resume directly, but they can never jump back to
#:   ENGAGING while the weight is still 1;
#: * HOLDING/RELEASING can be asked to hold again during a release, which
#:   preserves the existing fail-safe behaviour (take authority, never drop a
#:   non-resting arm);
#: * IDLE is reached only after the release ramp reaches weight 0.
ALLOWED_TRANSITIONS: Dict[str, FrozenSet[str]] = {
    CommandState.IDLE: frozenset({CommandState.ENGAGING}),
    CommandState.ENGAGING: frozenset({
        CommandState.RUNNING, CommandState.HOLDING, CommandState.RELEASING,
    }),
    CommandState.RUNNING: frozenset({
        CommandState.HOLDING, CommandState.RELEASING,
    }),
    CommandState.HOLDING: frozenset({
        CommandState.RUNNING, CommandState.RELEASING,
    }),
    CommandState.RELEASING: frozenset({
        CommandState.IDLE, CommandState.ENGAGING, CommandState.HOLDING,
    }),
}

ALL_STATES = frozenset(ALLOWED_TRANSITIONS)


def ensure_transition(current: str, target: str) -> None:
    """Raise :class:`SessionTransitionError` unless the edge is legal."""
    if current not in ALL_STATES:
        raise SessionTransitionError(f"unknown current session state {current!r}")
    if target not in ALL_STATES:
        raise SessionTransitionError(f"unknown target session state {target!r}")
    if current == target:
        return
    if target not in ALLOWED_TRANSITIONS[current]:
        raise SessionTransitionError(
            f"illegal session transition {current!r} -> {target!r}; "
            f"allowed: {sorted(ALLOWED_TRANSITIONS[current])}"
        )


class RunPhase:
    """Higher-level runner lifecycle around the arm-sdk command owner.

    ``CommandState`` lives inside the trajectory node.  This model covers the
    process that starts the stack, verifies ownership, runs a task and then
    decides whether it may stop the stack again (the I-22/I-23 handover
    lessons).
    """

    READY = "ready"
    STARTING = "starting"
    ATTACHING = "attaching"
    ENGAGED = "engaged"
    EXECUTING = "executing"
    HOLDING = "holding"
    SUCCEEDED = "succeeded"
    STOPPING = "stopping"
    DONE = "done"


class ActionKind:
    """The two command families the online runner may emit."""

    ARM = "arm"
    HAND = "hand"


ACTION_KINDS = frozenset({ActionKind.ARM, ActionKind.HAND})


class ActionState:
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"


@dataclass
class ActionRecord:
    """One arm segment or hand open/close command in the session ledger."""

    sequence: int
    kind: str
    label: str
    state: str = ActionState.RUNNING
    detail: Optional[str] = None
    started_at: float = field(default_factory=time.monotonic)
    finished_at: Optional[float] = None

    def snapshot(self) -> dict:
        return {
            "sequence": self.sequence,
            "kind": self.kind,
            "label": self.label,
            "state": self.state,
            "detail": self.detail,
            "started_at": self.started_at,
            "finished_at": self.finished_at,
        }


class MotionSession:
    """Explicit runner session for stack ownership and cleanup policy.

    The session never releases a non-resting arm by itself.  On failure it
    records ``HOLDING`` and leaves the stack running; the caller decides, from
    :meth:`stop_decision`, whether the operator explicitly requested a stop.

    A session may either start the stack itself (``start_requested``) or attach
    to an already verified, already engaged stack (``attach_requested`` and
    ``attach_verified``).  The latter is used inside the online runner, where
    ``grasp_session`` owns the stack lifetime.  An attached session never
    decides to stop the stack.
    """

    def __init__(self) -> None:
        self.phase = RunPhase.READY
        self.stack_started = False
        self.stack_running = False
        self.attached = False
        self.success = False
        self.failed_reason: str | None = None
        self._actions: List[ActionRecord] = []
        self._active_action: Optional[ActionRecord] = None

    def _set_phase(self, target: str) -> None:
        if self.phase == target:
            return
        allowed = {
            RunPhase.READY: {RunPhase.STARTING, RunPhase.ATTACHING},
            RunPhase.STARTING: {
                RunPhase.ENGAGED, RunPhase.HOLDING, RunPhase.STOPPING,
            },
            RunPhase.ATTACHING: {
                RunPhase.ENGAGED, RunPhase.HOLDING, RunPhase.STOPPING,
            },
            RunPhase.ENGAGED: {
                RunPhase.EXECUTING, RunPhase.HOLDING, RunPhase.STOPPING,
            },
            RunPhase.EXECUTING: {
                RunPhase.SUCCEEDED, RunPhase.HOLDING, RunPhase.STOPPING,
            },
            RunPhase.HOLDING: {RunPhase.STOPPING, RunPhase.EXECUTING},
            RunPhase.SUCCEEDED: {RunPhase.STOPPING},
            RunPhase.STOPPING: {RunPhase.DONE},
            RunPhase.DONE: set(),
        }
        if target not in allowed.get(self.phase, set()):
            raise SessionTransitionError(
                f"illegal runner transition {self.phase!r} -> {target!r}"
            )
        self.phase = target

    def start_requested(self) -> None:
        self._set_phase(RunPhase.STARTING)
        self.stack_started = True

    def attach_requested(self) -> None:
        """Begin attaching to a stack started by another runner."""
        self._set_phase(RunPhase.ATTACHING)
        self.attached = True

    def attach_verified(self) -> None:
        """Record that the already-running stack has been verified."""
        self._set_phase(RunPhase.ENGAGED)
        self.stack_running = True

    def start_verified(self) -> None:
        self._set_phase(RunPhase.ENGAGED)
        self.stack_running = True

    def begin_execution(self) -> None:
        self._set_phase(RunPhase.EXECUTING)

    def succeed(self) -> None:
        if self._active_action is not None:
            raise SessionTransitionError(
                "cannot finish the session while an action is still active"
            )
        self._set_phase(RunPhase.SUCCEEDED)
        self.success = True

    def fail(self, reason: str | None = None) -> None:
        if self._active_action is not None:
            self._active_action.state = ActionState.FAILED
            self._active_action.detail = reason
            self._active_action.finished_at = time.monotonic()
            self._active_action = None
        if self.phase in (
            RunPhase.STARTING, RunPhase.ATTACHING, RunPhase.ENGAGED,
            RunPhase.EXECUTING,
        ):
            self._set_phase(RunPhase.HOLDING)
        self.failed_reason = reason

    def stop_decision(self, *, stop_on_failure: bool) -> tuple[bool, str]:
        """Decide whether cleanup may stop the stack.

        A successful run is stopped.  A failure after ownership was verified
        keeps the stack engaged unless the operator explicitly opted in:
        stopping hands a non-resting arm back to the built-in controller.
        """
        if self.attached:
            return False, "attached session does not own the arm stack"
        if not self.stack_started:
            return False, "stack start was never requested"
        if self.success:
            return True, "run succeeded"
        if not self.stack_running:
            return True, "stack was not verified running"
        if stop_on_failure:
            return True, "operator requested --stop-stack-on-failure"
        return (
            False,
            "execution failed; the engaged stack is preserved at the current pose",
        )

    def request_stop(self) -> None:
        self._set_phase(RunPhase.STOPPING)

    def stop_complete(self) -> None:
        self._set_phase(RunPhase.DONE)
        self.stack_running = False

    def begin_action(
        self, kind: str, label: str, detail: str | None = None
    ) -> ActionRecord:
        """Record an arm segment or hand command about to be sent."""
        if kind not in ACTION_KINDS:
            raise SessionTransitionError(f"unknown action kind {kind!r}")
        if self.phase != RunPhase.EXECUTING:
            raise SessionTransitionError(
                f"cannot begin {kind} action {label!r} in phase {self.phase!r}"
            )
        if not self.stack_running:
            raise SessionTransitionError(
                f"cannot begin {kind} action {label!r}: "
                "the stack is not verified running"
            )
        if self._active_action is not None:
            active = self._active_action
            raise SessionTransitionError(
                f"cannot begin {kind} action {label!r}: "
                f"{active.kind} action {active.label!r} is still active"
            )
        if not str(label).strip():
            raise ValueError("action label must not be empty")
        record = ActionRecord(
            sequence=len(self._actions) + 1,
            kind=kind,
            label=str(label),
            detail=detail,
        )
        self._actions.append(record)
        self._active_action = record
        return record

    def complete_action(self, detail: str | None = None) -> ActionRecord:
        """Mark the active action successful."""
        record = self._require_active_action()
        record.state = ActionState.SUCCEEDED
        if detail is not None:
            record.detail = detail
        record.finished_at = time.monotonic()
        self._active_action = None
        return record

    def fail_action(self, error: str) -> ActionRecord:
        """Mark the active action failed and stop the whole sequence."""
        record = self._require_active_action()
        record.state = ActionState.FAILED
        record.detail = str(error)
        record.finished_at = time.monotonic()
        self._active_action = None
        self.fail(
            f"{record.kind} action {record.label!r} failed: {record.detail}"
        )
        return record

    def _require_active_action(self) -> ActionRecord:
        if self._active_action is None:
            raise SessionTransitionError("no action is active")
        return self._active_action

    @contextmanager
    def action(self, kind: str, label: str, detail: str | None = None):
        """Run one arm/hand operation through the session state machine.

        Any exception marks the action failed, moves the session to HOLDING and
        is re-raised.  That prevents the runner from issuing the next command
        after a failed arm segment or hand open/close.
        """
        self.begin_action(kind, label, detail)
        try:
            yield self._active_action
        except BaseException as exc:
            if self._active_action is not None:
                self.fail_action(f"{type(exc).__name__}: {exc}")
            raise
        else:
            self.complete_action()

    def action_summary(self) -> List[dict]:
        return [record.snapshot() for record in self._actions]

    def snapshot(self) -> dict:
        return {
            "phase": self.phase,
            "stack_started": self.stack_started,
            "stack_running": self.stack_running,
            "attached": self.attached,
            "success": self.success,
            "failed_reason": self.failed_reason,
            "active_action": (
                self._active_action.snapshot()
                if self._active_action is not None else None
            ),
            "actions": self.action_summary(),
        }
