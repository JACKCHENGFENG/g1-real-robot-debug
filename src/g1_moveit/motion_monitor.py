"""One monitoring loop for both staged and live arm actions.

After an action goal is accepted, both runners need exactly the same safety
behaviour: feed measured state and feedback into :class:`MotionGuard`, treat
malformed feedback as an immediate fault (docs/incidents.md I-15), surface a
live-scene watcher fault, run optional extra checks (the live table-clearance
guard), and stop polling on the first fault or when the result arrives.

The loop is plain Python: the caller supplies the ROS spin function and
readers, so it can be tested with fakes and cannot drift between runners.
Cancellation and error reporting stay in the caller, where the difference
between SystemExit and LiveGraspError is intentional.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Mapping, Optional, Sequence, Tuple


@dataclass(frozen=True)
class MonitorOutcome:
    """Result of :func:`monitor_action` before the caller cancels or reads."""

    fault: object = None
    timed_out: bool = False

    @property
    def ok(self) -> bool:
        return self.fault is None and not self.timed_out


def monitor_action(
    *,
    spin_once: Callable[[], None],
    result_future,
    guard,
    arm_names: Sequence[str],
    read_arm_state: Callable[
        [], Tuple[Mapping[str, float], Mapping[str, float],
                  Mapping[str, float], Optional[float]]
    ],
    read_feedback: Callable[[], Optional[Tuple[Mapping[str, float], float]]],
    deadline: float,
    watcher=None,
    extra_fault: Optional[Callable[[], Optional[Tuple[str, str]]]] = None,
    clock: Callable[[], float] = time.monotonic,
    done: Optional[Callable[[], bool]] = None,
) -> MonitorOutcome:
    """Poll until the action result arrives, the deadline passes, or a fault.

    ``read_feedback`` may raise if the message shape is unusable; that becomes
    a ``feedback`` guard fault rather than escaping the monitoring loop.  An
    ``extra_fault`` callback returns ``(kind, message)`` or ``None``; an
    exception from it becomes an ``extra_check`` fault.  The caller is
    responsible for cancelling the active goal and waiting for the server.
    """
    is_done = done if done is not None else result_future.done
    while not is_done() and clock() < deadline:
        spin_once()
        now = clock()
        q, dq, tau_est, state_now = read_arm_state()
        if state_now is not None:
            guard.observe_state(
                q={name: q.get(name, 0.0) for name in arm_names},
                dq={name: dq.get(name, 0.0) for name in arm_names},
                tau_est={name: tau_est.get(name, 0.0) for name in arm_names},
                now=state_now,
            )
        try:
            feedback = read_feedback()
        except Exception as exc:  # fail safe, never crash while moving
            guard.fail("feedback", f"{type(exc).__name__}: {exc}")
        else:
            if feedback is not None:
                errors, feedback_at = feedback
                guard.observe_feedback(errors, feedback_at)
        if watcher is not None:
            watcher_fault = getattr(watcher, "fault", None)
            if watcher_fault is not None and guard.fault is None:
                guard.fail("live_scene", watcher_fault.message)
        if extra_fault is not None and guard.fault is None:
            try:
                extra = extra_fault()
            except Exception as exc:
                guard.fail(
                    "extra_check",
                    f"{type(exc).__name__}: {exc}",
                )
            else:
                if extra is not None:
                    kind, message = extra
                    guard.fail(kind, message)
        fault = guard.fault or guard.poll(now)
        if fault is not None:
            return MonitorOutcome(fault=fault, timed_out=False)
    return MonitorOutcome(fault=None, timed_out=not is_done())
