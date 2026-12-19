"""The shared action-monitoring loop fails safe on every fault path."""

from __future__ import annotations

from types import SimpleNamespace

from g1_moveit.motion_monitor import monitor_action


class FakeGuard:
    def __init__(self):
        self.fault = None
        self.state_updates = []
        self.feedback_updates = []
        self.polled = 0

    def observe_state(self, **kwargs):
        self.state_updates.append(kwargs)

    def observe_feedback(self, errors, now):
        self.feedback_updates.append((dict(errors), now))

    def fail(self, kind, message):
        if self.fault is None:
            self.fault = SimpleNamespace(kind=kind, message=message)

    def poll(self, now):
        self.polled += 1
        return self.fault


class Future:
    def __init__(self):
        self.finished = False

    def done(self):
        return self.finished


def _run(future, *, guard=None, spin=None, read_state=None, read_feedback=None,
         clock=None, deadline=10.0, watcher=None, extra_fault=None):
    guard = guard or FakeGuard()
    outcome = monitor_action(
        spin_once=spin or (lambda: setattr(future, "finished", True)),
        result_future=future,
        guard=guard,
        arm_names=["right_elbow_joint"],
        read_arm_state=read_state or (
            lambda: (
                {"right_elbow_joint": 0.5},
                {"right_elbow_joint": 0.0},
                {"right_elbow_joint": 0.0},
                1.0,
            )
        ),
        read_feedback=read_feedback or (lambda: None),
        deadline=deadline,
        watcher=watcher,
        extra_fault=extra_fault,
        clock=clock or (lambda: 0.0),
    )
    return outcome, guard


def test_monitor_feeds_state_and_feedback_and_finishes_on_result():
    future = Future()
    guard = FakeGuard()
    outcome, guard = _run(
        future,
        guard=guard,
        read_feedback=lambda: ({"right_elbow_joint": 0.01}, 2.0),
    )
    assert outcome.ok
    assert guard.state_updates[0]["q"]["right_elbow_joint"] == 0.5
    assert guard.feedback_updates == [({"right_elbow_joint": 0.01}, 2.0)]


def test_malformed_feedback_becomes_a_feedback_fault_not_a_crash():
    future = Future()

    def bad_feedback():
        raise ValueError("bad feedback shape")

    outcome, guard = _run(future, read_feedback=bad_feedback)
    assert not outcome.ok
    assert outcome.fault.kind == "feedback"
    assert "ValueError: bad feedback shape" in outcome.fault.message


def test_watcher_and_extra_check_faults_stop_the_loop():
    future = Future()
    watcher = SimpleNamespace(fault=SimpleNamespace(message="table moved"))
    outcome, guard = _run(future, watcher=watcher)
    assert outcome.fault.kind == "live_scene"
    assert outcome.fault.message == "table moved"

    outcome, guard = _run(
        Future(),
        extra_fault=lambda: ("table_clearance", "arm 2 mm from table"),
    )
    assert outcome.fault.kind == "table_clearance"

    def broken_extra():
        raise RuntimeError("bad clearance model")

    outcome, guard = _run(Future(), extra_fault=broken_extra)
    assert outcome.fault.kind == "extra_check"
    assert "RuntimeError: bad clearance model" in outcome.fault.message


def test_timeout_returns_timed_out_instead_of_a_fault():
    future = Future()
    now = [0.0]

    def clock():
        return now[0]

    def spin():
        now[0] += 0.2

    outcome, guard = _run(
        future, spin=spin, clock=clock, deadline=0.3,
    )
    assert outcome.fault is None
    assert outcome.timed_out is True
    assert outcome.ok is False
    assert guard.polled >= 1
