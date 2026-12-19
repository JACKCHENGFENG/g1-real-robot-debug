"""The /arm_sdk ownership state machine refuses illegal jumps."""

from __future__ import annotations

import pytest

from g1_core.session import (
    ActionKind,
    ActionState,
    ALL_STATES,
    CommandState,
    MotionSession,
    RunPhase,
    SessionTransitionError,
    ensure_transition,
)


def test_legal_transitions_cover_the_existing_trajectory_lifecycle():
    ensure_transition(CommandState.IDLE, CommandState.ENGAGING)
    ensure_transition(CommandState.ENGAGING, CommandState.RUNNING)
    ensure_transition(CommandState.RUNNING, CommandState.HOLDING)
    ensure_transition(CommandState.HOLDING, CommandState.RUNNING)
    ensure_transition(CommandState.HOLDING, CommandState.RELEASING)
    ensure_transition(CommandState.RELEASING, CommandState.IDLE)
    # Same-state calls are harmless; release/hold during release are explicit.
    ensure_transition(CommandState.RUNNING, CommandState.RUNNING)
    ensure_transition(CommandState.RELEASING, CommandState.HOLDING)


def test_illegal_jumps_are_rejected():
    with pytest.raises(SessionTransitionError, match="idle.*running"):
        ensure_transition(CommandState.IDLE, CommandState.RUNNING)
    with pytest.raises(SessionTransitionError, match="running.*engaging"):
        ensure_transition(CommandState.RUNNING, CommandState.ENGAGING)
    with pytest.raises(SessionTransitionError, match="engaging.*idle"):
        ensure_transition(CommandState.ENGAGING, CommandState.IDLE)
    with pytest.raises(SessionTransitionError, match="unknown"):
        ensure_transition("bogus", CommandState.IDLE)
    with pytest.raises(SessionTransitionError, match="unknown"):
        ensure_transition(CommandState.IDLE, "bogus")


def test_trajectory_module_reuses_the_shared_state_constants():
    from g1_moveit import trajectory as tj

    assert tj.CommandState is CommandState
    assert ALL_STATES == {
        CommandState.IDLE, CommandState.ENGAGING, CommandState.RUNNING,
        CommandState.HOLDING, CommandState.RELEASING,
    }


def test_runner_session_success_lifecycle():
    session = MotionSession()
    assert session.stop_decision(stop_on_failure=False)[0] is False
    session.start_requested()
    session.start_verified()
    session.begin_execution()
    session.succeed()
    assert session.phase == RunPhase.SUCCEEDED
    assert session.success is True
    stop, reason = session.stop_decision(stop_on_failure=False)
    assert stop is True
    assert "succeeded" in reason
    session.request_stop()
    session.stop_complete()
    assert session.phase == RunPhase.DONE
    assert session.stack_running is False


def test_runner_session_failure_preserves_the_engaged_stack_by_default():
    session = MotionSession()
    session.start_requested()
    session.start_verified()
    session.begin_execution()
    session.fail("live grasp failed")
    assert session.phase == RunPhase.HOLDING
    assert session.failed_reason == "live grasp failed"
    stop, _reason = session.stop_decision(stop_on_failure=False)
    assert stop is False
    assert session.stop_decision(stop_on_failure=True)[0] is True
    session.request_stop()
    session.stop_complete()
    assert session.phase == RunPhase.DONE


def test_runner_session_cleans_up_a_start_failure_but_not_an_unstarted_run():
    unstarted = MotionSession()
    unstarted.fail("never began")
    assert unstarted.stop_decision(stop_on_failure=False)[0] is False

    started = MotionSession()
    started.start_requested()
    started.fail("ownership was not verified")
    assert started.phase == RunPhase.HOLDING
    stop, reason = started.stop_decision(stop_on_failure=False)
    assert stop is True
    assert "not verified" in reason


def test_runner_session_rejects_out_of_order_transitions():
    with pytest.raises(SessionTransitionError, match="ready.*engaged"):
        MotionSession().start_verified()
    session = MotionSession()
    session.start_requested()
    session.start_verified()
    with pytest.raises(SessionTransitionError, match="engaged.*succeeded"):
        session.succeed()
    with pytest.raises(SessionTransitionError):
        session.stop_complete()


def test_attached_session_tracks_arm_and_hand_actions_without_owning_the_stack():
    session = MotionSession()
    session.attach_requested()
    assert session.attached is True
    assert session.phase == RunPhase.ATTACHING
    session.attach_verified()
    session.begin_execution()

    # The outer runner owns the stack; an attached action session must never
    # decide to stop it, even when the operator opted into stop-on-failure.
    stop, reason = session.stop_decision(stop_on_failure=True)
    assert stop is False
    assert "attached" in reason

    with session.action(ActionKind.ARM, "approach checkpoint 1/1"):
        pass
    with session.action(ActionKind.HAND, "right hand open"):
        pass
    with session.action(ActionKind.HAND, "right hand close"):
        pass

    actions = session.action_summary()
    assert [action["kind"] for action in actions] == [
        ActionKind.ARM, ActionKind.HAND, ActionKind.HAND,
    ]
    assert all(action["state"] == ActionState.SUCCEEDED for action in actions)
    assert [action["sequence"] for action in actions] == [1, 2, 3]
    snapshot = session.snapshot()
    assert snapshot["attached"] is True
    assert snapshot["active_action"] is None
    assert snapshot["phase"] == RunPhase.EXECUTING


def test_failed_action_stops_the_session_and_forbids_the_next_command():
    session = MotionSession()
    session.start_requested()
    session.start_verified()
    session.begin_execution()

    with pytest.raises(RuntimeError, match="hand service died"):
        with session.action(ActionKind.HAND, "right hand close"):
            raise RuntimeError("hand service died")

    assert session.phase == RunPhase.HOLDING
    assert "hand service died" in (session.failed_reason or "")
    action = session.action_summary()[-1]
    assert action["state"] == ActionState.FAILED
    assert "hand service died" in (action["detail"] or "")
    with pytest.raises(SessionTransitionError, match="cannot begin"):
        session.begin_action(ActionKind.ARM, "descent")


def test_actions_require_verified_execution_and_do_not_overlap():
    session = MotionSession()
    session.start_requested()
    session.start_verified()
    with pytest.raises(SessionTransitionError, match="phase 'engaged'"):
        session.begin_action(ActionKind.ARM, "approach checkpoint 1/1")

    session.begin_execution()
    first = session.begin_action(ActionKind.ARM, "approach checkpoint 1/1")
    assert first.state == ActionState.RUNNING
    with pytest.raises(SessionTransitionError, match="still active"):
        session.begin_action(ActionKind.HAND, "right hand open")
    session.complete_action()
    assert session.snapshot()["active_action"] is None

    with pytest.raises(SessionTransitionError, match="unknown action kind"):
        session.begin_action("gripper", "bogus")
    with pytest.raises(ValueError, match="must not be empty"):
        session.begin_action(ActionKind.ARM, "  ")


def test_attach_failure_can_move_to_holding_without_owning_a_stack():
    session = MotionSession()
    session.attach_requested()
    session.fail("arm sdk owner mismatch")
    assert session.phase == RunPhase.HOLDING
    assert session.stop_decision(stop_on_failure=False)[0] is False
