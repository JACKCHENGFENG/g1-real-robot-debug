"""Pure tests for the scene gate and the live motion guard."""

from __future__ import annotations

import copy
import time
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

import pytest

from g1_moveit import staged_executor as se
from g1_moveit.runtime_guard import (
    GuardRejected,
    LiveSceneWatcher,
    MotionGuard,
    live_scene_hint,
    table_guard_candidates,
    validate_live_scene,
    validate_scene_for_plan,
)

BASE = datetime.fromisoformat("2026-12-16T14:11:00+09:00")
NOW = BASE + timedelta(seconds=30)


def _scene(measured_at=BASE):
    return {
        "measured_at": measured_at.isoformat(),
        "table": {
            "plane_normal": [0.0, 0.0, 1.0],
            "plane_offset": -0.05,
            "x_min": 0.27,
            "x_max": 0.74,
            "y_min": -0.35,
            "y_max": 0.35,
        },
        "bottle": {
            "axis_base_xy": [0.40, -0.01],
            "body_radius_m": 0.0332,
            "body_top_h_m": 0.115,
            "shoulder_top_h_m": 0.135,
            "cap_top_h_m": 0.181,
        },
    }


def _plan(scene, created_at=BASE + timedelta(seconds=10), margin=0.02,
          enabled=True):
    return {
        "created_at": created_at.isoformat(),
        "scene": {
            "measured_at": scene["measured_at"],
            "table": copy.deepcopy(scene["table"]),
            "bottle": copy.deepcopy(scene["bottle"]),
        },
        "table_guard": {"enabled": enabled, "top_margin_m": margin},
    }


def test_scene_gate_accepts_current_plan():
    scene = _scene()
    report = validate_scene_for_plan(_plan(scene), scene, now=NOW)
    assert report["scene_age_s"] == pytest.approx(30.0)
    assert report["table_margin_m"] == pytest.approx(0.02)


def test_scene_gate_rejects_old_measurement():
    scene = _scene()
    with pytest.raises(GuardRejected, match="is .* old"):
        validate_scene_for_plan(_plan(scene), scene,
                                now=BASE + timedelta(seconds=181))


def test_scene_gate_requires_replan_after_new_measurement():
    scene = _scene(BASE + timedelta(seconds=20))
    with pytest.raises(GuardRejected, match="created before"):
        validate_scene_for_plan(_plan(scene, created_at=BASE + timedelta(seconds=10)),
                                scene, now=NOW)
    with pytest.raises(GuardRejected, match="timestamp is not the current fixture"):
        plan = _plan(scene)
        plan["scene"]["measured_at"] = (BASE + timedelta(seconds=5)).isoformat()
        validate_scene_for_plan(plan, scene, now=NOW)


def test_scene_gate_detects_bottle_and_table_changes():
    scene = _scene()
    plan = _plan(scene)
    moved = copy.deepcopy(scene)
    moved["bottle"]["axis_base_xy"][0] += 0.01
    with pytest.raises(GuardRejected, match="bottle centre differs"):
        validate_scene_for_plan(plan, moved, now=NOW)

    shifted = copy.deepcopy(scene)
    shifted["table"]["plane_offset"] -= 0.01
    with pytest.raises(GuardRejected, match="plane_offset differs"):
        validate_scene_for_plan(plan, shifted, now=NOW)

    rotated = copy.deepcopy(scene)
    rotated["table"]["plane_normal"] = [0.02, 0.0, 0.9998]
    with pytest.raises(GuardRejected, match="normal differs"):
        validate_scene_for_plan(plan, rotated, now=NOW)


def test_scene_gate_requires_five_mm_table_guard_margin():
    scene = _scene()
    with pytest.raises(GuardRejected, match="below the required"):
        validate_scene_for_plan(_plan(scene, margin=0.004), scene, now=NOW)
    with pytest.raises(GuardRejected, match="no enabled long-table guard"):
        validate_scene_for_plan(_plan(scene, enabled=False), scene, now=NOW)


def test_table_guard_candidates_are_a_descending_safety_ladder():
    assert table_guard_candidates(0.020, 0.005, 0.010) == (
        0.020, 0.010, 0.005,
    )
    # A fallback above the plan's nominal guard is capped at the nominal.
    assert table_guard_candidates(0.020, 0.005, 0.030) == (0.020, 0.005)
    # If the plan guard is below the live hard floor, the live floor wins.
    assert table_guard_candidates(0.004, 0.005, 0.010) == (0.005,)


def test_table_guard_candidates_reject_non_positive_margins():
    with pytest.raises(ValueError):
        table_guard_candidates(0.020, 0.0, 0.010)


def test_motion_guard_tracking_error_must_persist():
    guard = MotionGuard(["right_elbow_joint"],
                        max_tracking_error_rad=0.20,
                        tracking_error_hold_s=0.30, started_at=0.0)
    guard.observe_feedback({"right_elbow_joint": 0.21}, 0.0)
    guard.observe_feedback({"right_elbow_joint": 0.21}, 0.29)
    assert guard.fault is None
    guard.observe_feedback({"right_elbow_joint": 0.21}, 0.31)
    assert guard.fault is not None
    assert guard.fault.kind == "tracking"


def test_motion_guard_tracking_error_resets_below_limit():
    guard = MotionGuard(["right_elbow_joint"],
                        max_tracking_error_rad=0.20,
                        tracking_error_hold_s=0.30, started_at=0.0)
    guard.observe_feedback({"right_elbow_joint": 0.21}, 0.0)
    guard.observe_feedback({"right_elbow_joint": 0.05}, 0.20)
    guard.observe_feedback({"right_elbow_joint": 0.21}, 0.30)
    guard.observe_feedback({"right_elbow_joint": 0.21}, 0.50)
    assert guard.fault is None


def test_motion_guard_torque_and_speed_limits():
    guard = MotionGuard(["right_elbow_joint", "right_wrist_pitch_joint"],
                        torque_limit_scale=0.60,
                        tracking_error_hold_s=0.30, started_at=0.0)
    # 25 Nm * 0.60 = 15 Nm; 5 Nm * 0.60 = 3 Nm.
    guard.observe_state({}, {}, {"right_elbow_joint": 15.1}, 1.0)
    guard.observe_state({}, {}, {"right_elbow_joint": 15.1}, 1.31)
    assert guard.fault is not None and guard.fault.kind == "torque"

    guard = MotionGuard(["right_elbow_joint"], max_measured_speed_rad_s=0.8,
                        tracking_error_hold_s=0.30, started_at=0.0)
    guard.observe_state({}, {"right_elbow_joint": 0.85}, {}, 1.0)
    guard.observe_state({}, {"right_elbow_joint": 0.85}, {}, 1.31)
    assert guard.fault is not None and guard.fault.kind == "speed"


def test_motion_guard_detects_mode_change():
    guard = MotionGuard(["right_elbow_joint"], started_at=0.0)
    guard.observe_lowstate(5, {}, {}, {}, 0.0)
    assert guard.fault is None
    guard.observe_lowstate(4, {}, {}, {}, 0.1)
    assert guard.fault is not None and guard.fault.kind == "mode"


def test_motion_guard_detects_missing_feedback_and_state():
    guard = MotionGuard(["right_elbow_joint"], startup_grace_s=0.0,
                        lowstate_timeout_s=1.0, feedback_timeout_s=1.0,
                        started_at=0.0)
    assert guard.poll(0.5).kind == "lowstate"

    guard = MotionGuard(["right_elbow_joint"], startup_grace_s=0.0,
                        lowstate_timeout_s=1.0, feedback_timeout_s=1.0,
                        started_at=0.0)
    guard.observe_state({}, {}, {}, 0.5)
    assert guard.poll(0.6).kind == "feedback"

    guard = MotionGuard(["right_elbow_joint"], startup_grace_s=0.0,
                        lowstate_timeout_s=1.0, feedback_timeout_s=1.0,
                        started_at=0.0)
    guard.observe_state({}, {}, {}, 0.5)
    guard.observe_feedback({}, 0.6)
    assert guard.poll(0.7) is None


def test_motion_guard_rejects_invalid_thresholds():
    with pytest.raises(ValueError, match="torque_limit_scale"):
        MotionGuard(["right_elbow_joint"], torque_limit_scale=1.5)
    with pytest.raises(ValueError, match="tracking thresholds"):
        MotionGuard(["right_elbow_joint"], tracking_error_hold_s=-1.0)


def test_feedback_error_extraction_and_malformed_feedback():
    msg = SimpleNamespace(
        joint_names=["right_elbow_joint"],
        error=[0.03],
        desired=[0.90],
        actual=[0.87],
    )
    assert se._feedback_errors(msg, ["right_elbow_joint"]) == {
        "right_elbow_joint": 0.03
    }
    fallback = SimpleNamespace(joint_names=[], error=[],
                               desired=[0.90], actual=[0.87])
    assert se._feedback_errors(fallback, ["right_elbow_joint"]) == {
        "right_elbow_joint": pytest.approx(0.03)
    }
    with pytest.raises(ValueError, match="usable joint errors"):
        se._feedback_errors(SimpleNamespace(joint_names=[], error=[], desired=[],
                                            actual=[]), ["right_elbow_joint"])
    # The real ROS message has JointTrajectoryPoint objects here, not arrays.
    point = lambda positions: SimpleNamespace(positions=positions)
    real_shape = SimpleNamespace(
        joint_names=["right_elbow_joint"],
        desired=point([0.90]),
        actual=point([0.87]),
        error=point([0.03]),
    )
    assert se._feedback_errors(real_shape, ["right_elbow_joint"]) == {
        "right_elbow_joint": 0.03
    }
    fallback_real = SimpleNamespace(
        joint_names=["right_elbow_joint"],
        desired=point([0.90]),
        actual=point([0.87]),
        error=point([]),
    )
    assert se._feedback_errors(fallback_real, ["right_elbow_joint"]) == {
        "right_elbow_joint": pytest.approx(0.03)
    }


def _live_from_scene(scene):
    return {
        "ok": True,
        "table": {
            "plane_normal": list(scene["table"]["plane_normal"]),
            "plane_offset": scene["table"]["plane_offset"],
        },
        "bottle": {
            "axis_base_xy": list(scene["bottle"]["axis_base_xy"]),
            "cap_top_h_m": scene["bottle"]["cap_top_h_m"],
        },
    }


def test_live_scene_accepts_small_camera_noise_and_rejects_motion():
    scene = _scene()
    live = _live_from_scene(scene)
    metrics = validate_live_scene(scene, live)
    assert metrics["table_offset_mm"] == pytest.approx(0.0)
    assert metrics["bottle_xy_mm"] == pytest.approx(0.0)

    live["table"]["plane_offset"] += 0.002
    live["bottle"]["axis_base_xy"][0] += 0.003
    validate_live_scene(scene, live)

    moved = _live_from_scene(scene)
    moved["table"]["plane_offset"] += 0.02
    with pytest.raises(GuardRejected, match="table height differs"):
        validate_live_scene(scene, moved)

    moved = _live_from_scene(scene)
    moved["bottle"]["axis_base_xy"][1] -= 0.03
    with pytest.raises(GuardRejected, match="bottle centre differs"):
        validate_live_scene(scene, moved)

    with pytest.raises(GuardRejected, match="not ok"):
        validate_live_scene(scene, {"ok": False})


def test_live_scene_hint_uses_bottle_centre_and_radius():
    scene = _scene()
    hint = live_scene_hint(scene)
    assert hint == pytest.approx((0.40, -0.01, 0.0332 + 0.02))


def test_live_scene_watcher_sets_a_fault_from_a_bad_measurement():
    scene = _scene()
    live = _live_from_scene(scene)
    live["bottle"]["axis_base_xy"][0] += 0.05

    watcher = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        fetch=lambda *args, **kwargs: live,
        interval_s=0.01,
    )
    watcher.start()
    deadline = time.monotonic() + 1.0
    while watcher.fault is None and time.monotonic() < deadline:
        time.sleep(0.01)
    watcher.stop(timeout_s=1.0)
    assert watcher.fault is not None
    assert watcher.fault.kind == "live_scene"
    assert "bottle centre differs" in watcher.fault.message
