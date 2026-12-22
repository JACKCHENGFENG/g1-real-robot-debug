"""Pure tests for the scene gate and the live motion guard."""

from __future__ import annotations

import copy
import math
import time
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

import pytest

from g1_moveit import staged_executor as se
from g1_moveit.runtime_guard import (
    MIN_APPROACH_GUARD_MARGIN_M,
    GuardRejected,
    LiveSceneWatcher,
    MotionGuard,
    approach_guard_candidates,
    is_anchor_occlusion_error,
    is_bottle_outlier_error,
    is_live_scene_timeout_error,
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


def test_approach_guard_ladder_never_drops_below_the_hard_floor():
    assert approach_guard_candidates(0.20, 0.18, 0.15) == (0.20, 0.18, 0.15)
    # Duplicate / out-of-order settings collapse into one descending ladder.
    assert approach_guard_candidates(0.20, 0.15, 0.15) == (0.20, 0.15)
    assert approach_guard_candidates(0.20, 0.25, 0.15) == (0.20, 0.15)
    # A stricter (higher) nominal guard is preserved.
    assert approach_guard_candidates(0.25, 0.18, 0.15) == (0.25, 0.18, 0.15)
    # A plan guard below the floor is raised to the floor, never lowered.
    assert approach_guard_candidates(0.10, 0.18, 0.15) == (0.15,)


def test_approach_guard_ladder_rejects_below_floor_or_bad_values():
    with pytest.raises(ValueError, match="hard floor"):
        approach_guard_candidates(0.20, 0.18, MIN_APPROACH_GUARD_MARGIN_M - 0.01)
    with pytest.raises(ValueError, match="finite and positive"):
        approach_guard_candidates(0.20, 0.0, 0.15)
    with pytest.raises(ValueError, match="finite and positive"):
        approach_guard_candidates(0.20, 0.18, float("nan"))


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


def test_live_scene_rejects_body_fit_when_plan_used_orange_cap():
    scene = _scene()
    scene["bottle"]["axis_source"] = "orange_cap"
    live = _live_from_scene(scene)
    live["bottle"]["axis_source"] = "body_known_radius"
    with pytest.raises(GuardRejected, match="anchor fell back"):
        validate_live_scene(scene, live)


def test_live_scene_rejects_bogus_orange_cap_height():
    scene = _scene()
    scene["bottle"]["axis_source"] = "orange_cap"
    live = _live_from_scene(scene)
    live["bottle"]["axis_source"] = "orange_cap"
    live["bottle"]["cap_top_h_m"] = 0.272
    with pytest.raises(GuardRejected, match="orange-cap height differs"):
        validate_live_scene(scene, live)


def test_live_scene_accepts_orange_cap_anchor_and_matching_height():
    scene = _scene()
    scene["bottle"]["axis_source"] = "orange_cap"
    live = _live_from_scene(scene)
    live["bottle"]["axis_source"] = "orange_cap"
    metrics = validate_live_scene(scene, live)
    assert metrics["bottle_xy_mm"] == pytest.approx(0.0)


def test_live_scene_hint_uses_bottle_centre_and_radius():
    scene = _scene()
    hint = live_scene_hint(scene)
    assert hint == pytest.approx((0.40, -0.01, 0.0332 + 0.02))


def test_live_scene_timeout_error_is_distinct_from_other_failures():
    assert is_live_scene_timeout_error(
        GuardRejected(
            "live scene service unreachable: <urlopen error timed out>"
        )
    )
    assert is_live_scene_timeout_error(
        "live scene (descent pre-plan): live scene service unreachable: timed out"
    )
    # Connection refused, invalid JSON and anchor/table errors are not
    # timeouts and must not be retried by the timeout path.
    assert not is_live_scene_timeout_error(
        "live scene service unreachable: [Errno 111] Connection refused"
    )
    assert not is_live_scene_timeout_error(
        "orange cap not detected (body_known_radius fallback)"
    )
    assert not is_live_scene_timeout_error("table height differs by 5.0 mm")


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


def test_live_scene_watcher_angle_override_allows_a_known_normal_drift():
    """I-41: a per-run table-angle override also applies during motion."""
    scene = _scene()
    live = _live_from_scene(scene)
    theta = math.radians(2.5)
    live["table"]["plane_normal"] = [math.sin(theta), 0.0, math.cos(theta)]
    kwargs = dict(
        url="http://example.invalid/scene",
        plan_scene=scene,
        waist=(0.0, 0.0, 0.0),
        fetch=lambda *args, **kwargs: live,
    )
    default = LiveSceneWatcher(**kwargs)
    fault = default.poll_once()
    assert fault is not None and "table normal" in fault.message
    relaxed = LiveSceneWatcher(
        **kwargs, table_angle_tol_rad=math.radians(3.0),
    )
    assert relaxed.poll_once() is None


def test_anchor_occlusion_errors_are_identified_narrowly():
    anchor = GuardRejected(
        "live bottle anchor fell back to body_known_radius (orange cap not "
        "detected); body-fit centre is not trusted"
    )
    assert is_anchor_occlusion_error(anchor) is True
    assert is_anchor_occlusion_error("orange cap not detected") is True
    assert is_anchor_occlusion_error(
        "live orange-cap height differs by 47.6 mm (limit 30.0)"
    ) is True
    table = GuardRejected("live table height differs by 25.6 mm (limit 10.0)")
    assert is_anchor_occlusion_error(table) is False
    bottle = GuardRejected("live bottle centre differs by 20.7 mm (limit 20.0)")
    assert is_anchor_occlusion_error(bottle) is False
    assert is_bottle_outlier_error(bottle) is True
    assert is_bottle_outlier_error(table) is False
    assert is_bottle_outlier_error(anchor) is False


def test_live_scene_watcher_retries_a_transient_anchor_occlusion():
    """I-44: a single orange-cap miss may be transient (open hand/settle)."""
    scene = _scene()
    scene["bottle"]["axis_source"] = "orange_cap"
    occluded = _live_from_scene(scene)
    occluded["bottle"]["axis_source"] = "body_known_radius"
    good = _live_from_scene(scene)
    good["bottle"]["axis_source"] = "orange_cap"
    calls = []

    def fetch(*args, **kwargs):
        calls.append(1)
        return occluded if len(calls) == 1 else good

    watcher = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=1,
        anchor_retry_delay_s=0.0,
        fetch=fetch,
    )
    assert watcher.poll_once() is None
    assert len(calls) == 2


def test_live_scene_watcher_never_retries_table_or_bottle_drift():
    scene = _scene()
    moved = _live_from_scene(scene)
    moved["table"]["plane_offset"] += 0.05
    calls = []

    def fetch(*args, **kwargs):
        calls.append(1)
        return moved

    watcher = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=2,
        anchor_retry_delay_s=0.0,
        fetch=fetch,
    )
    fault = watcher.poll_once()
    assert fault is not None
    assert "table height differs" in fault.message
    assert len(calls) == 1


def test_live_scene_watcher_uses_bounded_last_valid_anchor_with_current_table():
    """I-45: at q_pre the cap can be hidden; keep the current table checks."""
    scene = _scene()
    scene["bottle"]["axis_source"] = "orange_cap"
    last_valid_bottle = {
        "axis_base_xy": [0.402, -0.011],
        "cap_top_h_m": 0.181,
        "axis_source": "orange_cap",
    }
    occluded = _live_from_scene(scene)
    occluded["bottle"]["axis_source"] = "body_known_radius"
    occluded["bottle"]["axis_base_xy"] = [0.420, -0.025]
    watcher = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=0,
        anchor_fallback_bottle=last_valid_bottle,
        anchor_fallback_captured_at=time.monotonic(),
        anchor_grace_s=5.0,
        fetch=lambda *args, **kwargs: occluded,
    )
    assert watcher.poll_once() is None
    assert watcher.anchor_fallback_used is True
    metrics = watcher.metrics
    assert metrics is not None
    assert metrics["bottle_xy_mm"] == pytest.approx(2.2, abs=0.2)

    # A table move in the current measurement is still fatal: the fallback
    # only replaces the bottle anchor, never the table.
    drifted = _live_from_scene(scene)
    drifted["table"]["plane_offset"] += 0.05
    drifted["bottle"]["axis_source"] = "body_known_radius"
    watcher2 = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=0,
        anchor_fallback_bottle=last_valid_bottle,
        anchor_fallback_captured_at=time.monotonic(),
        anchor_grace_s=5.0,
        fetch=lambda *args, **kwargs: drifted,
    )
    fault = watcher2.poll_once()
    assert fault is not None
    assert "table height differs" in fault.message

    # Expired last-valid anchor is refused.
    watcher3 = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=0,
        anchor_fallback_bottle=last_valid_bottle,
        anchor_fallback_captured_at=time.monotonic() - 10.0,
        anchor_grace_s=5.0,
        fetch=lambda *args, **kwargs: occluded,
    )
    fault3 = watcher3.poll_once()
    assert fault3 is not None
    assert "orange cap not detected" in fault3.message


def test_live_scene_watcher_descending_outlier_fallback_is_bounded_and_opt_in():
    """I-46: during descent a spurious 30 mm cap jump may fall back, but only
    when the caller opts in (descent-only) and the grace is valid."""
    scene = _scene()
    scene["bottle"]["axis_source"] = "orange_cap"
    last_valid_bottle = {
        "axis_base_xy": [0.402, -0.011],
        "cap_top_h_m": 0.181,
        "axis_source": "orange_cap",
    }
    outlier = _live_from_scene(scene)
    outlier["bottle"]["axis_source"] = "orange_cap"
    outlier["bottle"]["axis_base_xy"] = [0.432, -0.021]  # ~33.5 mm jump

    # Approach/startup default: a real bottle-centre drift must still fail.
    watcher_off = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=0,
        anchor_fallback_bottle=last_valid_bottle,
        anchor_fallback_captured_at=time.monotonic(),
        anchor_grace_s=5.0,
        allow_bottle_outlier_fallback=False,
        fetch=lambda *args, **kwargs: outlier,
    )
    fault_off = watcher_off.poll_once()
    assert fault_off is not None
    assert "bottle centre differs" in fault_off.message
    assert watcher_off.anchor_fallback_used is False

    # Descent opt-in: use the last valid orange_cap + current table.
    watcher_on = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=0,
        anchor_fallback_bottle=last_valid_bottle,
        anchor_fallback_captured_at=time.monotonic(),
        anchor_grace_s=5.0,
        allow_bottle_outlier_fallback=True,
        fetch=lambda *args, **kwargs: outlier,
    )
    assert watcher_on.poll_once() is None
    assert watcher_on.anchor_fallback_used is True
    metrics = watcher_on.metrics
    assert metrics is not None
    assert metrics["bottle_xy_mm"] == pytest.approx(2.2, abs=0.2)

    # The fallback never relaxes the table gate.
    drifted = copy.deepcopy(outlier)
    drifted["table"]["plane_offset"] += 0.05
    watcher_drift = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=0,
        anchor_fallback_bottle=last_valid_bottle,
        anchor_fallback_captured_at=time.monotonic(),
        anchor_grace_s=5.0,
        allow_bottle_outlier_fallback=True,
        fetch=lambda *args, **kwargs: drifted,
    )
    fault_drift = watcher_drift.poll_once()
    assert fault_drift is not None
    assert "table height differs" in fault_drift.message

    # Expired grace falls back to the strict outlier fault.
    watcher_stale = LiveSceneWatcher(
        "http://example.invalid/scene",
        scene,
        (0.0, 0.0, 0.0),
        anchor_retries=0,
        anchor_fallback_bottle=last_valid_bottle,
        anchor_fallback_captured_at=time.monotonic() - 10.0,
        anchor_grace_s=5.0,
        allow_bottle_outlier_fallback=True,
        fetch=lambda *args, **kwargs: outlier,
    )
    fault_stale = watcher_stale.poll_once()
    assert fault_stale is not None
    assert "bottle centre differs" in fault_stale.message
