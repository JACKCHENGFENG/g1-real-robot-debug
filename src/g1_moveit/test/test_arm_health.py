"""Pure tests for arm thermal/mode health, the non-rest watchdog and CLI."""

from __future__ import annotations

import importlib.util
import json
import subprocess
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

from g1_core.robot_model import (
    BOTH_ARMS,
    HANDOVER_REST_Q,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    URDF_JOINT_NAMES,
)
from g1_moveit import arm_health as ah

WORKSPACE = Path(__file__).resolve().parents[3]
TOOLS = WORKSPACE / "tools"


def _load_cli():
    spec = importlib.util.spec_from_file_location(
        "tests_tools_arm_health_cli", TOOLS / "arm_health.py"
    )
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


CLI = _load_cli()


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _motor(index: int, *, mode: int = 1, q=None, temp=(35, 35), motorstate: int = 0):
    if q is None:
        q = HANDOVER_REST_Q.get(index, 0.0)
    return SimpleNamespace(
        mode=mode,
        q=float(q),
        dq=0.0,
        ddq=0.0,
        tau_est=0.0,
        temperature=list(temp),
        vol=52.0,
        sensor=[0, 0],
        motorstate=motorstate,
    )


def _lowstate(overrides: dict | None = None) -> SimpleNamespace:
    """LowState-like object with all 35 motors; override arm motors by index."""
    overrides = {} if overrides is None else overrides
    motors = [_motor(index) for index in range(35)]
    for index, fields in overrides.items():
        motors[int(index)] = _motor(int(index), **fields)
    return SimpleNamespace(motor_state=motors, mode_machine=5, temperature=40)


def _motor_dict(index: int, **fields):
    motor = _motor(index, **fields)
    return {
        "mode": motor.mode,
        "q": motor.q,
        "dq": motor.dq,
        "tau_est": motor.tau_est,
        "temperature": list(motor.temperature),
        "motorstate": motor.motorstate,
    }


def _lowstate_dict(overrides: dict | None = None) -> dict:
    overrides = {} if overrides is None else overrides
    motors = [_motor_dict(index) for index in range(35)]
    for index, fields in overrides.items():
        motors[int(index)] = _motor_dict(int(index), **fields)
    return {"mode_machine": 5, "motor_state": motors}


def _sample(overrides: dict | None = None):
    return ah.from_lowstate(_lowstate(overrides), captured_at=0.0)


def _non_rest_sample(joint: int = 25, delta: float = 0.5, overrides=None):
    fields = dict(overrides or {})
    fields[joint] = {"q": HANDOVER_REST_Q[joint] + delta}
    return _sample(fields)


def _hold_guard(**kwargs):
    """Guard for hold-timer tests: stale /lowstate is disabled by a long limit."""
    options = {"started_at": 0.0, "lowstate_timeout_s": 1000.0}
    options.update(kwargs)
    return ah.ArmHealthGuard(**options)


# ---------------------------------------------------------------------------
# Thresholds
# ---------------------------------------------------------------------------


def test_default_thresholds_match_the_task_and_are_validated():
    assert ah.DEFAULT_STOP_TEMPERATURE_C == 85.0
    assert ah.DEFAULT_WARN_TEMPERATURE_C == 70.0
    assert ah.DEFAULT_HOLD_TIMEOUT_S == 60.0
    assert ah.DEFAULT_ABSOLUTE_TIMEOUT_S == 180.0
    assert ah.DEFAULT_REST_TOLERANCE_RAD == 0.10
    thresholds = ah.validate_thresholds()
    assert thresholds == ah.DEFAULT_THRESHOLDS
    assert thresholds.hold_no_progress_timeout_s == 60.0
    assert thresholds.hold_absolute_timeout_s == 180.0
    assert thresholds.as_dict() == {
        "stop_temperature_c": 85.0,
        "warn_temperature_c": 70.0,
        "hold_timeout_s": 60.0,
        "absolute_timeout_s": 180.0,
        "rest_tolerance_rad": 0.10,
        "lowstate_timeout_s": 1.0,
    }


def test_thresholds_accept_stricter_values_and_the_allowed_caps():
    assert ah.validate_thresholds(stop_temperature_c=60.0, warn_temperature_c=50.0)
    strict = ah.validate_thresholds(
        stop_temperature_c=85.0,
        warn_temperature_c=65.0,
        hold_timeout_s=180.0,
        absolute_timeout_s=180.0,
        rest_tolerance_rad=0.10,
        lowstate_timeout_s=0.5,
    )
    assert strict.stop_temperature_c == 85.0
    assert strict.rest_tolerance_rad == 0.10


@pytest.mark.parametrize(
    "kwargs",
    [
        {"stop_temperature_c": 85.1},
        {"stop_temperature_c": 86.0},
        {"stop_temperature_c": 85.0, "warn_temperature_c": 85.0},
        {"stop_temperature_c": 80.0, "warn_temperature_c": 85.0},
        {"warn_temperature_c": -1.0},
        {"hold_timeout_s": 0.0},
        {"hold_timeout_s": -5.0},
        {"hold_timeout_s": 180.1},
        {"hold_timeout_s": 200.0},
        {"absolute_timeout_s": 180.1},
        {"hold_timeout_s": 60.0, "absolute_timeout_s": 59.0},
        {"rest_tolerance_rad": 0.0},
        {"rest_tolerance_rad": 0.101},
        {"rest_tolerance_rad": 0.2},
        {"rest_tolerance_rad": -0.1},
        {"lowstate_timeout_s": 0.0},
        {"lowstate_timeout_s": -1.0},
        {"stop_temperature_c": float("nan")},
        {"hold_timeout_s": float("inf")},
    ],
)
def test_thresholds_refuse_weaker_or_invalid_values(kwargs):
    with pytest.raises(ah.ArmHealthConfigError):
        ah.validate_thresholds(**kwargs)


def test_guard_constructor_uses_the_same_validation():
    guard = ah.ArmHealthGuard(stop_temperature_c=60.0, warn_temperature_c=50.0)
    assert guard.thresholds.stop_temperature_c == 60.0
    assert guard.thresholds.warn_temperature_c == 50.0
    with pytest.raises(ah.ArmHealthConfigError):
        ah.ArmHealthGuard(stop_temperature_c=85.1)
    with pytest.raises(ah.ArmHealthConfigError):
        ah.ArmHealthGuard(stop_temperature_c=50.0, warn_temperature_c=55.0)
    with pytest.raises(ah.ArmHealthConfigError):
        ah.ArmHealthGuard(hold_timeout_s=181.0)
    with pytest.raises(ah.ArmHealthConfigError):
        ah.ArmHealthGuard(absolute_timeout_s=181.0)
    with pytest.raises(ah.ArmHealthConfigError):
        ah.ArmHealthGuard(rest_tolerance_rad=0.2)
    with pytest.raises(ah.ArmHealthConfigError):
        ah.ArmHealthGuard(hold_joints=(22, 23), monitored_joints=(22,))


def test_per_channel_thresholds_validate_and_use_both_sensors():
    thresholds = ah.validate_thresholds(
        casing_stop_temperature_c=85.0,
        casing_warn_temperature_c=70.0,
        winding_stop_temperature_c=115.0,
        winding_warn_temperature_c=85.0,
    )
    assert thresholds.per_channel is True
    assert thresholds.as_dict()["winding_stop_temperature_c"] == 115.0

    # Casing 82, winding 90: casing is fine; winding is a warning only.
    warn = ah.arm_health_status(
        _sample({23: {"temp": (82, 90)}}), thresholds=thresholds,
    )
    assert warn.healthy is True
    assert warn.faults == ()
    assert any("winding temperature 90" in w for w in warn.warnings)

    # Casing 86 exceeds the casing stop even though winding is lower.
    casing = ah.arm_health_status(
        _sample({23: {"temp": (86, 80)}}), thresholds=thresholds,
    )
    assert casing.healthy is False
    assert "casing temperature 86 C >= casing stop 85 C" in casing.faults[0].message

    # Winding 116 exceeds the winding stop.
    winding = ah.arm_health_status(
        _sample({23: {"temp": (80, 116)}}), thresholds=thresholds,
    )
    assert winding.healthy is False
    assert "winding temperature 116 C >= winding stop 115 C" in winding.faults[0].message

    for kwargs in (
        {"casing_stop_temperature_c": 85.0},
        {"casing_stop_temperature_c": 86.0, "casing_warn_temperature_c": 70.0,
         "winding_stop_temperature_c": 115.0, "winding_warn_temperature_c": 85.0},
        {"casing_stop_temperature_c": 85.0, "casing_warn_temperature_c": 70.0,
         "winding_stop_temperature_c": 121.0, "winding_warn_temperature_c": 85.0},
        {"casing_stop_temperature_c": 85.0, "casing_warn_temperature_c": 85.0,
         "winding_stop_temperature_c": 115.0, "winding_warn_temperature_c": 85.0},
    ):
        with pytest.raises(ah.ArmHealthConfigError):
            ah.validate_thresholds(**kwargs)


# ---------------------------------------------------------------------------
# Parser
# ---------------------------------------------------------------------------


def test_from_lowstate_parses_both_arms_from_object_and_mapping():
    sample = ah.from_lowstate(
        _lowstate({
            22: {"q": 0.1, "temp": (40, 41)},
            23: {"q": -0.2, "temp": (42, 50)},
            16: {"temp": (60, 61)},
        }),
        captured_at=0.0,
        observed_at="2026-12-18T21:00:00+09:00",
        source="/lowstate",
    )
    assert sample.captured_at == 0.0
    assert sample.observed_at == "2026-12-18T21:00:00+09:00"
    assert sample.source == "/lowstate"
    assert tuple(sorted(sample.motors)) == BOTH_ARMS
    assert sample.motors[22].name == "right_shoulder_pitch_joint"
    assert sample.motors[22].q == pytest.approx(0.1)
    assert sample.motors[22].temperature_c == pytest.approx(41.0)
    assert sample.motors[22].temperature_sensors_c == (40.0, 41.0)
    assert sample.motors[23].temperature_c == pytest.approx(50.0)
    assert sample.motors[16].temperature_c == pytest.approx(61.0)
    assert sample.motors[28].name == "right_wrist_yaw_joint"

    mapping_sample = ah.from_lowstate(
        _lowstate_dict({
            22: {"q": 0.1, "temp": (40, 41)},
            23: {"q": -0.2, "temp": (42, 50)},
            16: {"temp": (60, 61)},
        }),
        captured_at=0.0,
        observed_at="2026-12-18T21:00:00+09:00",
        source="/lowstate",
    )
    assert mapping_sample.motors == sample.motors


def test_from_lowstate_accepts_sequence_and_mapping_keyed_by_index_or_name():
    sequence = [_motor_dict(index) for index in range(35)]
    by_sequence = ah.from_lowstate(sequence, captured_at=0.0)
    by_object = ah.from_lowstate(_lowstate(), captured_at=0.0)
    assert by_sequence.motors == by_object.motors

    by_index = {index: _motor_dict(index) for index in BOTH_ARMS}
    assert ah.from_lowstate(by_index, captured_at=0.0).motors == by_object.motors

    by_name = {
        URDF_JOINT_NAMES[index]: _motor_dict(index) for index in BOTH_ARMS
    }
    assert ah.from_lowstate(by_name, captured_at=0.0).motors == by_object.motors


def test_from_lowstate_accepts_scalar_temperature_and_uses_max_sensor():
    mapping = {index: _motor_dict(index) for index in BOTH_ARMS}
    mapping[22]["temperature"] = 44
    mapping[23]["temperature"] = [60, 70]
    mapping[24]["temperature"] = [77, 111]
    sample = ah.from_lowstate(mapping, captured_at=0.0)
    assert sample.motors[22].temperature_c == 44.0
    assert sample.motors[22].temperature_sensors_c == (44.0,)
    assert sample.motors[23].temperature_c == 70.0
    assert sample.motors[24].temperature_c == 111.0


@pytest.mark.parametrize(
    "bad_msg, match",
    [
        (object(), "no motor_state"),
        (SimpleNamespace(motor_state=[_motor(0)] * 28), "need index 28"),
        ({"motor_state": []}, "need index 15"),
        ({"other": 1}, "no entry for arm motor 15"),
        (
            {"motor_state": [_motor_dict(i) for i in range(15)]
             + [{k: v for k, v in _motor_dict(23).items() if k != "mode"}]},
            "missing field 'mode'",
        ),
        (
            {"motor_state": [_motor_dict(i) for i in range(23)]
             + [{k: v for k, v in _motor_dict(23).items() if k != "temperature"}]},
            "missing field 'temperature'",
        ),
        (
            {"motor_state": [_motor_dict(i) for i in range(23)]
             + [{**_motor_dict(23), "temperature": []}]},
            "temperature is empty",
        ),
        (
            {"motor_state": [_motor_dict(i) for i in range(23)]
             + [{**_motor_dict(23), "q": float("nan")}]},
            "not finite",
        ),
        (
            {"motor_state": [_motor_dict(i) for i in range(23)]
             + [{**_motor_dict(23), "temperature": ["hot", 40]}]},
            "not a number",
        ),
    ],
)
def test_from_lowstate_rejects_malformed_samples(bad_msg, match):
    with pytest.raises(ah.ArmHealthParseError, match=match):
        ah.from_lowstate(bad_msg, captured_at=0.0)


# ---------------------------------------------------------------------------
# Rest deviation
# ---------------------------------------------------------------------------


def test_rest_deviation_reports_worst_right_arm_joint():
    sample = _sample()
    assert ah.right_arm_rest_deviation(sample) == (22, 0.0)
    assert ah.left_arm_rest_deviation(sample) == (15, 0.0)

    sample = _sample({25: {"q": HANDOVER_REST_Q[25] + 0.3}})
    index, deviation = ah.right_arm_rest_deviation(sample)
    assert index == 25
    assert deviation == pytest.approx(0.3)
    # Moving a left-arm joint must not affect the right-arm hold timer.
    left_moved = _sample({16: {"q": HANDOVER_REST_Q[16] + 0.4}})
    assert ah.right_arm_rest_deviation(left_moved)[1] == pytest.approx(0.0)
    index, deviation = ah.left_arm_rest_deviation(left_moved)
    assert index == 16
    assert deviation == pytest.approx(0.4)


def test_rest_deviation_ignores_missing_rest_entries_and_missing_joints():
    sample = _sample({22: {"q": 0.5}})
    index, deviation = ah.rest_deviation(
        sample, joints=RIGHT_ARM_JOINTS, rest_q={22: 0.1}
    )
    assert (index, deviation) == (22, pytest.approx(0.4))
    # Only left-arm motors in the sample -> no right-arm deviation available.
    left_only = ah.from_lowstate(_lowstate(), joints=LEFT_ARM_JOINTS, captured_at=0.0)
    assert ah.right_arm_rest_deviation(left_only) == (None, 0.0)


# ---------------------------------------------------------------------------
# Status classification
# ---------------------------------------------------------------------------


def test_status_healthy_at_rest():
    status = ah.arm_health_status(_sample())
    assert status.healthy is True
    assert status.lowstate_available is True
    assert status.faults == ()
    assert status.warnings == ()
    assert status.left is not None and status.left.healthy
    assert status.right is not None and status.right.healthy
    assert status.right_at_rest is True
    assert status.right_rest_deviation_rad == pytest.approx(0.0)
    assert status.right_rest_deviation_index == 22
    assert status.hold_watchdog_applicable is False
    payload = status.to_dict()
    assert payload["healthy"] is True
    assert payload["right_at_rest"] is True
    assert payload["thresholds"]["stop_temperature_c"] == 85.0
    assert len(payload["right"]["motors"]) == 7
    assert payload["right"]["motors"][0]["healthy"] is True


def test_status_mode_fault_is_immediate_and_reports_joint():
    status = ah.arm_health_status(_sample({16: {"mode": 0}}))
    assert status.healthy is False
    assert [f.kind for f in status.faults] == ["mode"]
    fault = status.faults[0]
    assert fault.joint == "left_shoulder_roll_joint"
    assert fault.joint_index == 16
    assert fault.value == 0.0
    assert "mode=0" in fault.message
    assert status.left.healthy is False
    assert status.right.healthy is True
    assert status.right_at_rest is True

    status = ah.arm_health_status(_sample({23: {"mode": 2}}))
    assert status.healthy is False
    assert status.right.healthy is False
    assert status.faults[0].joint_index == 23


def test_status_motorstate_fault_is_immediate():
    status = ah.arm_health_status(_sample({23: {"motorstate": 512}}))
    assert status.healthy is False
    assert [f.kind for f in status.faults] == ["motorstate"]
    fault = status.faults[0]
    assert fault.joint == "right_shoulder_roll_joint"
    assert fault.joint_index == 23
    assert fault.value == 512.0
    assert "motorstate=512" in fault.message
    # 512 with mode=1 and rest pose is still an immediate fault.
    assert status.right_at_rest is True

    # Left arm motorstate is monitored too.
    status = ah.arm_health_status(_sample({17: {"motorstate": 1}}))
    assert status.healthy is False
    assert status.faults[0].joint_index == 17


def test_status_temperature_uses_max_sensor_and_boundaries():
    # Warning boundary: 70 C, stop boundary: 85 C.
    assert ah.arm_health_status(_sample({23: {"temp": (69, 69)}})).healthy is True
    assert ah.arm_health_status(_sample({23: {"temp": (69, 69)}})).warnings == ()

    warn = ah.arm_health_status(_sample({23: {"temp": (70, 69)}}))
    assert warn.healthy is True
    assert warn.faults == ()
    assert len(warn.warnings) == 1
    assert "right_shoulder_roll_joint" in warn.warnings[0]
    assert "70" in warn.warnings[0]

    below_stop = ah.arm_health_status(_sample({23: {"temp": (84, 84)}}))
    assert below_stop.healthy is True
    assert len(below_stop.warnings) == 1

    at_stop = ah.arm_health_status(_sample({23: {"temp": (85, 84)}}))
    assert at_stop.healthy is False
    assert [f.kind for f in at_stop.faults] == ["temperature"]
    assert at_stop.faults[0].value == 85.0
    assert ">= stop 85" in at_stop.faults[0].message

    # max(temperature[0], temperature[1]) is what matters.
    high_second = ah.arm_health_status(_sample({23: {"temp": (80, 90)}}))
    assert high_second.healthy is False
    assert high_second.faults[0].value == 90.0
    assert "sensors 80/90" in high_second.faults[0].message

    high_second_2 = ah.arm_health_status(_sample({23: {"temp": (77, 111)}}))
    assert high_second_2.healthy is False
    assert high_second_2.faults[0].value == 111.0
    assert "sensors 77/111" in high_second_2.faults[0].message


def test_status_custom_thresholds_and_warning_exclusion_on_fault():
    sample = _sample({
        22: {"temp": (74, 86)},
        23: {"temp": (77, 111)},
        24: {"temp": (72, 75)},
        25: {"temp": (45, 45)},
    })
    status = ah.arm_health_status(sample)
    assert status.healthy is False
    assert [(f.kind, f.joint_index, f.value) for f in status.faults] == [
        ("temperature", 22, 86.0),
        ("temperature", 23, 111.0),
    ]
    assert len(status.warnings) == 1
    assert "right_shoulder_yaw_joint" in status.warnings[0]
    assert "75" in status.warnings[0]

    # Stricter thresholds: 60 C stop, 50 C warn.
    stricter = ah.arm_health_status(
        _sample({23: {"temp": (59, 59)}}),
        stop_temperature_c=60.0,
        warn_temperature_c=50.0,
    )
    assert stricter.healthy is True
    assert len(stricter.warnings) == 1
    at_new_stop = ah.arm_health_status(
        _sample({23: {"temp": (60, 60)}}),
        stop_temperature_c=60.0,
        warn_temperature_c=50.0,
    )
    assert at_new_stop.healthy is False
    assert at_new_stop.faults[0].kind == "temperature"


def test_status_rest_tolerance_boundary():
    at_tolerance = _sample({25: {"q": HANDOVER_REST_Q[25] + 0.10}})
    status = ah.arm_health_status(at_tolerance)
    assert status.healthy is True
    assert status.right_at_rest is True
    assert status.right_rest_deviation_rad == pytest.approx(0.10)

    over = _sample({25: {"q": HANDOVER_REST_Q[25] + 0.1001}})
    status = ah.arm_health_status(over)
    assert status.healthy is True  # non-rest is not itself unhealthy
    assert status.right_at_rest is False
    assert status.hold_watchdog_applicable is True
    assert status.right_rest_deviation_joint == "right_elbow_joint"

    stricter = ah.arm_health_status(
        at_tolerance, rest_tolerance_rad=0.05
    )
    assert stricter.right_at_rest is False


def test_status_none_raw_and_malformed_samples():
    status = ah.arm_health_status(None)
    assert status.healthy is False
    assert status.lowstate_available is False
    assert [f.kind for f in status.faults] == ["no_lowstate"]
    assert status.left is None and status.right is None
    assert status.right_at_rest is False
    payload = status.to_dict()
    assert payload["lowstate_available"] is False
    assert payload["error"]

    raw = ah.arm_health_status(_lowstate())
    assert raw.healthy is True

    malformed = ah.arm_health_status({"motor_state": []})
    assert malformed.healthy is False
    assert malformed.lowstate_available is False
    assert malformed.faults[0].kind == "lowstate"

    with pytest.raises(ah.ArmHealthConfigError):
        ah.arm_health_status(
            _sample(), thresholds=ah.DEFAULT_THRESHOLDS, stop_temperature_c=60.0
        )


def test_real_i26_lowstate_evidence_is_flagged_unhealthy():
    """The recorded I-26 /lowstate files must be caught by this guard."""
    yaml = pytest.importorskip("yaml")
    now_path = WORKSPACE / "log" / "g1_agent" / "lowstate_now.txt"
    now2_path = WORKSPACE / "log" / "g1_agent" / "lowstate_now2.txt"
    if not (now_path.is_file() and now2_path.is_file()):
        pytest.skip("I-26 evidence logs not present")

    now_doc = [doc for doc in yaml.safe_load_all(now_path.read_text()) if doc][0]
    now2_doc = [doc for doc in yaml.safe_load_all(now2_path.read_text()) if doc][0]

    # lowstate_now.txt: right arm dropped (mode=0), j23 motorstate=512, 75 C.
    now = ah.arm_health_status(ah.from_lowstate(now_doc, captured_at=0.0))
    assert now.healthy is False
    assert now.left.healthy is True
    assert now.right.healthy is False
    assert now.right_at_rest is False
    kinds = [(f.kind, f.joint_index) for f in now.faults]
    for index in RIGHT_ARM_JOINTS:
        assert ("mode", index) in kinds
    assert ("motorstate", 23) in kinds
    j23_state = [f for f in now.faults if f.kind == "motorstate"][0]
    assert j23_state.value == 512.0
    # Under the official-aligned 85 C stop, 75 C is a warning, not a fault;
    # the mode=0 / motorstate=512 faults alone still make this state unhealthy.
    assert ("temperature", 23) not in kinds
    assert any("75 C" in w for w in now.warnings)

    # lowstate_now2.txt: modes recovered to 1, but j23 reads 77/111 C.
    now2 = ah.arm_health_status(ah.from_lowstate(now2_doc, captured_at=0.0))
    assert now2.healthy is False
    assert now2.left.healthy is True
    assert now2.right.healthy is False
    assert now2.right_at_rest is False
    temp_faults = [f for f in now2.faults if f.kind == "temperature"]
    assert [(f.joint_index, f.value) for f in temp_faults] == [
        (23, 111.0),
    ]
    assert any("74 C" in w for w in now2.warnings)  # j22 warm but below stop
    assert now2.right_rest_deviation_joint == "right_shoulder_roll_joint"
    assert now2.right_rest_deviation_rad > 0.10


# ---------------------------------------------------------------------------
# Guard: immediate faults and staleness
# ---------------------------------------------------------------------------


def test_guard_immediate_faults_are_sticky():
    guard = ah.ArmHealthGuard(started_at=0.0)
    assert guard.observe(_sample(), now=0.0) == ()
    assert guard.faulted is False

    faults = guard.observe(
        _sample({23: {"mode": 0, "motorstate": 512, "temp": (77, 111)}}),
        now=1.0,
    )
    assert guard.faulted is True
    assert guard.fault is not None and guard.fault.kind == "mode"
    kinds = {(f.kind, f.joint_index) for f in faults}
    assert ("mode", 23) in kinds
    assert ("motorstate", 23) in kinds
    assert ("temperature", 23) in kinds

    # Healthy samples afterwards do not clear a recorded fault.
    faults = guard.observe(_sample(), now=2.0)
    assert guard.faulted is True
    assert len(faults) == 3
    guard.poll(2.5)
    assert len(guard.faults) == 3


def test_guard_warn_temperature_is_warning_only():
    guard = ah.ArmHealthGuard(started_at=0.0)
    assert guard.observe(_sample({23: {"temp": (70, 70)}}), now=0.0) == ()
    assert guard.fault is None
    assert len(guard.warnings) == 1
    assert "right_shoulder_roll_joint" in guard.warnings[0]


def test_guard_stale_lowstate_timeout():
    guard = ah.ArmHealthGuard(started_at=0.0, lowstate_timeout_s=1.0)
    assert guard.poll(0.5) == ()
    assert guard.poll(1.0) == ()  # stale only when elapsed > timeout
    faults = guard.poll(1.01)
    assert [f.kind for f in faults] == ["stale"]
    assert "no /lowstate" in faults[0].message
    assert faults[0].value == pytest.approx(1.01)

    fresh = ah.ArmHealthGuard(started_at=0.0, lowstate_timeout_s=1.0)
    fresh.observe(_sample(), now=10.0)
    assert fresh.poll(10.9) == ()
    assert [f.kind for f in fresh.poll(11.01)] == ["stale"]

    # observe() without now uses sample.captured_at, not the wall clock.
    sample = ah.from_lowstate(_lowstate(), captured_at=5.0)
    timed = ah.ArmHealthGuard(started_at=0.0, lowstate_timeout_s=1.0)
    timed.observe(sample)
    assert timed.last_sample_at == 5.0
    assert timed.poll(5.5) == ()
    assert [f.kind for f in timed.poll(6.01)] == ["stale"]

    # Staleness is sticky and not duplicated by later polls.
    timed.observe(_sample(), now=20.0)
    assert len(timed.poll(20.5)) == 1
    assert timed.poll(30.0)[0].kind == "stale"


def test_guard_respects_custom_lowstate_timeout():
    guard = ah.ArmHealthGuard(started_at=0.0, lowstate_timeout_s=0.5)
    assert guard.poll(0.5) == ()
    assert [f.kind for f in guard.poll(0.51)] == ["stale"]


# ---------------------------------------------------------------------------
# Guard: right-arm non-rest hold watchdog
# ---------------------------------------------------------------------------


def test_hold_no_progress_faults_at_60_seconds_without_progress():
    guard = _hold_guard()
    sample = _non_rest_sample(25, 0.5)
    assert guard.observe(sample, now=0.0) == ()
    state = guard.hold_state(0.0)
    assert state["non_rest"] is True
    assert state["rest_deviation_index"] == 25
    assert state["non_rest_elapsed_s"] == pytest.approx(0.0)

    assert guard.poll(30.0) == ()
    assert guard.poll(59.9) == ()
    faults = guard.poll(60.0)
    assert [f.kind for f in faults] == ["hold_no_progress"]
    fault = faults[0]
    assert fault.joint_index == 25
    assert fault.joint == "right_elbow_joint"
    assert fault.value == pytest.approx(60.0)
    assert "record_progress" in fault.message


def test_record_progress_resets_only_the_no_progress_timer():
    guard = _hold_guard()
    guard.observe(_non_rest_sample(25, 0.5), now=0.0)
    assert guard.poll(50.0) == ()
    guard.record_progress(50.0)
    state = guard.hold_state(50.0)
    assert state["last_progress_at"] == 50.0
    assert state["no_progress_elapsed_s"] == pytest.approx(0.0)

    assert guard.poll(100.0) == ()
    faults = guard.poll(110.0)  # 110 - 50 = 60
    assert [f.kind for f in faults] == ["hold_no_progress"]
    assert faults[0].value == pytest.approx(60.0)

    # Absolute timer is not reset by record_progress.
    guard2 = _hold_guard()
    guard2.observe(_non_rest_sample(25, 0.5), now=0.0)
    for timestamp in (50.0, 100.0, 150.0):
        guard2.record_progress(timestamp)
        assert guard2.poll(timestamp) == ()
    assert guard2.poll(179.9) == ()
    faults = guard2.poll(180.0)
    assert [f.kind for f in faults] == ["hold_absolute"]
    assert faults[0].value == pytest.approx(180.0)
    guard2.record_progress(181.0)
    assert guard2.faulted is True
    assert [f.kind for f in guard2.poll(181.5)] == ["hold_absolute"]


def test_hold_absolute_ceiling_fires_even_with_progress():
    guard = _hold_guard()
    guard.observe(_non_rest_sample(25, 0.5), now=0.0)
    guard.record_progress(100.0)
    guard.record_progress(150.0)  # no-progress is only 31 s at t=181
    faults = guard.poll(181.0)
    assert [f.kind for f in faults] == ["hold_absolute"]
    assert "absolute ceiling 180" in faults[0].message


def test_hold_timer_starts_on_first_non_rest_observation_and_not_on_rest():
    guard = _hold_guard()
    guard.observe(_sample(), now=0.0)
    assert guard.hold_state(0.0)["non_rest"] is False
    assert guard.record_progress(5.0) is None
    assert guard.hold_state(5.0)["last_progress_at"] is None
    assert guard.poll(500.0) == ()

    guard.observe(_sample({25: {"q": HANDOVER_REST_Q[25] + 0.5}}), now=100.0)
    assert guard.hold_state(100.0)["non_rest_since"] == 100.0
    assert guard.poll(130.0) == ()
    assert [f.kind for f in guard.poll(160.0)] == ["hold_no_progress"]


def test_rest_clears_timers_and_restarts_on_next_non_rest():
    guard = _hold_guard()
    guard.observe(_non_rest_sample(25, 0.5), now=0.0)
    guard.record_progress(20.0)
    assert guard.poll(30.0) == ()
    guard.observe(_sample(), now=40.0)
    state = guard.hold_state(40.0)
    assert state["non_rest"] is False
    assert state["non_rest_since"] is None
    assert state["last_progress_at"] is None
    assert guard.poll(200.0) == ()

    guard.observe(_non_rest_sample(25, 0.5), now=300.0)
    assert guard.poll(330.0) == ()
    assert [f.kind for f in guard.poll(360.0)] == ["hold_no_progress"]


def test_rest_tolerance_boundary_controls_the_hold_timer():
    guard = _hold_guard()
    at_tolerance = _sample({25: {"q": HANDOVER_REST_Q[25] + 0.10}})
    guard.observe(at_tolerance, now=0.0)
    assert guard.hold_state(0.0)["non_rest"] is False
    assert guard.poll(190.0) == ()

    over = _sample({25: {"q": HANDOVER_REST_Q[25] + 0.1001}})
    guard.observe(over, now=200.0)
    assert guard.hold_state(200.0)["non_rest"] is True
    assert [f.kind for f in guard.poll(260.0)] == ["hold_no_progress"]


def test_hold_fault_is_sticky_after_returning_to_rest():
    guard = _hold_guard()
    guard.observe(_non_rest_sample(25, 0.5), now=0.0)
    assert [f.kind for f in guard.poll(61.0)] == ["hold_no_progress"]
    guard.observe(_sample(), now=62.0)
    assert guard.hold_state(62.0)["non_rest"] is False
    assert guard.faulted is True
    assert [f.kind for f in guard.poll(62.5)] == ["hold_no_progress"]


def test_guard_hold_timer_uses_measured_non_rest_not_auto_progress():
    """Only record_progress() resets the no-progress timer."""
    guard = _hold_guard()
    guard.observe(_non_rest_sample(25, 0.5), now=0.0)
    # A new non-rest sample with a slightly different pose is not "progress".
    guard.observe(_non_rest_sample(25, 0.45), now=30.0)
    assert guard.poll(59.9) == ()
    assert [f.kind for f in guard.poll(60.0)] == ["hold_no_progress"]


def test_guard_observes_raw_mapping_and_reports_parse_fault():
    guard = _hold_guard()
    assert guard.observe(_lowstate_dict(), now=0.0) == ()
    assert guard.last_sample is not None

    broken = _hold_guard()
    faults = broken.observe({"motor_state": []}, now=0.0)
    assert [f.kind for f in faults] == ["parse"]
    assert broken.faulted is True
    assert broken.last_sample is None


def test_guard_missing_joints_in_hand_built_sample_is_a_fault():
    guard = _hold_guard()
    sample = ah.from_lowstate(_lowstate(), joints=RIGHT_ARM_JOINTS, captured_at=0.0)
    faults = guard.observe(sample, now=0.0)
    missing = [f for f in faults if f.kind == "missing"]
    assert [f.joint_index for f in missing] == list(LEFT_ARM_JOINTS)
    # Right-arm hold still works from the present right-arm motors.
    guard.observe(
        ah.from_lowstate(
            _lowstate({25: {"q": HANDOVER_REST_Q[25] + 0.5}}),
            joints=RIGHT_ARM_JOINTS,
            captured_at=0.0,
        ),
        now=10.0,
    )
    assert guard.hold_state(10.0)["non_rest"] is True


def test_guard_can_disable_hold_timer_with_empty_hold_joints():
    guard = _hold_guard(hold_joints=(), rest_tolerance_rad=0.01)
    guard.observe(_non_rest_sample(25, 0.5), now=0.0)
    assert guard.hold_state(0.0)["non_rest"] is False
    assert guard.poll(500.0) == ()


# ---------------------------------------------------------------------------
# CLI (no ROS needed: fake rclpy/unitree_hg modules)
# ---------------------------------------------------------------------------


def _fake_ros_modules(monkeypatch, message, *, fail_import=False):
    captured = {}
    if fail_import:
        monkeypatch.setitem(sys.modules, "rclpy", None)
        return captured

    class FakeQoSProfile:
        def __init__(self, **kwargs):
            self.kwargs = kwargs
            captured["qos_kwargs"] = kwargs

    class FakeNode:
        def __init__(self, name):
            captured["node_name"] = name

        def create_subscription(self, msg_type, topic, callback, qos):
            captured["msg_type"] = msg_type
            captured["topic"] = topic
            captured["callback"] = callback
            captured["qos"] = qos
            return object()

        def destroy_node(self):
            captured["destroyed"] = True

    def spin_once(node, timeout_sec=0.0):
        captured["spin_calls"] = captured.get("spin_calls", 0) + 1
        if message is not None and not captured.get("delivered"):
            captured["delivered"] = True
            captured["callback"](message)

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.init = lambda: captured.setdefault("init", True)
    rclpy_mod.spin_once = spin_once
    rclpy_mod.try_shutdown = lambda: captured.setdefault("shutdown", True)
    rclpy_mod.shutdown = lambda: captured.setdefault("shutdown", True)

    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = FakeNode
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = FakeQoSProfile
    qos_mod.HistoryPolicy = SimpleNamespace(KEEP_LAST="KEEP_LAST")
    qos_mod.ReliabilityPolicy = SimpleNamespace(RELIABLE="RELIABLE")

    class FakeLowState:
        pass

    unitree_mod = types.ModuleType("unitree_hg")
    unitree_msg_mod = types.ModuleType("unitree_hg.msg")
    unitree_msg_mod.LowState = FakeLowState
    unitree_mod.msg = unitree_msg_mod

    for name, module in {
        "rclpy": rclpy_mod,
        "rclpy.node": node_mod,
        "rclpy.qos": qos_mod,
        "unitree_hg": unitree_mod,
        "unitree_hg.msg": unitree_msg_mod,
    }.items():
        monkeypatch.setitem(sys.modules, name, module)
    captured["FakeLowState"] = FakeLowState
    return captured


def test_read_lowstate_sample_uses_save_pose_qos_and_parses(monkeypatch):
    captured = _fake_ros_modules(monkeypatch, _lowstate())
    sample, error = CLI.read_lowstate_sample(0.05, topic="/lowstate")
    assert error is None
    assert sample is not None
    assert tuple(sorted(sample.motors)) == BOTH_ARMS
    assert captured["topic"] == "/lowstate"
    assert captured["msg_type"] is captured["FakeLowState"]
    # Same QoS as tools/save_pose.py.
    assert captured["qos_kwargs"] == {
        "history": "KEEP_LAST",
        "depth": 10,
        "reliability": "RELIABLE",
    }
    assert captured["destroyed"] is True
    assert captured["shutdown"] is True


def test_read_lowstate_sample_reports_timeout_and_parse_error(monkeypatch):
    _fake_ros_modules(monkeypatch, None)
    sample, error = CLI.read_lowstate_sample(0.0)
    assert sample is None
    assert "no /lowstate" in error

    _fake_ros_modules(monkeypatch, {"motor_state": []})
    sample, error = CLI.read_lowstate_sample(0.05)
    assert sample is None
    assert "could not parse /lowstate" in error

    _fake_ros_modules(monkeypatch, None, fail_import=True)
    sample, error = CLI.read_lowstate_sample(0.05)
    assert sample is None
    assert "could not import ROS/unitree_hg" in error


def test_cli_json_healthy_unhealthy_and_no_data(monkeypatch, capsys):
    sample = _sample()
    monkeypatch.setattr(CLI, "read_lowstate_sample", lambda timeout, topic="/lowstate": (sample, None))
    code = CLI.main(["--json", "--timeout", "0.1"])
    assert code == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["healthy"] is True
    assert payload["lowstate_available"] is True
    assert payload["right_at_rest"] is True
    assert payload["tool"] == "tools/arm_health.py"
    assert payload["topic"] == "/lowstate"
    assert len(payload["right"]["motors"]) == 7
    assert payload["right"]["motors"][0]["mode"] == 1

    unhealthy = _sample(
        {
            22: {"q": -0.2191, "temp": (86, 80)},
            23: {"q": -0.9840, "temp": (80, 116)},
            24: {"q": 0.1899, "temp": (72, 90)},
        }
    )
    monkeypatch.setattr(
        CLI, "read_lowstate_sample", lambda timeout, topic="/lowstate": (unhealthy, None)
    )
    code = CLI.main(["--json", "--timeout", "0.1"])
    assert code == 1
    payload = json.loads(capsys.readouterr().out)
    assert payload["healthy"] is False
    assert payload["right_at_rest"] is False
    assert payload["right_rest_deviation_joint"] == "right_shoulder_roll_joint"
    assert [(f["kind"], f["joint_index"], f["value"]) for f in payload["faults"]] == [
        ("temperature", 22, 86.0),
        ("temperature", 23, 116.0),
    ]
    assert any("90 C" in warning for warning in payload["warnings"])

    monkeypatch.setattr(
        CLI,
        "read_lowstate_sample",
        lambda timeout, topic="/lowstate": (None, "no /lowstate within 0.1s"),
    )
    code = CLI.main(["--json", "--timeout", "0.1"])
    assert code == 2
    payload = json.loads(capsys.readouterr().out)
    assert payload["healthy"] is False
    assert payload["lowstate_available"] is False
    assert payload["faults"][0]["kind"] == "no_lowstate"
    assert "no /lowstate" in payload["error"]


def test_cli_text_reports_per_arm_fields_and_healthy(monkeypatch, capsys):
    monkeypatch.setattr(
        CLI,
        "read_lowstate_sample",
        lambda timeout, topic="/lowstate": (_sample(), None),
    )
    code = CLI.main(["--timeout", "0.1"])
    assert code == 0
    text = capsys.readouterr().out
    assert "right arm:" in text and "left arm:" in text
    assert "j22 right_shoulder_pitch_joint: mode=1 temp=35 C" in text
    assert "motorstate=0 q=" in text
    assert "rest deviation: 0.0000 rad at j22 right_shoulder_pitch_joint" in text
    assert "healthy: true" in text


def test_cli_threshold_validation_happens_before_reading(monkeypatch, capsys):
    def must_not_read(timeout, topic="/lowstate"):
        raise AssertionError("should not read /lowstate with invalid thresholds")

    monkeypatch.setattr(CLI, "read_lowstate_sample", must_not_read)
    for argv in (
        ["--stop-temp", "86"],
        ["--stop-temp", "85", "--warn-temp", "85"],
        ["--stop-temp", "60", "--warn-temp", "65"],
        ["--rest-tolerance", "0.11"],
        ["--timeout", "0"],
        ["--timeout", "inf"],
        ["--timeout", "nan"],
    ):
        code = CLI.main(argv)
        assert code == 2
        err = capsys.readouterr().err
        assert "ERROR" in err

    # A stricter allowed stop is accepted.
    monkeypatch.setattr(
        CLI,
        "read_lowstate_sample",
        lambda timeout, topic="/lowstate": (_sample({23: {"temp": (60, 60)}}), None),
    )
    code = CLI.main(["--json", "--stop-temp", "60", "--warn-temp", "50"])
    assert code == 1
    payload = json.loads(capsys.readouterr().out)
    assert payload["thresholds"]["stop_temperature_c"] == 60.0
    assert payload["faults"][0]["kind"] == "temperature"


def test_cli_defaults_to_per_channel_hard_limits(monkeypatch, capsys):
    """I-42: tools/arm_health.py defaults to casing 85 / winding 115 C."""
    sample = _sample({
        22: {"temp": (60, 70)},
        23: {"temp": (86, 80)},  # casing fault
    })
    monkeypatch.setattr(
        CLI, "read_lowstate_sample",
        lambda timeout, topic="/lowstate": (sample, None),
    )
    code = CLI.main(["--json", "--timeout", "0.1"])
    assert code == 1
    payload = json.loads(capsys.readouterr().out)
    assert payload["thresholds"]["casing_stop_temperature_c"] == 85.0
    assert payload["thresholds"]["winding_stop_temperature_c"] == 115.0
    assert payload["faults"][0]["kind"] == "temperature"
    assert "casing stop 85" in payload["faults"][0]["message"]


def test_pure_modules_are_importable_without_ros():
    script = (
        "import sys; sys.path.insert(0, 'src'); "
        "import g1_moveit.arm_health as ah; "
        "assert 'rclpy' not in sys.modules; "
        "assert 'unitree_hg' not in sys.modules; "
        "print('PURE_OK')"
    )
    proc = subprocess.run(
        [sys.executable, "-c", script],
        cwd=str(WORKSPACE),
        text=True,
        capture_output=True,
        timeout=30.0,
    )
    assert proc.returncode == 0, proc.stderr
    assert "PURE_OK" in proc.stdout
