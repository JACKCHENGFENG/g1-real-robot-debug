"""Offline unit tests for the read-only leg + IMU watchdog."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

WS = Path(__file__).resolve().parent.parent.parent
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))

import loco_watch as lw  # noqa: E402


def sample(
    leg_q=None, leg_dq=None, rpy=(0.0, 0.03, 0.4), gyro=(0.0, 0.0, 0.0),
    mode_machine=5, leg_mode=None, leg_mstate=None,
):
    n = len(lw.LEG_INDICES)
    return {
        "mode_machine": mode_machine,
        "leg_q": list(leg_q) if leg_q is not None else [0.0] * n,
        "leg_dq": list(leg_dq) if leg_dq is not None else [0.0] * n,
        "leg_mode": list(leg_mode) if leg_mode is not None else [1] * n,
        "leg_mstate": list(leg_mstate) if leg_mstate is not None else [0] * n,
        "leg_temp": [30.0] * n,
        "rpy": list(rpy),
        "gyro": list(gyro),
        "acc": [0.0, 0.0, 9.8],
    }


def baseline(leg_q=None, rpy=(0.0, 0.03, 0.4), mode_machine=5):
    n = len(lw.LEG_INDICES)
    s = sample(leg_q=leg_q, rpy=rpy, mode_machine=mode_machine)
    return lw.make_baseline([s] * 3)


def test_leg_indices_cover_both_legs():
    assert len(lw.LEG_INDICES) == 12
    names = " ".join(lw.LEG_NAMES)
    assert "left_hip_pitch_joint" in names and "right_ankle_roll_joint" in names
    assert not any("shoulder" in n or "elbow" in n for n in lw.LEG_NAMES)


def test_steady_standing_is_ok():
    b = baseline()
    v = lw.evaluate(sample(), b)
    assert v["ok"] and not v["alerts"]
    assert v["max_leg_angle_dev"] == 0.0


def test_in_place_march_leg_angle_alert():
    b = baseline()
    q = [0.0] * 12
    q[3] = 0.35  # left knee swing
    v = lw.evaluate(sample(leg_q=q), b)
    assert not v["ok"]
    assert any("leg angle" in a and "left_knee_joint" in a for a in v["alerts"])


def test_leg_speed_alert():
    b = baseline()
    dq = [0.0] * 12
    dq[9] = 1.2  # right knee angular speed
    v = lw.evaluate(sample(leg_dq=dq), b)
    assert not v["ok"]
    assert any("leg speed" in a for a in v["alerts"])


def test_imu_tilt_and_gyro_alerts():
    b = baseline()
    v = lw.evaluate(sample(rpy=(0.25, 0.03, 0.4), gyro=(0.5, 0.0, 0.0)), b)
    assert not v["ok"]
    assert any("imu roll tilt" in a for a in v["alerts"])
    assert any("imu gyro" in a for a in v["alerts"])


def test_mode_machine_change_alert():
    b = baseline()
    v = lw.evaluate(sample(mode_machine=7), b)
    assert not v["ok"]
    assert any("mode_machine changed 5 -> 7" in a for a in v["alerts"])


def test_leg_motor_disabled_alert():
    b = baseline()
    modes = [1] * 12
    modes[0] = 0
    v = lw.evaluate(sample(leg_mode=modes), b)
    assert not v["ok"]
    assert any("mode=0" in a and "left_hip_pitch_joint" in a for a in v["alerts"])


def test_median_baseline_ignores_outlier():
    frames = [sample(leg_q=[0.10] * 12), sample(leg_q=[0.10] * 12),
              sample(leg_q=[9.0] * 12)]
    b = lw.make_baseline(frames)
    assert b["leg_q"][0] == pytest.approx(0.10)
    assert lw.evaluate(sample(leg_q=[0.10] * 12), b)["ok"]


def test_parse_message_shape():
    class M:
        mode_machine = 5
        motor_state = [
            type("T", (), {
                "q": 0.1, "dq": 0.02, "mode": 1, "motorstate": 0,
                "temperature": [30, 31],
            })() for _ in range(35)
        ]
        imu_state = type("I", (), {
            "rpy": [0.0, 0.03, 0.4], "gyroscope": [0.0, 0.0, 0.0],
            "accelerometer": [0.0, 0.0, 9.8],
        })()

    parsed = lw.parse_message(M())
    assert len(parsed["leg_q"]) == 12 and parsed["mode_machine"] == 5
    assert parsed["leg_temp"][0] == 31.0
    assert lw.evaluate(parsed, lw.make_baseline([parsed]))["ok"]
