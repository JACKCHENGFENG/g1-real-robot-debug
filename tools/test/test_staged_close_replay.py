"""I-64: ``mujoco_play_staged.hand_at`` can rehearse the staged close."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

pytest.importorskip("mujoco", reason="MuJoCo not installed")

import mujoco_bottle as mb  # noqa: E402
import mujoco_play_staged as mps  # noqa: E402
import ik  # noqa: E402


def _times(delay: float) -> dict:
    return {
        "open_start": 0.0,
        "open_end": 1.0,
        "close_start": 2.0,
        "close_end": 2.0 + mps.CLOSE_DUR_S + delay,
    }


def test_zero_delay_keeps_the_simultaneous_close():
    closed = np.ones(7)
    opened = np.zeros(7)
    times = _times(0.0)
    half = mps.hand_at(
        2.0 + 0.5 * mps.CLOSE_DUR_S, times, closed, opened
    )
    assert half.tolist() == pytest.approx([0.5] * 7)
    assert mps.hand_at(
        times["close_end"], times, closed, opened
    ).tolist() == pytest.approx(closed.tolist())


def test_thumb_delay_holds_the_thumb_back_while_fingers_close():
    closed = np.ones(7)
    opened = np.zeros(7)
    times = _times(1.0)
    elapsed = 0.4
    pose = mps.hand_at(2.0 + elapsed, times, closed, opened, thumb_delay_s=1.0)
    # Thumb joints (0, 1, 2) still at the open pose; index/middle moved.
    assert pose[:3].tolist() == pytest.approx([0.0, 0.0, 0.0])
    expected = float(mps.smooth(elapsed / mps.CLOSE_DUR_S))
    assert pose[3:].tolist() == pytest.approx([expected] * 4)
    # 0.9 s after the delay the fingers have finished (elapsed 1.9 s > 1.8 s)
    # and the thumb is halfway through its own 1.8 s close.
    pose = mps.hand_at(2.0 + 1.0 + 0.9, times, closed, opened, thumb_delay_s=1.0)
    assert pose[:3].tolist() == pytest.approx([0.5] * 3)
    assert pose[3:].tolist() == pytest.approx([1.0] * 4)
    # At close_end every finger is at the closed target.
    assert mps.hand_at(
        times["close_end"], times, closed, opened, thumb_delay_s=1.0
    ).tolist() == pytest.approx(closed.tolist())


def test_out_of_range_close_thumb_delay_is_rejected_before_the_plan_loads():
    for bad in ("-0.1", "2.1", "nan"):
        with pytest.raises(SystemExit):
            mps.main(["--close-thumb-delay", bad])


def test_replay_start_state_comes_from_the_plan_not_the_live_fixtures():
    """A plan embeds the 43-joint start state its trajectories were built for."""
    plan = json.loads(
        (WS / "tools" / "fixtures" / "moveit_plan_staged.json").read_text()
    )
    pose, hands = mb.plan_start_state(plan)
    values = dict(zip(
        plan["start_state"]["joint_names"], plan["start_state"]["positions"]
    ))
    for name in ik.ARM_JOINTS["right"]:
        assert pose[name] == pytest.approx(values[name])
    for side in ("left", "right"):
        assert hands[side] == pytest.approx(
            [values[f"{side}_hand_{f}_joint"] for f in mb.FINGERS]
        )
    # Fallback for a plan without an embedded start state.
    fallback_pose, fallback_hands = mb.plan_start_state({})
    assert fallback_pose == ik.load_pose()
    assert fallback_hands == mb.load_hands()


def test_close_phase_labels_distinguish_fingers_first_and_thumb():
    assert mps.close_phase_label(0.4, 0.0) == "close"
    assert mps.close_phase_label(0.4, 1.0) == "close_fingers"
    assert mps.close_phase_label(1.0, 1.0) == "close_thumb"
    assert mps.close_phase_label(1.9, 1.0) == "close_thumb"
